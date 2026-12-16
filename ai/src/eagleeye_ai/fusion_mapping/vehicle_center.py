"""Estimate vehicle centers from LiDAR surface observations."""

from __future__ import annotations

from dataclasses import dataclass
import json
from math import atan2, exp, hypot, isfinite, pi
from pathlib import Path
from types import MappingProxyType
from typing import Mapping

import numpy as np


@dataclass(frozen=True, slots=True)
class VehicleCenterUncertainty:
    base_radial_std_m: float
    base_tangential_std_m: float
    range_std_scale: float
    sparse_reference_points: int
    sparse_std_m: float
    profile_fallback_std_m: float
    direction_fallback_std_m: float

    def __post_init__(self) -> None:
        values = (
            self.base_radial_std_m,
            self.base_tangential_std_m,
            self.range_std_scale,
            self.sparse_std_m,
            self.profile_fallback_std_m,
            self.direction_fallback_std_m,
        )
        if self.sparse_reference_points <= 0 or any(value < 0 for value in values):
            raise ValueError("vehicle-center uncertainty values must be non-negative")


@dataclass(frozen=True, slots=True)
class VehicleCenterCalibration:
    profile: str
    length_m: float
    width_m: float
    height_m: float
    offset_scales: Mapping[str, float]

    def __post_init__(self) -> None:
        if not self.profile:
            raise ValueError("vehicle profile must not be empty")
        if min(self.length_m, self.width_m, self.height_m) <= 0:
            raise ValueError("vehicle dimensions must be positive")
        normalized = {str(key).upper(): float(value) for key, value in self.offset_scales.items()}
        if "FALLBACK" not in normalized or any(value < 0 for value in normalized.values()):
            raise ValueError("center offset scales require a non-negative fallback value")
        object.__setattr__(self, "offset_scales", MappingProxyType(normalized))

    def center_offset_m(self, direction: str) -> tuple[float, bool]:
        """Scale the vehicle half-length or half-width for the observed face."""

        scale = self.offset_scales.get(direction)
        used_fallback = scale is None
        if scale is None:
            scale = self.offset_scales["FALLBACK"]
        half_extent_m = self.width_m / 2 if direction == "SIDE" else self.length_m / 2
        return scale * half_extent_m, used_fallback


@dataclass(frozen=True, slots=True)
class VehicleCenterCalibrationSet:
    version: str
    source: str
    split_id: str
    default_profile: str
    uncertainty: VehicleCenterUncertainty
    profiles: Mapping[str, VehicleCenterCalibration]

    def __post_init__(self) -> None:
        if not self.version or not self.source or not self.split_id:
            raise ValueError("calibration metadata must not be empty")
        if self.default_profile not in self.profiles:
            raise ValueError("default vehicle profile was not found")
        object.__setattr__(self, "profiles", MappingProxyType(dict(self.profiles)))

    def resolve(self, vehicle_profile: str | None) -> tuple[VehicleCenterCalibration, bool]:
        if vehicle_profile is not None and vehicle_profile in self.profiles:
            return self.profiles[vehicle_profile], False
        return self.profiles[self.default_profile], True


@dataclass(frozen=True, slots=True)
class VehicleCenterEstimate:
    center_x: float
    center_y: float
    center_z: float
    covariance_xy: tuple[float, float, float, float]
    confidence: float
    calibration_version: str
    vehicle_profile: str
    observation_direction: str
    reasons: tuple[str, ...]


def load_vehicle_center_calibrations(path: str | Path) -> VehicleCenterCalibrationSet:
    """Load versioned MORAI vehicle-center calibration from JSON."""

    document = json.loads(Path(path).read_text(encoding="utf-8"))
    uncertainty = VehicleCenterUncertainty(**document["uncertainty"])
    profiles = {
        name: VehicleCenterCalibration(
            profile=name,
            length_m=float(values["length_m"]),
            width_m=float(values["width_m"]),
            height_m=float(values["height_m"]),
            offset_scales=values["offset_scales"],
        )
        for name, values in document["profiles"].items()
    }
    return VehicleCenterCalibrationSet(
        version=str(document["calibration_set_version"]),
        source=str(document["source"]),
        split_id=str(document["calibration_split_id"]),
        default_profile=str(document["default_profile"]),
        uncertainty=uncertainty,
        profiles=profiles,
    )


def _wrap_angle(angle: float) -> float:
    return (angle + pi) % (2 * pi) - pi


def infer_observation_direction(
    surface_x: float,
    surface_y: float,
    vehicle_heading_rad: float | None,
) -> str:
    """Return the vehicle face visible from the ego-frame sensor origin."""

    if vehicle_heading_rad is None or not isfinite(vehicle_heading_rad):
        return "UNKNOWN"
    bearing_from_vehicle_to_sensor = atan2(-surface_y, -surface_x)
    heading_difference = abs(_wrap_angle(vehicle_heading_rad - bearing_from_vehicle_to_sensor))
    if heading_difference <= pi / 3:
        return "FRONT"
    if heading_difference >= 2 * pi / 3:
        return "REAR"
    return "SIDE"


def estimate_vehicle_center(
    surface_xyz: tuple[float, float, float],
    *,
    point_count: int,
    range_std_m: float,
    association_confidence: float,
    calibrations: VehicleCenterCalibrationSet,
    vehicle_profile: str | None = None,
    vehicle_heading_rad: float | None = None,
) -> VehicleCenterEstimate:
    """Move a visible LiDAR surface point toward the configured vehicle center.

    The correction follows the sensor-to-surface ray. GT is used only to produce
    the versioned offset in the configuration and is never accepted here.
    """

    surface_x, surface_y, surface_z = (float(value) for value in surface_xyz)
    if not all(isfinite(value) for value in (surface_x, surface_y, surface_z, range_std_m)):
        raise ValueError("surface position and range spread must be finite")
    if point_count <= 0:
        raise ValueError("point_count must be positive")
    if range_std_m < 0 or not 0 <= association_confidence <= 1:
        raise ValueError("range spread and association confidence are out of range")

    calibration, profile_fallback = calibrations.resolve(vehicle_profile)
    direction = infer_observation_direction(surface_x, surface_y, vehicle_heading_rad)
    reasons: list[str] = []
    if profile_fallback:
        reasons.append("VEHICLE_PROFILE_FALLBACK")
    if direction == "UNKNOWN":
        reasons.append("OBSERVATION_DIRECTION_UNKNOWN")

    offset, direction_fallback = calibration.center_offset_m(direction)
    if direction_fallback and direction != "UNKNOWN":
        reasons.append("DIRECTION_CALIBRATION_FALLBACK")

    radial_distance = hypot(surface_x, surface_y)
    if radial_distance <= 1e-9:
        radial_x, radial_y = 1.0, 0.0
        offset = 0.0
        reasons.append("RAY_DIRECTION_UNAVAILABLE")
    else:
        radial_x, radial_y = surface_x / radial_distance, surface_y / radial_distance

    center_x = surface_x + offset * radial_x
    center_y = surface_y + offset * radial_y
    center_z = calibration.height_m / 2

    uncertainty = calibrations.uncertainty
    missing_ratio = max(0.0, 1.0 - point_count / uncertainty.sparse_reference_points)
    radial_std = (
        uncertainty.base_radial_std_m
        + uncertainty.range_std_scale * range_std_m
        + uncertainty.sparse_std_m * missing_ratio
        + (uncertainty.profile_fallback_std_m if profile_fallback else 0.0)
        + (uncertainty.direction_fallback_std_m if direction == "UNKNOWN" else 0.0)
    )
    tangential_std = (
        uncertainty.base_tangential_std_m
        + 0.5 * uncertainty.range_std_scale * range_std_m
        + 0.5 * uncertainty.sparse_std_m * missing_ratio
    )
    radial = np.array([radial_x, radial_y], dtype=np.float64)
    tangent = np.array([-radial_y, radial_x], dtype=np.float64)
    covariance = radial_std**2 * np.outer(radial, radial) + tangential_std**2 * np.outer(tangent, tangent)
    confidence = association_confidence * exp(-radial_std)

    return VehicleCenterEstimate(
        center_x=center_x,
        center_y=center_y,
        center_z=center_z,
        covariance_xy=(
            float(covariance[0, 0]),
            float(covariance[0, 1]),
            float(covariance[1, 0]),
            float(covariance[1, 1]),
        ),
        confidence=max(0.0, min(1.0, confidence)),
        calibration_version=calibrations.version,
        vehicle_profile=calibration.profile,
        observation_direction=direction,
        reasons=tuple(reasons),
    )
