"""Configuration and measurement-noise helpers for vehicle state filters."""

from __future__ import annotations

from dataclasses import dataclass
import json
from math import cos, isfinite, sin
from pathlib import Path

import numpy as np


@dataclass(frozen=True, slots=True)
class MeasurementNoisePolicy:
    fallback_position_std_m: float
    position_std_floor_m: float
    position_std_ceiling_m: float
    reference_point_count: int
    sparse_point_weight: float
    range_spread_weight: float
    low_confidence_weight: float

    def __post_init__(self) -> None:
        values = (
            self.fallback_position_std_m,
            self.position_std_floor_m,
            self.position_std_ceiling_m,
            self.sparse_point_weight,
            self.range_spread_weight,
            self.low_confidence_weight,
        )
        if self.reference_point_count <= 0 or any(value < 0 for value in values):
            raise ValueError("measurement-noise settings must be non-negative")
        if self.position_std_floor_m <= 0 or self.position_std_ceiling_m < self.position_std_floor_m:
            raise ValueError("measurement-noise standard deviation bounds are invalid")


@dataclass(frozen=True, slots=True)
class KinematicFilterPolicy:
    process_noise_std: float
    max_prediction_gap_seconds: float
    min_initialization_dt_seconds: float
    max_initialization_dt_seconds: float
    max_initial_speed_mps: float
    innovation_gate_threshold: float

    def __post_init__(self) -> None:
        if self.process_noise_std <= 0 or self.max_prediction_gap_seconds < 0:
            raise ValueError("filter process noise and prediction gap are invalid")
        if not 0 < self.min_initialization_dt_seconds < self.max_initialization_dt_seconds:
            raise ValueError("velocity initialization interval is invalid")
        if self.max_initial_speed_mps <= 0 or self.innovation_gate_threshold <= 0:
            raise ValueError("speed and innovation limits must be positive")


@dataclass(frozen=True, slots=True)
class VehicleStateFilterConfig:
    version: str
    active_model: str
    measurement_noise: MeasurementNoisePolicy
    constant_velocity: KinematicFilterPolicy
    constant_acceleration: KinematicFilterPolicy


def load_vehicle_state_filter_config(path: str | Path) -> VehicleStateFilterConfig:
    document = json.loads(Path(path).read_text(encoding="utf-8"))
    active_model = str(document["active_model"]).upper()
    if active_model not in {"CV", "CA"}:
        raise ValueError("active filter model must be CV or CA")
    return VehicleStateFilterConfig(
        version=str(document["filter_config_version"]),
        active_model=active_model,
        measurement_noise=MeasurementNoisePolicy(**document["measurement_noise"]),
        constant_velocity=KinematicFilterPolicy(**document["constant_velocity"]),
        constant_acceleration=KinematicFilterPolicy(**document["constant_acceleration"]),
    )


def rotate_covariance_to_map(
    covariance_xy: tuple[float, float, float, float],
    heading_rad: float,
) -> tuple[float, float, float, float]:
    """Rotate a 2-D Ego-frame covariance into the MGeo map frame."""

    covariance = np.asarray(covariance_xy, dtype=np.float64).reshape(2, 2)
    if not np.all(np.isfinite(covariance)) or not isfinite(heading_rad):
        raise ValueError("covariance and heading must be finite")
    rotation = np.array(
        [[cos(heading_rad), -sin(heading_rad)], [sin(heading_rad), cos(heading_rad)]],
        dtype=np.float64,
    )
    rotated = rotation @ covariance @ rotation.T
    return tuple(float(value) for value in rotated.ravel())


def measurement_covariance_from_quality(
    *,
    center_covariance_xy: tuple[float, float, float, float] | None,
    point_count: int,
    range_std_m: float,
    association_confidence: float,
    policy: MeasurementNoisePolicy,
) -> tuple[float, float, float, float]:
    """Build measurement covariance from center uncertainty and LiDAR quality."""

    if point_count < 0 or range_std_m < 0 or not isfinite(range_std_m):
        raise ValueError("LiDAR point count and range spread are invalid")
    if not 0 <= association_confidence <= 1:
        raise ValueError("association confidence must be in [0, 1]")
    if center_covariance_xy is None:
        base = np.eye(2) * policy.fallback_position_std_m**2
    else:
        base = np.asarray(center_covariance_xy, dtype=np.float64).reshape(2, 2)
        if not np.all(np.isfinite(base)) or not np.allclose(base, base.T, atol=1e-9):
            raise ValueError("center covariance must be finite and symmetric")
        if np.min(np.linalg.eigvalsh(base)) < -1e-9:
            raise ValueError("center covariance must be positive semi-definite")

    sparse_ratio = max(0.0, 1.0 - point_count / policy.reference_point_count)
    scale = (
        1.0
        + policy.sparse_point_weight * sparse_ratio
        + policy.range_spread_weight * range_std_m
        + policy.low_confidence_weight * (1.0 - association_confidence)
    )
    covariance = base * scale**2 + np.eye(2) * policy.position_std_floor_m**2
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    eigenvalues = np.clip(
        eigenvalues,
        policy.position_std_floor_m**2,
        policy.position_std_ceiling_m**2,
    )
    covariance = eigenvectors @ np.diag(eigenvalues) @ eigenvectors.T
    return tuple(float(value) for value in covariance.ravel())
