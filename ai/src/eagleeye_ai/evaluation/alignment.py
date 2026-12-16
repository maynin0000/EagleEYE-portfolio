"""Spatial residual decomposition for LiDAR vehicle-center diagnostics."""

from __future__ import annotations

from dataclasses import dataclass
from math import hypot, isfinite
from typing import Iterable

import numpy as np


@dataclass(frozen=True, slots=True)
class AlignmentResidual:
    surface_error_m: float
    center_error_m: float
    surface_radial_error_m: float
    center_radial_error_m: float
    center_tangential_error_m: float
    required_radial_offset_m: float
    applied_radial_offset_m: float


@dataclass(frozen=True, slots=True)
class RigAlignmentFit:
    yaw_correction_rad: float
    radial_offset_m: float
    mae_m: float
    rmse_m: float


def decompose_alignment_residual(
    surface_xy: tuple[float, float],
    center_xy: tuple[float, float],
    truth_xy: tuple[float, float],
) -> AlignmentResidual:
    """Decompose one relative-position error along and across the sensor ray."""

    values = (*surface_xy, *center_xy, *truth_xy)
    if not all(isfinite(float(value)) for value in values):
        raise ValueError("alignment coordinates must be finite")
    surface = np.asarray(surface_xy, dtype=np.float64)
    center = np.asarray(center_xy, dtype=np.float64)
    truth = np.asarray(truth_xy, dtype=np.float64)
    distance = hypot(float(surface[0]), float(surface[1]))
    if distance <= 1e-9:
        raise ValueError("surface ray must have non-zero length")
    radial = surface / distance
    tangent = np.array((-radial[1], radial[0]), dtype=np.float64)
    surface_error = surface - truth
    center_error = center - truth
    applied = center - surface
    return AlignmentResidual(
        surface_error_m=float(np.linalg.norm(surface_error)),
        center_error_m=float(np.linalg.norm(center_error)),
        surface_radial_error_m=float(surface_error @ radial),
        center_radial_error_m=float(center_error @ radial),
        center_tangential_error_m=float(center_error @ tangent),
        required_radial_offset_m=float((truth - surface) @ radial),
        applied_radial_offset_m=float(applied @ radial),
    )


def fit_constant_radial_offset(
    surface_truth_pairs: Iterable[
        tuple[tuple[float, float], tuple[float, float]]
    ],
) -> float:
    """Return the least-squares scalar offset along each surface ray."""

    required = []
    for surface_xy, truth_xy in surface_truth_pairs:
        surface = np.asarray(surface_xy, dtype=np.float64)
        truth = np.asarray(truth_xy, dtype=np.float64)
        distance = float(np.linalg.norm(surface))
        if distance <= 1e-9:
            continue
        required.append(float((truth - surface) @ (surface / distance)))
    if not required:
        raise ValueError("at least one non-zero surface ray is required")
    return float(np.mean(required))


def apply_radial_offset(
    surface_xy: tuple[float, float],
    offset_m: float,
) -> tuple[float, float]:
    """Move a surface observation by a scalar distance along its sensor ray."""

    surface = np.asarray(surface_xy, dtype=np.float64)
    distance = float(np.linalg.norm(surface))
    if distance <= 1e-9 or not isfinite(offset_m):
        raise ValueError("surface ray and offset must be valid")
    center = surface + float(offset_m) * surface / distance
    return float(center[0]), float(center[1])


def correct_surface_yaw(
    surface_xy: tuple[float, float],
    sensor_origin_xy: tuple[float, float],
    yaw_correction_rad: float,
) -> tuple[float, float]:
    """Rotate a decoded sensor return about its declared sensor origin."""

    values = (*surface_xy, *sensor_origin_xy, yaw_correction_rad)
    if not all(isfinite(float(value)) for value in values):
        raise ValueError("surface, sensor origin, and yaw correction must be finite")
    surface = np.asarray(surface_xy, dtype=np.float64)
    origin = np.asarray(sensor_origin_xy, dtype=np.float64)
    cosine = np.cos(yaw_correction_rad)
    sine = np.sin(yaw_correction_rad)
    rotation = np.array(((cosine, -sine), (sine, cosine)), dtype=np.float64)
    corrected = origin + rotation @ (surface - origin)
    return float(corrected[0]), float(corrected[1])


def fit_rig_alignment(
    surface_truth_pairs: Iterable[
        tuple[tuple[float, float], tuple[float, float]]
    ],
    *,
    sensor_origin_xy: tuple[float, float],
    yaw_min_rad: float,
    yaw_max_rad: float,
    yaw_step_rad: float,
) -> RigAlignmentFit:
    """Grid-fit a shared rig yaw and scalar vehicle-center surface offset."""

    if yaw_step_rad <= 0 or yaw_min_rad > yaw_max_rad:
        raise ValueError("yaw search range is invalid")
    pairs = tuple(surface_truth_pairs)
    if not pairs:
        raise ValueError("at least one surface/truth pair is required")
    surface = np.asarray([pair[0] for pair in pairs], dtype=np.float64)
    truth = np.asarray([pair[1] for pair in pairs], dtype=np.float64)
    origin = np.asarray(sensor_origin_xy, dtype=np.float64)
    if not np.isfinite(surface).all() or not np.isfinite(truth).all() or not np.isfinite(origin).all():
        raise ValueError("rig-alignment inputs must be finite")

    best: RigAlignmentFit | None = None
    yaw_values = np.arange(yaw_min_rad, yaw_max_rad + yaw_step_rad * 0.5, yaw_step_rad)
    for yaw in yaw_values:
        cosine = np.cos(yaw)
        sine = np.sin(yaw)
        rotation = np.array(((cosine, -sine), (sine, cosine)), dtype=np.float64)
        corrected_surface = origin + (surface - origin) @ rotation.T
        distance = np.linalg.norm(corrected_surface, axis=1)
        if np.any(distance <= 1e-9):
            continue
        radial = corrected_surface / distance[:, None]
        offset = float(np.mean(np.sum((truth - corrected_surface) * radial, axis=1)))
        center = corrected_surface + offset * radial
        errors = np.linalg.norm(center - truth, axis=1)
        candidate = RigAlignmentFit(
            yaw_correction_rad=float(yaw),
            radial_offset_m=offset,
            mae_m=float(np.mean(errors)),
            rmse_m=float(np.sqrt(np.mean(errors**2))),
        )
        if best is None or (candidate.rmse_m, abs(candidate.yaw_correction_rad)) < (
            best.rmse_m,
            abs(best.yaw_correction_rad),
        ):
            best = candidate
    if best is None:
        raise ValueError("no valid rig-alignment candidate was found")
    return best
