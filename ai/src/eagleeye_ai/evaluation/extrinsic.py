"""Camera-LiDAR extrinsic and intrinsic alignment checks."""

from __future__ import annotations

from dataclasses import dataclass
from math import atan, degrees, isfinite, radians, tan
from typing import Iterable, Sequence

import numpy as np

from eagleeye_ai.fusion_mapping import CameraCalibration, SensorPose, project_lidar_to_image

# The points are already in Ego coordinates, so no extra range gate is wanted.
_NO_RANGE_LIMIT_M = 1e6


@dataclass(frozen=True, slots=True)
class IntrinsicCandidate:
    """One focal length pair derived from a declared sensor configuration."""

    source: str
    fx: float
    fy: float | None
    horizontal_fov_deg: float
    vertical_fov_deg: float | None


@dataclass(frozen=True, slots=True)
class Correspondence:
    """One camera frame: a 2D vehicle box and the 3D LiDAR points inside it."""

    timestamp_ns: int
    track_id: int
    bbox: tuple[float, float, float, float]
    points_ego: np.ndarray

    def __post_init__(self) -> None:
        points = np.asarray(self.points_ego, dtype=np.float64)
        if points.ndim != 2 or points.shape[1] != 3 or len(points) == 0:
            raise ValueError("correspondence points must have shape (N, 3) with N > 0")
        x1, y1, x2, y2 = self.bbox
        if x2 <= x1 or y2 <= y1:
            raise ValueError("bounding box must have positive width and height")

    @property
    def bbox_center(self) -> tuple[float, float]:
        x1, y1, x2, y2 = self.bbox
        return ((x1 + x2) / 2, (y1 + y2) / 2)


@dataclass(frozen=True, slots=True)
class Residual:
    """Projected cluster centroid minus box centre, in pixels."""

    timestamp_ns: int
    track_id: int
    bbox_center_u: float
    bbox_center_v: float
    projected_u: float
    projected_v: float
    du: float
    dv: float
    depth_m: float
    inside_bbox_ratio: float


@dataclass(frozen=True, slots=True)
class AxisFit:
    """Residual modelled as ``offset * slope + intercept`` along one image axis."""

    axis: str
    slope: float
    intercept: float
    residual_std: float
    sample_count: int

    def implied_focal_scale(self) -> float:
        """Focal length multiplier implied by the slope."""

        return float("inf") if self.slope == -1.0 else 1.0 / (1.0 + self.slope)


@dataclass(frozen=True, slots=True)
class AlignmentEvidenceGates:
    """Completion gates for an independent Camera-LiDAR alignment run."""

    min_correspondence_count: int
    min_populated_distance_bands: int
    max_horizontal_abs_mean_px: float
    max_horizontal_abs_p95_px: float
    min_inside_bbox_ratio: float
    min_overlay_frames: int
    independent_sources: tuple[str, ...]

    def __post_init__(self) -> None:
        if self.min_correspondence_count < 1 or self.min_populated_distance_bands < 1:
            raise ValueError("alignment evidence counts must be positive")
        if self.max_horizontal_abs_mean_px <= 0 or self.max_horizontal_abs_p95_px <= 0:
            raise ValueError("alignment pixel gates must be positive")
        if not 0 <= self.min_inside_bbox_ratio <= 1:
            raise ValueError("inside-bbox ratio gate must be in [0, 1]")
        if self.min_overlay_frames < 1:
            raise ValueError("overlay frame gate must be positive")
        if not self.independent_sources:
            raise ValueError("at least one independent correspondence source is required")


def evaluate_alignment_evidence(
    rows: Sequence[Residual],
    distance_bands: Sequence[dict[str, object]],
    *,
    correspondence_count: int,
    source_method: str,
    overlay_frames: int,
    gates: AlignmentEvidenceGates,
) -> dict[str, object]:
    """Apply completion gates without treating association-selected points as independent evidence."""

    du = np.abs(np.array([row.du for row in rows], dtype=np.float64))
    inside = np.array([row.inside_bbox_ratio for row in rows], dtype=np.float64)
    metrics: dict[str, object] = {
        "correspondence_count": correspondence_count,
        "populated_distance_bands": sum(int(band["count"]) > 0 for band in distance_bands),
        "horizontal_abs_mean_px": float(np.mean(du)) if len(du) else None,
        "horizontal_abs_p95_px": float(np.percentile(du, 95)) if len(du) else None,
        "inside_bbox_ratio_mean": float(np.mean(inside)) if len(inside) else None,
        "source_method": source_method,
        "independent_source": source_method in gates.independent_sources,
        "overlay_frames": overlay_frames,
    }

    def check(name: str, measured: object, comparison: str, limit: object) -> dict[str, object]:
        if measured is None:
            passed = False
        elif comparison == ">=":
            passed = measured >= limit
        elif comparison == "<=":
            passed = measured <= limit
        elif comparison == "in":
            passed = measured in limit
        else:
            raise ValueError(f"unknown alignment gate comparison: {comparison}")
        return {
            "name": name,
            "measured": measured,
            "comparison": comparison,
            "limit": list(limit) if comparison == "in" else limit,
            "passed": bool(passed),
        }

    results = [
        check("min_correspondence_count", correspondence_count, ">=", gates.min_correspondence_count),
        check(
            "min_populated_distance_bands",
            metrics["populated_distance_bands"],
            ">=",
            gates.min_populated_distance_bands,
        ),
        check(
            "max_horizontal_abs_mean_px",
            metrics["horizontal_abs_mean_px"],
            "<=",
            gates.max_horizontal_abs_mean_px,
        ),
        check(
            "max_horizontal_abs_p95_px",
            metrics["horizontal_abs_p95_px"],
            "<=",
            gates.max_horizontal_abs_p95_px,
        ),
        check(
            "min_inside_bbox_ratio",
            metrics["inside_bbox_ratio_mean"],
            ">=",
            gates.min_inside_bbox_ratio,
        ),
        check("independent_source", source_method, "in", gates.independent_sources),
        check("min_overlay_frames", overlay_frames, ">=", gates.min_overlay_frames),
    ]
    return {
        "passed": all(result["passed"] for result in results),
        "metrics": metrics,
        "gate_results": results,
    }


def derive_intrinsic_candidates(camera_config: dict) -> tuple[IntrinsicCandidate, ...]:
    """Derive every focal length the declared MORAI camera block implies.

    A disagreement between these candidates is a configuration defect, not a
    measurement error, so they are reported separately instead of averaged.
    """

    width = float(camera_config["cameraResWidth"])
    height = float(camera_config["cameraResHeight"])
    focal_px = float(camera_config["focalLengthpixel"])
    focal_mm = float(camera_config["focalLengthmm"])
    sensor = camera_config["sensorSize"]
    sensor_width_mm = float(sensor["x"])
    sensor_height_mm = float(sensor["y"])
    fov_deg = float(camera_config["cameraFOV"])
    if min(width, height, focal_px, focal_mm, sensor_width_mm, sensor_height_mm) <= 0:
        raise ValueError("camera configuration values must be positive")
    if not 0 < fov_deg < 180:
        raise ValueError("camera field of view must be within (0, 180) degrees")

    def horizontal_fov(fx: float) -> float:
        return 2 * degrees(atan((width / 2) / fx))

    def vertical_fov(fy: float) -> float:
        return 2 * degrees(atan((height / 2) / fy))

    fx_fov = (width / 2) / tan(radians(fov_deg) / 2)
    fx_mm = focal_mm * width / sensor_width_mm
    fy_mm = focal_mm * height / sensor_height_mm
    return (
        IntrinsicCandidate(
            "focalLengthpixel", focal_px, focal_px, horizontal_fov(focal_px), vertical_fov(focal_px)
        ),
        IntrinsicCandidate("cameraFOV", fx_fov, None, fov_deg, None),
        IntrinsicCandidate(
            "sensorSize+focalLengthmm", fx_mm, fy_mm, horizontal_fov(fx_mm), vertical_fov(fy_mm)
        ),
    )


def intrinsic_disagreement(candidates: Iterable[IntrinsicCandidate]) -> dict[str, float]:
    """Largest relative spread between the derived focal lengths."""

    rows = tuple(candidates)
    if not rows:
        raise ValueError("at least one intrinsic candidate is required")
    fx_values = [row.fx for row in rows]
    fy_values = [row.fy for row in rows if row.fy is not None]
    return {
        "fx_min": min(fx_values),
        "fx_max": max(fx_values),
        "fx_relative_spread": max(fx_values) / min(fx_values) - 1,
        "fy_min": min(fy_values) if fy_values else float("nan"),
        "fy_max": max(fy_values) if fy_values else float("nan"),
        "fy_relative_spread": (max(fy_values) / min(fy_values) - 1) if fy_values else float("nan"),
    }


def residual(
    correspondence: Correspondence,
    camera_pose: SensorPose,
    calibration: CameraCalibration,
) -> Residual | None:
    """Project the cluster and compare its centroid with the box centre.

    The points are surface returns, so the vertical residual carries a vehicle
    geometry bias. The horizontal residual is the extrinsic and intrinsic signal.
    """

    already_in_ego = SensorPose(0.0, 0.0, 0.0)
    projected = project_lidar_to_image(
        correspondence.points_ego,
        already_in_ego,
        camera_pose,
        calibration,
        max_range_m=_NO_RANGE_LIMIT_M,
    )
    if len(projected.u) == 0:
        return None
    x1, y1, x2, y2 = correspondence.bbox
    inside = (projected.u >= x1) & (projected.u <= x2) & (projected.v >= y1) & (projected.v <= y2)
    center_u, center_v = correspondence.bbox_center
    projected_u = float(np.median(projected.u))
    projected_v = float(np.median(projected.v))
    return Residual(
        timestamp_ns=correspondence.timestamp_ns,
        track_id=correspondence.track_id,
        bbox_center_u=center_u,
        bbox_center_v=center_v,
        projected_u=projected_u,
        projected_v=projected_v,
        du=projected_u - center_u,
        dv=projected_v - center_v,
        depth_m=float(np.median(projected.depth)),
        inside_bbox_ratio=float(np.mean(inside)),
    )


def residuals(
    correspondences: Iterable[Correspondence],
    camera_pose: SensorPose,
    calibration: CameraCalibration,
) -> tuple[Residual, ...]:
    rows = (residual(item, camera_pose, calibration) for item in correspondences)
    return tuple(row for row in rows if row is not None)


def fit_axis(rows: Sequence[Residual], axis: str, principal_point: float) -> AxisFit:
    """Separate a focal length error from a mounting angle error.

    A focal length error grows with the distance from the principal point, so it
    shows up as a slope. A mounting angle error shifts the whole image, so it
    shows up as an intercept.
    """

    if axis not in ("u", "v"):
        raise ValueError("axis must be 'u' or 'v'")
    if len(rows) < 3:
        raise ValueError("at least three residuals are required to separate slope from intercept")
    offsets = np.array(
        [(row.bbox_center_u if axis == "u" else row.bbox_center_v) - principal_point for row in rows],
        dtype=np.float64,
    )
    deltas = np.array([row.du if axis == "u" else row.dv for row in rows], dtype=np.float64)
    if np.ptp(offsets) == 0:
        raise ValueError("residuals must span more than one image position")
    slope, intercept = np.polyfit(offsets, deltas, 1)
    modelled = slope * offsets + intercept
    return AxisFit(
        axis=axis,
        slope=float(slope),
        intercept=float(intercept),
        residual_std=float(np.std(deltas - modelled)),
        sample_count=len(rows),
    )


def summarize_by_distance(
    rows: Sequence[Residual],
    bin_edges_m: Sequence[float] = (0.0, 15.0, 30.0, float("inf")),
) -> list[dict[str, object]]:
    """Group residuals into distance bands without dropping empty bands."""

    if len(bin_edges_m) < 2 or any(
        right <= left for left, right in zip(bin_edges_m, bin_edges_m[1:])
    ):
        raise ValueError("distance bin edges must be strictly increasing")
    summary = []
    for left, right in zip(bin_edges_m, bin_edges_m[1:]):
        band = [row for row in rows if left <= row.depth_m < right]
        entry: dict[str, object] = {
            "range_min_m": left,
            "range_max_m": right if isfinite(right) else None,
            "count": len(band),
        }
        if band:
            du = np.array([row.du for row in band])
            dv = np.array([row.dv for row in band])
            entry["du_mean_px"] = float(np.mean(du))
            entry["du_abs_p95_px"] = float(np.percentile(np.abs(du), 95))
            entry["dv_mean_px"] = float(np.mean(dv))
            entry["dv_abs_p95_px"] = float(np.percentile(np.abs(dv), 95))
            entry["inside_bbox_ratio_mean"] = float(
                np.mean([row.inside_bbox_ratio for row in band])
            )
        summary.append(entry)
    return summary


def sensitivity(
    correspondences: Sequence[Correspondence],
    camera_pose: SensorPose,
    calibration: CameraCalibration,
    *,
    translation_delta_m: float = 0.05,
    rotation_delta_deg: float = 1.0,
) -> list[dict[str, object]]:
    """Perturb each camera pose axis and report how far the projection moves."""

    if translation_delta_m <= 0 or rotation_delta_deg <= 0:
        raise ValueError("sensitivity deltas must be positive")
    baseline = residuals(correspondences, camera_pose, calibration)
    if not baseline:
        raise ValueError("no correspondence projected into the image")
    base_du = np.array([row.du for row in baseline])
    base_dv = np.array([row.dv for row in baseline])

    rows: list[dict[str, object]] = []
    axes = (
        ("x", translation_delta_m, "m"),
        ("y", translation_delta_m, "m"),
        ("z", translation_delta_m, "m"),
        ("roll", radians(rotation_delta_deg), "deg"),
        ("pitch", radians(rotation_delta_deg), "deg"),
        ("yaw", radians(rotation_delta_deg), "deg"),
    )
    for axis, delta, unit in axes:
        values = {
            "x": camera_pose.x,
            "y": camera_pose.y,
            "z": camera_pose.z,
            "roll": camera_pose.roll,
            "pitch": camera_pose.pitch,
            "yaw": camera_pose.yaw,
        }
        values[axis] = values[axis] + delta
        perturbed = residuals(correspondences, SensorPose(**values), calibration)
        reported_delta = rotation_delta_deg if unit == "deg" else translation_delta_m
        if len(perturbed) != len(baseline):
            rows.append(
                {
                    "axis": axis,
                    "delta": reported_delta,
                    "unit": unit,
                    "note": "투영 가시성이 바뀌어 비교 불가",
                }
            )
            continue
        rows.append(
            {
                "axis": axis,
                "delta": reported_delta,
                "unit": unit,
                "du_shift_mean_px": float(np.mean(np.array([row.du for row in perturbed]) - base_du)),
                "dv_shift_mean_px": float(np.mean(np.array([row.dv for row in perturbed]) - base_dv)),
            }
        )
    return rows
