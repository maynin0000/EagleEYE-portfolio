"""Associate projected LiDAR clusters with visual vehicle tracks."""

from __future__ import annotations

from dataclasses import dataclass
from math import exp
from typing import Mapping

import numpy as np

from eagleeye_ai.detection import TrackedDetection

from .transforms import ProjectedPointCloud
from .vehicle_center import VehicleCenterCalibrationSet, estimate_vehicle_center


@dataclass(frozen=True, slots=True)
class LidarAssociationPolicy:
    bbox_inset: float = 0.06
    min_height_m: float = 0.2
    max_height_m: float = 3.5
    depth_gap_m: float = 1.5
    min_cluster_points: int = 5
    vertical_structure_min_height_m: float = 0.2
    vertical_structure_max_horizontal_span_m: float = 0.4
    vertical_structure_max_bbox_width_fraction: float = 0.18
    target_bbox_width_fraction: float = 0.5
    min_candidate_confidence: float = 0.05
    nearest_candidate_min_quality_ratio: float = 0.5
    ambiguity_margin: float = 0.0

    def __post_init__(self) -> None:
        if not 0 <= self.bbox_inset < 0.45:
            raise ValueError("bbox_inset must be in [0, 0.45)")
        if self.min_height_m >= self.max_height_m:
            raise ValueError("minimum height must be smaller than maximum height")
        if self.depth_gap_m <= 0 or self.min_cluster_points <= 0:
            raise ValueError("cluster thresholds must be positive")
        if self.vertical_structure_min_height_m <= 0:
            raise ValueError("vertical-structure height must be positive")
        if self.vertical_structure_max_horizontal_span_m <= 0:
            raise ValueError("vertical-structure horizontal span must be positive")
        fractions = (
            self.vertical_structure_max_bbox_width_fraction,
            self.target_bbox_width_fraction,
        )
        if any(not 0 < value <= 1 for value in fractions):
            raise ValueError("bbox width fractions must be in (0, 1]")
        if not 0 <= self.ambiguity_margin < 1:
            raise ValueError("ambiguity margin must be in [0, 1)")
        if not 0 <= self.min_candidate_confidence <= 1:
            raise ValueError("minimum candidate confidence must be in [0, 1]")
        if not 0 < self.nearest_candidate_min_quality_ratio <= 1:
            raise ValueError("nearest candidate quality ratio must be in (0, 1]")


@dataclass(frozen=True, slots=True)
class VehicleLidarObservation:
    track_id: int
    surface_relative_x: float | None
    surface_relative_y: float | None
    surface_relative_z: float | None
    center_relative_x: float | None
    center_relative_y: float | None
    center_relative_z: float | None
    center_covariance_xy: tuple[float, float, float, float] | None
    center_confidence: float
    center_calibration_version: str | None
    vehicle_profile: str | None
    observation_direction: str | None
    center_reasons: tuple[str, ...]
    lidar_matched: bool
    point_count: int
    range_std_m: float | None
    confidence: float
    candidate_count: int
    selected_depth_m: float | None
    horizontal_span_m: float | None
    vertical_span_m: float | None
    bbox_width_fraction: float | None
    source_indices: tuple[int, ...]
    reason: str | None


@dataclass(frozen=True, slots=True)
class _ClusterCandidate:
    detection_index: int
    cluster: np.ndarray
    xyz: np.ndarray
    confidence: float
    median_depth_m: float
    horizontal_span_m: float
    vertical_span_m: float
    bbox_width_fraction: float
    rejected_reason: str | None


def _depth_clusters(indices: np.ndarray, depth: np.ndarray, policy: LidarAssociationPolicy) -> list[np.ndarray]:
    if len(indices) < policy.min_cluster_points:
        return []
    order = np.argsort(depth[indices])
    ordered_indices = indices[order]
    boundaries = np.flatnonzero(np.diff(depth[ordered_indices]) > policy.depth_gap_m) + 1
    return [cluster for cluster in np.split(ordered_indices, boundaries) if len(cluster) >= policy.min_cluster_points]


def _robust_span(values: np.ndarray) -> float:
    """Return a span that is stable against one projected outlier."""

    if len(values) < 3:
        return float(np.ptp(values)) if len(values) else 0.0
    low, high = np.percentile(values, (5, 95))
    return float(high - low)


def _candidate(
    detection_index: int,
    cluster: np.ndarray,
    projected: ProjectedPointCloud,
    detection: TrackedDetection,
    policy: LidarAssociationPolicy,
) -> _ClusterCandidate:
    xyz = projected.ego_xyz[cluster]
    x_span = _robust_span(xyz[:, 0])
    y_span = _robust_span(xyz[:, 1])
    horizontal_span = float(np.hypot(x_span, y_span))
    vertical_span = _robust_span(xyz[:, 2])
    bbox_width = max(1.0, detection.bbox.x2 - detection.bbox.x1)
    bbox_width_fraction = _robust_span(projected.u[cluster]) / bbox_width
    range_spread = float(np.std(np.linalg.norm(xyz[:, :2], axis=1)))
    width_score = min(1.0, bbox_width_fraction / policy.target_bbox_width_fraction)
    shape_score = 0.25 + 0.75 * width_score
    confidence = min(1.0, len(cluster) / 25.0) * exp(-range_spread / 1.5) * shape_score
    vertical_structure = (
        vertical_span >= policy.vertical_structure_min_height_m
        and horizontal_span <= policy.vertical_structure_max_horizontal_span_m
        and bbox_width_fraction <= policy.vertical_structure_max_bbox_width_fraction
    )
    return _ClusterCandidate(
        detection_index=detection_index,
        cluster=cluster,
        xyz=xyz,
        confidence=confidence,
        median_depth_m=float(np.median(projected.depth[cluster])),
        horizontal_span_m=horizontal_span,
        vertical_span_m=vertical_span,
        bbox_width_fraction=bbox_width_fraction,
        rejected_reason="LIDAR_VERTICAL_STRUCTURE_REJECTED" if vertical_structure else None,
    )


def associate_lidar_to_tracks(
    projected: ProjectedPointCloud,
    detections: tuple[TrackedDetection, ...],
    policy: LidarAssociationPolicy | None = None,
    *,
    center_calibrations: VehicleCenterCalibrationSet | None = None,
    vehicle_profile_by_track: Mapping[int, str] | None = None,
    vehicle_heading_rad_by_track: Mapping[int, float] | None = None,
) -> tuple[VehicleLidarObservation, ...]:
    """Associate LiDAR clusters and keep surface and estimated center separate."""

    active = policy or LidarAssociationPolicy()
    candidates: list[_ClusterCandidate] = []
    candidate_counts: dict[int, int] = {}
    unmatched_reasons: dict[int, str] = {}
    for detection_index, detection in enumerate(detections):
        box = detection.bbox
        inset_x = (box.x2 - box.x1) * active.bbox_inset
        inset_y = (box.y2 - box.y1) * active.bbox_inset
        inside = (
            (projected.u >= box.x1 + inset_x)
            & (projected.u <= box.x2 - inset_x)
            & (projected.v >= box.y1 + inset_y)
            & (projected.v <= box.y2 - inset_y)
            & (projected.ego_xyz[:, 2] >= active.min_height_m)
            & (projected.ego_xyz[:, 2] <= active.max_height_m)
        )
        indices = np.flatnonzero(inside)
        clusters = _depth_clusters(indices, projected.depth, active)
        if not clusters:
            unmatched_reasons[detection_index] = "LIDAR_CLUSTER_NOT_FOUND"
            continue
        measured = [
            _candidate(detection_index, cluster, projected, detection, active)
            for cluster in clusters
        ]
        candidate_counts[detection_index] = len(measured)
        valid = sorted(
            (item for item in measured if item.rejected_reason is None),
            key=lambda item: item.confidence,
            reverse=True,
        )
        if not valid:
            unmatched_reasons[detection_index] = "LIDAR_VERTICAL_STRUCTURE_REJECTED"
            continue
        best_quality = valid[0]
        if (
            active.ambiguity_margin > 0
            and len(valid) > 1
            and best_quality.confidence - valid[1].confidence <= active.ambiguity_margin
        ):
            unmatched_reasons[detection_index] = "LIDAR_CLUSTER_AMBIGUOUS"
            continue
        nearest = min(valid, key=lambda item: item.median_depth_m)
        if nearest.confidence < active.min_candidate_confidence:
            unmatched_reasons[detection_index] = "LIDAR_CLUSTER_LOW_CONFIDENCE"
            continue
        if nearest.confidence < best_quality.confidence * active.nearest_candidate_min_quality_ratio:
            unmatched_reasons[detection_index] = "LIDAR_CLUSTER_AMBIGUOUS"
            continue
        # Foreground depth remains the final tie-break after rejecting pole-like
        # structures. A strong background cluster must not replace a plausible
        # nearer vehicle surface merely because it contains more points.
        candidates.append(nearest)

    selected: dict[int, _ClusterCandidate] = {}
    used_source_indices: set[int] = set()
    for candidate in sorted(candidates, reverse=True, key=lambda item: item.confidence):
        if candidate.detection_index in selected:
            continue
        source = set(int(value) for value in projected.source_indices[candidate.cluster])
        if source & used_source_indices:
            unmatched_reasons.setdefault(
                candidate.detection_index, "LIDAR_CLUSTER_ALREADY_ASSIGNED"
            )
            continue
        selected[candidate.detection_index] = candidate
        used_source_indices.update(source)

    observations: list[VehicleLidarObservation] = []
    for detection_index, detection in enumerate(detections):
        match = selected.get(detection_index)
        if match is None:
            reason = unmatched_reasons.get(detection_index, "LIDAR_CLUSTER_NOT_FOUND")
            observations.append(
                VehicleLidarObservation(
                    track_id=detection.track_id,
                    surface_relative_x=None,
                    surface_relative_y=None,
                    surface_relative_z=None,
                    center_relative_x=None,
                    center_relative_y=None,
                    center_relative_z=None,
                    center_covariance_xy=None,
                    center_confidence=0.0,
                    center_calibration_version=None,
                    vehicle_profile=None,
                    observation_direction=None,
                    center_reasons=(reason,),
                    lidar_matched=False,
                    point_count=0,
                    range_std_m=None,
                    confidence=0.0,
                    candidate_count=candidate_counts.get(detection_index, 0),
                    selected_depth_m=None,
                    horizontal_span_m=None,
                    vertical_span_m=None,
                    bbox_width_fraction=None,
                    source_indices=(),
                    reason=reason,
                )
            )
            continue
        cluster, xyz, confidence = match.cluster, match.xyz, match.confidence
        median = np.median(xyz, axis=0)
        spread = float(np.std(np.linalg.norm(xyz[:, :2], axis=1)))
        center = None
        if center_calibrations is not None:
            center = estimate_vehicle_center(
                (float(median[0]), float(median[1]), float(median[2])),
                point_count=len(cluster),
                range_std_m=spread,
                association_confidence=confidence,
                calibrations=center_calibrations,
                vehicle_profile=(vehicle_profile_by_track or {}).get(detection.track_id),
                vehicle_heading_rad=(vehicle_heading_rad_by_track or {}).get(detection.track_id),
            )
        observations.append(
            VehicleLidarObservation(
                track_id=detection.track_id,
                surface_relative_x=float(median[0]),
                surface_relative_y=float(median[1]),
                surface_relative_z=float(median[2]),
                center_relative_x=center.center_x if center is not None else None,
                center_relative_y=center.center_y if center is not None else None,
                center_relative_z=center.center_z if center is not None else None,
                center_covariance_xy=center.covariance_xy if center is not None else None,
                center_confidence=center.confidence if center is not None else 0.0,
                center_calibration_version=(
                    center.calibration_version if center is not None else None
                ),
                vehicle_profile=center.vehicle_profile if center is not None else None,
                observation_direction=(
                    center.observation_direction if center is not None else None
                ),
                center_reasons=(
                    center.reasons if center is not None else ("CENTER_CALIBRATION_UNAVAILABLE",)
                ),
                lidar_matched=True,
                point_count=len(cluster),
                range_std_m=spread,
                confidence=confidence,
                candidate_count=candidate_counts[detection_index],
                selected_depth_m=match.median_depth_m,
                horizontal_span_m=match.horizontal_span_m,
                vertical_span_m=match.vertical_span_m,
                bbox_width_fraction=match.bbox_width_fraction,
                source_indices=tuple(
                    sorted(int(value) for value in projected.source_indices[cluster])
                ),
                reason=None,
            )
        )
    return tuple(observations)
