"""Evaluation-only one-to-one matching and metrics for multi-vehicle runs."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from functools import lru_cache
import json
from math import degrees, hypot, isfinite
from pathlib import Path
from typing import Iterable

import numpy as np

from .sensor_mapping import (
    EstimatedMapping,
    GroundTruthMapping,
    MappingError,
    interpolate_ground_truth,
    match_and_measure,
)


@dataclass(frozen=True, slots=True)
class MultiVehicleEvaluationConfig:
    version: str = "morai-multi-vehicle-evaluation-v1.0.0"
    max_assignment_distance_m: float = 5.0
    max_timestamp_delta_ns: int = 150_000_000
    max_interpolation_span_ns: int = 300_000_000
    short_gap_max_ns: int = 3_000_000_000

    def __post_init__(self) -> None:
        if not self.version:
            raise ValueError("evaluation config version must not be empty")
        if self.max_assignment_distance_m <= 0 or not isfinite(self.max_assignment_distance_m):
            raise ValueError("maximum assignment distance must be finite and positive")
        for name in (
            "max_timestamp_delta_ns",
            "max_interpolation_span_ns",
            "short_gap_max_ns",
        ):
            if getattr(self, name) < 0:
                raise ValueError(f"{name} must be non-negative")


@dataclass(frozen=True, slots=True)
class VisibilitySample:
    timestamp_ns: int
    gt_object_id: str
    visible: bool


@dataclass(frozen=True, slots=True)
class MultiVehicleAssignment:
    timestamp_ns: int
    gt_object_id: str
    fusion_track_id: int
    distance_m: float


def load_multi_vehicle_evaluation_config(path: Path) -> MultiVehicleEvaluationConfig:
    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    if payload.get("schema_version") != 1:
        raise ValueError("unsupported multi-vehicle evaluation schema version")
    return MultiVehicleEvaluationConfig(
        version=payload["evaluation_config_version"],
        max_assignment_distance_m=float(payload["max_assignment_distance_m"]),
        max_timestamp_delta_ns=round(float(payload["max_timestamp_delta_ms"]) * 1_000_000),
        max_interpolation_span_ns=round(
            float(payload["max_interpolation_span_ms"]) * 1_000_000
        ),
        short_gap_max_ns=round(float(payload["short_gap_max_s"]) * 1_000_000_000),
    )


def _metrics(values: Iterable[float]) -> dict[str, float] | None:
    rows = tuple(float(value) for value in values)
    if not rows:
        return None
    return {
        "mae": float(np.mean(rows)),
        "p95": float(np.percentile(rows, 95)),
        "max": float(np.max(rows)),
    }


def _better(
    candidate: tuple[int, float, tuple[tuple[int, int], ...]],
    current: tuple[int, float, tuple[tuple[int, int], ...]],
) -> bool:
    if candidate[0] != current[0]:
        return candidate[0] > current[0]
    if not np.isclose(candidate[1], current[1]):
        return candidate[1] < current[1]
    return candidate[2] < current[2]


def _optimal_pairs(
    estimates: tuple[EstimatedMapping, ...],
    truth: tuple[GroundTruthMapping, ...],
    maximum_distance_m: float,
) -> tuple[tuple[int, int], ...]:
    """Maximize matches, then minimize total map distance with deterministic ties."""

    distances = tuple(
        tuple(hypot(estimate.position_x - gt.position_x, estimate.position_y - gt.position_y)
              for gt in truth)
        for estimate in estimates
    )

    @lru_cache(maxsize=None)
    def solve(estimate_index: int, used_truth_mask: int):
        if estimate_index == len(estimates):
            return 0, 0.0, ()
        best = solve(estimate_index + 1, used_truth_mask)
        for truth_index, distance in enumerate(distances[estimate_index]):
            if used_truth_mask & (1 << truth_index) or distance > maximum_distance_m:
                continue
            matches, cost, pairs = solve(
                estimate_index + 1,
                used_truth_mask | (1 << truth_index),
            )
            candidate = (
                matches + 1,
                cost + distance,
                ((estimate_index, truth_index),) + pairs,
            )
            if _better(candidate, best):
                best = candidate
        return best

    return solve(0, 0)[2]


def _error_metrics(errors: Iterable[MappingError]) -> dict[str, object]:
    rows = tuple(errors)
    heading_rad = _metrics(
        row.heading_error_rad for row in rows if row.heading_error_rad is not None
    )
    return {
        "relative_position_m": _metrics(row.relative_position_error_m for row in rows),
        "map_position_m": _metrics(row.map_position_error_m for row in rows),
        "speed_mps": _metrics(row.speed_error_mps for row in rows),
        "heading_rad": heading_rad,
        "heading_deg": (
            None
            if heading_rad is None
            else {key: degrees(value) for key, value in heading_rad.items()}
        ),
    }


def _identity_summary(
    object_id: str,
    eligible_timestamps: tuple[int, ...],
    assignments: tuple[MultiVehicleAssignment, ...],
    visibility: dict[tuple[int, str], bool],
    short_gap_max_ns: int,
) -> dict[str, object]:
    ordered = tuple(sorted(assignments, key=lambda row: row.timestamp_ns))
    switches = []
    for previous, current in zip(ordered, ordered[1:]):
        if previous.fusion_track_id != current.fusion_track_id:
            switches.append(
                {
                    "timestamp_ns": current.timestamp_ns,
                    "previous_fusion_track_id": previous.fusion_track_id,
                    "fusion_track_id": current.fusion_track_id,
                }
            )

    assignment_by_timestamp = {row.timestamp_ns: row for row in ordered}
    gap_events = []
    occlusion_events = []
    previous_assignment: MultiVehicleAssignment | None = None
    missing_timestamps: list[int] = []
    for timestamp_ns in eligible_timestamps:
        current = assignment_by_timestamp.get(timestamp_ns)
        if current is None:
            if previous_assignment is not None:
                missing_timestamps.append(timestamp_ns)
            continue
        if previous_assignment is not None and missing_timestamps:
            duration_ns = current.timestamp_ns - previous_assignment.timestamp_ns
            if duration_ns <= short_gap_max_ns:
                event = {
                    "start_timestamp_ns": previous_assignment.timestamp_ns,
                    "end_timestamp_ns": current.timestamp_ns,
                    "duration_ms": duration_ns / 1_000_000,
                    "missing_sample_count": len(missing_timestamps),
                    "previous_fusion_track_id": previous_assignment.fusion_track_id,
                    "fusion_track_id": current.fusion_track_id,
                    "same_id": previous_assignment.fusion_track_id == current.fusion_track_id,
                }
                gap_events.append(event)
                if visibility and any(
                    visibility.get((missing, object_id)) is False for missing in missing_timestamps
                ):
                    occlusion_events.append(event)
        missing_timestamps = []
        previous_assignment = current

    def recovery(events: list[dict[str, object]], measured: bool = True) -> dict[str, object]:
        same = sum(bool(event["same_id"]) for event in events)
        return {
            "measured": measured,
            "event_count": len(events),
            "same_id_count": same,
            "rate": same / len(events) if events else None,
            "events": events,
        }

    return {
        "fusion_track_ids": sorted({row.fusion_track_id for row in ordered}),
        "fragment_count": max(0, len({row.fusion_track_id for row in ordered}) - 1),
        "id_switch_count": len(switches),
        "id_switch_events": switches,
        "short_gap_recovery": recovery(gap_events),
        "occlusion_recovery": recovery(occlusion_events, measured=bool(visibility)),
    }


def _fusion_id_transfers(
    assignments: Iterable[MultiVehicleAssignment],
) -> list[dict[str, object]]:
    by_track: dict[int, list[MultiVehicleAssignment]] = {}
    for row in assignments:
        by_track.setdefault(row.fusion_track_id, []).append(row)
    events = []
    for fusion_track_id, rows in sorted(by_track.items()):
        ordered = sorted(rows, key=lambda row: row.timestamp_ns)
        for previous, current in zip(ordered, ordered[1:]):
            if previous.gt_object_id == current.gt_object_id:
                continue
            events.append(
                {
                    "timestamp_ns": current.timestamp_ns,
                    "fusion_track_id": fusion_track_id,
                    "previous_gt_object_id": previous.gt_object_id,
                    "gt_object_id": current.gt_object_id,
                }
            )
    return events


def _identity_f1(
    assignments: Iterable[MultiVehicleAssignment],
    *,
    expected_samples: int,
    estimate_samples: int,
) -> dict[str, float | int]:
    """Global one-to-one trajectory identity score after per-frame GT matching.

    GT is used only by this offline evaluator. Each fusion ID can explain at
    most one GT object over the whole sequence, even if it changes owners.
    """
    rows = tuple(assignments)
    objects = sorted({row.gt_object_id for row in rows})
    track_ids = sorted({row.fusion_track_id for row in rows})
    counts = {(object_id, track_id): 0 for object_id in objects for track_id in track_ids}
    for row in rows:
        counts[row.gt_object_id, row.fusion_track_id] += 1

    @lru_cache(maxsize=None)
    def best(track_index: int, used_objects: int) -> int:
        if track_index == len(track_ids):
            return 0
        result = best(track_index + 1, used_objects)
        for object_index, object_id in enumerate(objects):
            if not used_objects & (1 << object_index):
                result = max(
                    result,
                    counts[object_id, track_ids[track_index]]
                    + best(track_index + 1, used_objects | (1 << object_index)),
                )
        return result

    idtp = best(0, 0)
    idfn = expected_samples - idtp
    idfp = estimate_samples - idtp
    denominator = 2 * idtp + idfp + idfn
    return {
        "idtp": idtp,
        "idfp": idfp,
        "idfn": idfn,
        "idf1": 2 * idtp / denominator if denominator else 0.0,
    }


def evaluate_multi_vehicle(    estimates: Iterable[EstimatedMapping],
    ground_truth: Iterable[GroundTruthMapping],
    *,
    frame_timestamps_ns: Iterable[int] = (),
    visibility_samples: Iterable[VisibilitySample] = (),
    evaluable_samples: Iterable[tuple[int, str]] | None = None,
    config: MultiVehicleEvaluationConfig | None = None,
) -> dict[str, object]:
    """Evaluate every vehicle independently after GT-only one-to-one association."""

    config = config or MultiVehicleEvaluationConfig()
    estimate_rows = tuple(estimates)
    gt_rows = tuple(ground_truth)
    if not gt_rows:
        raise ValueError("multi-vehicle evaluation requires ground truth")

    gt_by_object: dict[str, list[GroundTruthMapping]] = {}
    for row in gt_rows:
        gt_by_object.setdefault(row.gt_object_id, []).append(row)
    if len(gt_by_object) < 2:
        raise ValueError("multi-vehicle evaluation requires at least two GT objects")
    for object_id, rows in gt_by_object.items():
        timestamps = [row.timestamp_ns for row in rows]
        if len(timestamps) != len(set(timestamps)):
            raise ValueError(f"duplicate GT timestamp for object {object_id!r}")

    frames = tuple(sorted(set(frame_timestamps_ns) | {row.timestamp_ns for row in estimate_rows}))
    if not frames:
        raise ValueError("multi-vehicle evaluation requires frame timestamps")
    estimates_by_frame: dict[int, list[EstimatedMapping]] = {}
    for row in estimate_rows:
        estimates_by_frame.setdefault(row.timestamp_ns, []).append(row)

    visibility_rows = tuple(visibility_samples)
    visibility = {
        (sample.timestamp_ns, sample.gt_object_id): sample.visible
        for sample in visibility_rows
    }
    if len(visibility) != len(visibility_rows):
        raise ValueError("visibility samples must be unique per timestamp and GT object")
    evaluable = None if evaluable_samples is None else set(evaluable_samples)

    eligible_by_object: dict[str, list[int]] = {object_id: [] for object_id in gt_by_object}
    assignments: list[MultiVehicleAssignment] = []
    assigned_estimates: list[EstimatedMapping] = []
    missed_gt_samples = 0
    false_track_samples = 0
    duplicate_track_id_rows = 0
    duplicate_track_candidates = 0
    ambiguous_track_candidates = 0
    max_concurrent_gt = 0
    max_concurrent_estimates = 0

    for timestamp_ns in frames:
        frame_estimates = tuple(sorted(
            estimates_by_frame.get(timestamp_ns, ()), key=lambda row: row.track_id
        ))
        duplicate_track_id_rows += len(frame_estimates) - len({row.track_id for row in frame_estimates})
        frame_truth = []
        for object_id, object_rows in sorted(gt_by_object.items()):
            if evaluable is not None and (timestamp_ns, object_id) not in evaluable:
                continue
            interpolated = interpolate_ground_truth(
                object_rows,
                timestamp_ns,
                max_interpolation_span_ns=config.max_interpolation_span_ns,
            )
            if (
                interpolated is None
                or abs(interpolated.nearest_source_delta_ns) > config.max_timestamp_delta_ns
            ):
                continue
            value = interpolated.value
            frame_truth.append(
                GroundTruthMapping(
                    timestamp_ns=value.timestamp_ns,
                    relative_x=value.relative_x,
                    relative_y=value.relative_y,
                    position_x=value.position_x,
                    position_y=value.position_y,
                    velocity_x=value.velocity_x,
                    velocity_y=value.velocity_y,
                    heading_rad=value.heading_rad,
                    gt_object_id=object_id,
                )
            )
            eligible_by_object[object_id].append(timestamp_ns)

        truth_tuple = tuple(frame_truth)
        max_concurrent_gt = max(max_concurrent_gt, len(truth_tuple))
        max_concurrent_estimates = max(max_concurrent_estimates, len(frame_estimates))
        distance_matrix = [
            [hypot(est.position_x - gt.position_x, est.position_y - gt.position_y)
             for gt in truth_tuple]
            for est in frame_estimates
        ]
        for truth_index in range(len(truth_tuple)):
            candidates = sum(
                distances[truth_index] <= config.max_assignment_distance_m
                for distances in distance_matrix
            )
            duplicate_track_candidates += max(0, candidates - 1)
        ambiguous_track_candidates += sum(
            sum(distance <= config.max_assignment_distance_m for distance in distances) > 1
            for distances in distance_matrix
        )

        pairs = _optimal_pairs(
            frame_estimates,
            truth_tuple,
            config.max_assignment_distance_m,
        )
        matched_estimates = {estimate_index for estimate_index, _ in pairs}
        matched_truth = {truth_index for _, truth_index in pairs}
        false_track_samples += len(frame_estimates) - len(matched_estimates)
        missed_gt_samples += len(truth_tuple) - len(matched_truth)
        for estimate_index, truth_index in pairs:
            estimate = frame_estimates[estimate_index]
            gt = truth_tuple[truth_index]
            distance = distance_matrix[estimate_index][truth_index]
            assignments.append(
                MultiVehicleAssignment(
                    timestamp_ns=timestamp_ns,
                    gt_object_id=gt.gt_object_id,
                    fusion_track_id=estimate.track_id,
                    distance_m=distance,
                )
            )
            assigned_estimates.append(
                EstimatedMapping(
                    timestamp_ns=estimate.timestamp_ns,
                    track_id=estimate.track_id,
                    relative_x=estimate.relative_x,
                    relative_y=estimate.relative_y,
                    position_x=estimate.position_x,
                    position_y=estimate.position_y,
                    velocity_x=estimate.velocity_x,
                    velocity_y=estimate.velocity_y,
                    gt_object_id=gt.gt_object_id,
                    heading_rad=estimate.heading_rad,
                    heading_valid=estimate.heading_valid,
                )
            )

    errors = match_and_measure(
        assigned_estimates,
        gt_rows,
        max_timestamp_delta_ns=config.max_timestamp_delta_ns,
        max_interpolation_span_ns=config.max_interpolation_span_ns,
    )
    assignments_by_object: dict[str, list[MultiVehicleAssignment]] = {
        object_id: [] for object_id in gt_by_object
    }
    for row in assignments:
        assignments_by_object[row.gt_object_id].append(row)
    errors_by_object: dict[str, list[MappingError]] = {object_id: [] for object_id in gt_by_object}
    for row in errors:
        errors_by_object[row.gt_object_id].append(row)

    object_results = {}
    for object_id in sorted(gt_by_object):
        eligible = tuple(eligible_by_object[object_id])
        object_assignments = tuple(assignments_by_object[object_id])
        object_errors = tuple(errors_by_object[object_id])
        visible_expected = sum(visibility.get((timestamp, object_id)) is True for timestamp in eligible)
        visible_matched = sum(
            visibility.get((row.timestamp_ns, object_id)) is True for row in object_assignments
        )
        object_results[object_id] = {
            "expected_sample_count": len(eligible),
            "matched_sample_count": len(object_assignments),
            "mapping_rate": len(object_assignments) / len(eligible) if eligible else 0.0,
            "gt_vehicle_state_coverage_rate": len(object_assignments) / len(eligible) if eligible else 0.0,
            "observable_expected_sample_count": visible_expected if visibility else None,
            "observable_matched_sample_count": visible_matched if visibility else None,
            "observable_mapping_rate": (
                visible_matched / visible_expected if visibility and visible_expected else None
            ),
            **_error_metrics(object_errors),
            **_identity_summary(
                object_id,
                eligible,
                object_assignments,
                visibility,
                config.short_gap_max_ns,
            ),
        }

    expected_samples = sum(len(rows) for rows in eligible_by_object.values())
    matched_samples = len(assignments)
    visible_expected_total = sum(
        result["observable_expected_sample_count"] or 0 for result in object_results.values()
    )
    visible_matched_total = sum(
        result["observable_matched_sample_count"] or 0 for result in object_results.values()
    )
    fusion_id_transfer_events = _fusion_id_transfers(assignments)
    return {
        "evaluation_config_version": config.version,
        "association_basis": "evaluation_only_gt_map_position_one_to_one",
        "mapping_rate_basis": "all_evaluable_gt_object_ticks",
        "frame_count": len(frames),
        "gt_object_count": len(gt_by_object),
        "estimate_sample_count": len(estimate_rows),
        "expected_gt_sample_count": expected_samples,
        "evaluation_region_annotated": evaluable is not None,
        "matched_sample_count": matched_samples,
        "mapping_rate": matched_samples / expected_samples if expected_samples else 0.0,
        "gt_vehicle_state_coverage_rate": matched_samples / expected_samples if expected_samples else 0.0,
        "observable_mapping_rate": (
            visible_matched_total / visible_expected_total
            if visibility and visible_expected_total
            else None
        ),
        "missed_gt_sample_count": missed_gt_samples,
        "false_track_sample_count": false_track_samples,
        "false_track_rate": false_track_samples / len(estimate_rows) if estimate_rows else 0.0,
        "duplicate_track_id_row_count": duplicate_track_id_rows,
        "duplicate_track_candidate_count": duplicate_track_candidates,
        "ambiguous_track_candidate_count": ambiguous_track_candidates,
        "max_concurrent_gt": max_concurrent_gt,
        "max_concurrent_estimates": max_concurrent_estimates,
        "fusion_id_switch_count": sum(
            result["id_switch_count"] for result in object_results.values()
        ),
        "fusion_id_transfer_count": len(fusion_id_transfer_events),
        "fusion_id_transfer_events": fusion_id_transfer_events,
        "identity": _identity_f1(
            assignments,
            expected_samples=expected_samples,
            estimate_samples=len(estimate_rows),
        ),
        **_error_metrics(errors),
        "objects": object_results,
        "assignments": [asdict(row) for row in assignments],
    }
