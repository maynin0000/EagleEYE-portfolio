"""Ground-truth interpolation and metrics for mapped vehicle observations."""

from __future__ import annotations

from bisect import bisect_left
from dataclasses import asdict, dataclass
from math import atan2, hypot, pi
from typing import Iterable

import numpy as np


def _wrap_angle(angle: float) -> float:
    return (angle + pi) % (2 * pi) - pi


def _angle_error(a: float, b: float) -> float:
    return abs(_wrap_angle(a - b))


@dataclass(frozen=True, slots=True)
class EstimatedMapping:
    timestamp_ns: int
    track_id: int
    relative_x: float
    relative_y: float
    position_x: float
    position_y: float
    velocity_x: float
    velocity_y: float
    gt_object_id: str | None = None
    heading_rad: float | None = None
    heading_valid: bool | None = None


@dataclass(frozen=True, slots=True)
class GroundTruthMapping:
    timestamp_ns: int
    relative_x: float
    relative_y: float
    position_x: float
    position_y: float
    velocity_x: float
    velocity_y: float
    heading_rad: float
    gt_object_id: str = "suspect"


@dataclass(frozen=True, slots=True)
class InterpolatedGroundTruth:
    value: GroundTruthMapping
    nearest_source_timestamp_ns: int
    nearest_source_delta_ns: int
    source_span_ns: int


@dataclass(frozen=True, slots=True)
class MappingError:
    estimated_timestamp_ns: int
    gt_timestamp_ns: int
    nearest_gt_timestamp_ns: int
    nearest_gt_delta_ms: float
    interpolation_span_ms: float
    track_id: int
    relative_position_error_m: float
    map_position_error_m: float
    speed_error_mps: float
    heading_error_rad: float | None
    gt_object_id: str = "suspect"


def interpolate_ground_truth(
    ground_truth: Iterable[GroundTruthMapping],
    timestamp_ns: int,
    *,
    max_interpolation_span_ns: int = 300_000_000,
) -> InterpolatedGroundTruth | None:
    """Interpolate GT at one timestamp without extrapolating beyond the samples."""

    if max_interpolation_span_ns < 0:
        raise ValueError("maximum interpolation span must be non-negative")
    rows = tuple(sorted(ground_truth, key=lambda row: row.timestamp_ns))
    object_ids = {row.gt_object_id for row in rows}
    if len(object_ids) > 1:
        raise ValueError("ground-truth interpolation requires exactly one object")
    times = tuple(row.timestamp_ns for row in rows)
    if len(times) != len(set(times)):
        raise ValueError("ground-truth timestamps must be unique")
    return _interpolate_sorted_ground_truth(rows, times, timestamp_ns, max_interpolation_span_ns)


def _interpolate_sorted_ground_truth(
    rows: tuple[GroundTruthMapping, ...],
    times: tuple[int, ...],
    timestamp_ns: int,
    max_interpolation_span_ns: int,
) -> InterpolatedGroundTruth | None:
    insertion = bisect_left(times, timestamp_ns)
    if insertion < len(rows) and times[insertion] == timestamp_ns:
        row = rows[insertion]
        return InterpolatedGroundTruth(row, row.timestamp_ns, 0, 0)
    if insertion == 0 or insertion == len(rows):
        return None

    before = rows[insertion - 1]
    after = rows[insertion]
    span_ns = after.timestamp_ns - before.timestamp_ns
    if span_ns <= 0 or span_ns > max_interpolation_span_ns:
        return None
    ratio = (timestamp_ns - before.timestamp_ns) / span_ns

    def linear(start: float, end: float) -> float:
        return start + ratio * (end - start)

    heading = _wrap_angle(before.heading_rad + ratio * _wrap_angle(after.heading_rad - before.heading_rad))
    value = GroundTruthMapping(
        timestamp_ns=timestamp_ns,
        relative_x=linear(before.relative_x, after.relative_x),
        relative_y=linear(before.relative_y, after.relative_y),
        position_x=linear(before.position_x, after.position_x),
        position_y=linear(before.position_y, after.position_y),
        velocity_x=linear(before.velocity_x, after.velocity_x),
        velocity_y=linear(before.velocity_y, after.velocity_y),
        heading_rad=heading,
    )
    nearest = min((before, after), key=lambda row: (abs(row.timestamp_ns - timestamp_ns), row.timestamp_ns))
    return InterpolatedGroundTruth(
        value=value,
        nearest_source_timestamp_ns=nearest.timestamp_ns,
        nearest_source_delta_ns=nearest.timestamp_ns - timestamp_ns,
        source_span_ns=span_ns,
    )


def match_and_measure(
    estimates: Iterable[EstimatedMapping],
    ground_truth: Iterable[GroundTruthMapping],
    *,
    max_timestamp_delta_ns: int = 150_000_000,
    max_interpolation_span_ns: int = 300_000_000,
) -> tuple[MappingError, ...]:
    """Interpolate GT at every estimate timestamp and calculate sensor errors."""

    if max_timestamp_delta_ns < 0:
        raise ValueError("maximum timestamp delta must be non-negative")
    estimate_rows = sorted(
        estimates,
        key=lambda row: (row.gt_object_id or "", row.timestamp_ns, row.track_id),
    )
    grouped_ground_truth: dict[str, list[GroundTruthMapping]] = {}
    for row in ground_truth:
        grouped_ground_truth.setdefault(row.gt_object_id, []).append(row)
    prepared_ground_truth: dict[
        str, tuple[tuple[GroundTruthMapping, ...], tuple[int, ...]]
    ] = {}
    for object_id, object_rows in grouped_ground_truth.items():
        rows = tuple(sorted(object_rows, key=lambda row: row.timestamp_ns))
        times = tuple(row.timestamp_ns for row in rows)
        if len(times) != len(set(times)):
            raise ValueError(
                f"ground-truth timestamps must be unique within object {object_id!r}"
            )
        prepared_ground_truth[object_id] = (rows, times)
    sole_object_id = next(iter(prepared_ground_truth)) if len(prepared_ground_truth) == 1 else None
    errors = []
    for estimate in estimate_rows:
        object_id = estimate.gt_object_id or sole_object_id
        if object_id is None:
            raise ValueError(
                "estimate gt_object_id is required when ground truth contains multiple objects"
            )
        prepared = prepared_ground_truth.get(object_id)
        if prepared is None:
            continue
        gt_rows, gt_times = prepared
        interpolated = _interpolate_sorted_ground_truth(
            gt_rows,
            gt_times,
            estimate.timestamp_ns,
            max_interpolation_span_ns,
        )
        if interpolated is None or abs(interpolated.nearest_source_delta_ns) > max_timestamp_delta_ns:
            continue
        gt = interpolated.value
        estimate_speed = hypot(estimate.velocity_x, estimate.velocity_y)
        gt_speed = hypot(gt.velocity_x, gt.velocity_y)
        estimate_heading = estimate.heading_rad if estimate.heading_valid is not False else None
        if estimate.heading_valid is None and estimate_heading is None and estimate_speed >= 1.0:
            estimate_heading = atan2(estimate.velocity_y, estimate.velocity_x)
        errors.append(
            MappingError(
                estimated_timestamp_ns=estimate.timestamp_ns,
                gt_timestamp_ns=gt.timestamp_ns,
                nearest_gt_timestamp_ns=interpolated.nearest_source_timestamp_ns,
                nearest_gt_delta_ms=interpolated.nearest_source_delta_ns / 1_000_000,
                interpolation_span_ms=interpolated.source_span_ns / 1_000_000,
                track_id=estimate.track_id,
                relative_position_error_m=hypot(estimate.relative_x - gt.relative_x, estimate.relative_y - gt.relative_y),
                map_position_error_m=hypot(estimate.position_x - gt.position_x, estimate.position_y - gt.position_y),
                speed_error_mps=abs(estimate_speed - gt_speed),
                heading_error_rad=_angle_error(estimate_heading, gt.heading_rad) if estimate_heading is not None else None,
                gt_object_id=object_id,
            )
        )
    return tuple(errors)


def _maximum_missing_run(timestamps_ns: Iterable[int], matched_ns: set[int]) -> tuple[int, float]:
    timestamps = sorted(set(timestamps_ns))
    if not timestamps:
        return 0, 0.0
    median_interval_ns = float(np.median(np.diff(timestamps))) if len(timestamps) > 1 else 0.0
    maximum_count = current_count = 0
    for timestamp_ns in timestamps:
        if timestamp_ns in matched_ns:
            current_count = 0
        else:
            current_count += 1
            maximum_count = max(maximum_count, current_count)
    return maximum_count, maximum_count * median_interval_ns / 1_000_000


def summarize_mapping_errors(
    errors: Iterable[MappingError],
    *,
    estimate_count: int,
    estimate_timestamps_ns: Iterable[int] = (),
) -> dict[str, object]:
    rows = tuple(errors)
    if estimate_count < 0:
        raise ValueError("estimate count must be non-negative")
    if len(rows) > estimate_count:
        raise ValueError(
            f"matched row count {len(rows)} exceeds expected estimate count {estimate_count}"
        )

    def metrics(attribute: str, *, absolute: bool = False) -> dict[str, float] | None:
        values = [float(value) for row in rows if (value := getattr(row, attribute)) is not None]
        if not values:
            return None
        if absolute:
            values = [abs(value) for value in values]
        return {
            "mae": float(np.mean(values)),
            "p95": float(np.percentile(values, 95)),
            "max": float(np.max(values)),
        }

    track_ids = [row.track_id for row in rows]
    id_changes = sum(left != right for left, right in zip(track_ids, track_ids[1:]))
    missing_count, missing_interval_ms = _maximum_missing_run(
        estimate_timestamps_ns,
        {row.estimated_timestamp_ns for row in rows},
    )
    return {
        "estimate_count": estimate_count,
        "matched_count": len(rows),
        "match_rate": len(rows) / estimate_count if estimate_count else 0.0,
        "track_id_changes": id_changes,
        "maximum_missing_count": missing_count,
        "maximum_missing_interval_ms": missing_interval_ms,
        "nearest_gt_abs_ms": metrics("nearest_gt_delta_ms", absolute=True),
        "interpolation_span_ms": metrics("interpolation_span_ms"),
        "relative_position_m": metrics("relative_position_error_m"),
        "map_position_m": metrics("map_position_error_m"),
        "speed_mps": metrics("speed_error_mps"),
        "heading_rad": metrics("heading_error_rad"),
    }


def error_rows(errors: Iterable[MappingError]) -> list[dict[str, object]]:
    return [asdict(error) for error in errors]
