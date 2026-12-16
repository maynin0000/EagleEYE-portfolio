"""Dynamic speed and heading response metrics for vehicle-state filters."""

from __future__ import annotations

from dataclasses import dataclass
from math import pi

import numpy as np


@dataclass(frozen=True, slots=True)
class DynamicStateSample:
    timestamp_ns: int
    gt_speed_mps: float
    estimated_speed_mps: float | None
    gt_heading_rad: float | None
    estimated_heading_rad: float | None
    gt_acceleration_mps2: float
    gt_yaw_rate_radps: float


def _wrap(values: np.ndarray) -> np.ndarray:
    return (values + pi) % (2 * pi) - pi


def _response_lag(
    timestamps_ns: np.ndarray,
    reference: np.ndarray,
    estimate: np.ndarray,
    active: np.ndarray,
    *,
    angular: bool,
    max_lag_ms: int,
    lag_step_ms: int,
) -> dict[str, float | int] | None:
    valid = active & np.isfinite(reference) & np.isfinite(estimate)
    if np.count_nonzero(valid) < 3:
        return None

    times_s = (timestamps_ns - timestamps_ns[0]) / 1_000_000_000
    reference_for_interpolation = np.unwrap(reference) if angular else reference
    candidates: list[tuple[int, float, int]] = []
    for lag_ms in range(0, max_lag_ms + 1, lag_step_ms):
        shifted_s = times_s - lag_ms / 1000.0
        usable = valid & (shifted_s >= times_s[0]) & (shifted_s <= times_s[-1])
        if np.count_nonzero(usable) < 3:
            continue
        expected = np.interp(shifted_s[usable], times_s, reference_for_interpolation)
        errors = estimate[usable] - expected
        if angular:
            errors = _wrap(errors)
        candidates.append((lag_ms, float(np.mean(np.abs(errors))), int(np.count_nonzero(usable))))
    if not candidates:
        return None

    best_lag_ms, best_mae, count = min(candidates, key=lambda item: (item[1], item[0]))
    zero_mae = next(value for lag, value, _ in candidates if lag == 0)
    return {
        "sample_count": count,
        "lag_ms": best_lag_ms,
        "zero_lag_mae": zero_mae,
        "lag_adjusted_mae": best_mae,
        "mae_improvement": zero_mae - best_mae,
    }


def _change_gain(reference: np.ndarray, estimate: np.ndarray, active: np.ndarray) -> float | None:
    valid = active & np.isfinite(reference) & np.isfinite(estimate)
    if np.count_nonzero(valid) < 3:
        return None
    reference_span = float(np.percentile(reference[valid], 95) - np.percentile(reference[valid], 5))
    if reference_span <= 1e-9:
        return None
    estimate_span = float(np.percentile(estimate[valid], 95) - np.percentile(estimate[valid], 5))
    return estimate_span / reference_span


def summarize_dynamic_response(
    samples: list[DynamicStateSample] | tuple[DynamicStateSample, ...],
    *,
    acceleration_threshold_mps2: float = 0.5,
    turn_rate_threshold_radps: float = 0.05,
    minimum_heading_speed_mps: float = 0.8,
    max_lag_ms: int = 1000,
    lag_step_ms: int = 50,
) -> dict[str, object]:
    """Measure how far filtered speed and movement heading trail physical GT changes.

    A positive lag means the estimate at time ``t`` most closely matches GT from
    ``t - lag``.  Change gain below one indicates that the filter attenuated the
    GT variation.  The function only reports metrics; it does not select or tune
    a filter model.
    """

    if acceleration_threshold_mps2 < 0 or turn_rate_threshold_radps < 0:
        raise ValueError("dynamic thresholds must be non-negative")
    if minimum_heading_speed_mps < 0:
        raise ValueError("minimum heading speed must be non-negative")
    if max_lag_ms < 0 or lag_step_ms <= 0:
        raise ValueError("lag search bounds are invalid")

    ordered = sorted(samples, key=lambda sample: sample.timestamp_ns)
    if any(right.timestamp_ns <= left.timestamp_ns for left, right in zip(ordered, ordered[1:])):
        raise ValueError("dynamic response timestamps must be strictly increasing")
    if not ordered:
        return {
            "acceleration_sample_count": 0,
            "turn_sample_count": 0,
            "speed": None,
            "heading": None,
        }

    timestamps = np.asarray([sample.timestamp_ns for sample in ordered], dtype=np.int64)
    gt_speed = np.asarray([sample.gt_speed_mps for sample in ordered], dtype=np.float64)
    estimated_speed = np.asarray(
        [np.nan if sample.estimated_speed_mps is None else sample.estimated_speed_mps for sample in ordered],
        dtype=np.float64,
    )
    gt_acceleration = np.asarray(
        [sample.gt_acceleration_mps2 for sample in ordered], dtype=np.float64
    )
    gt_yaw_rate = np.asarray([sample.gt_yaw_rate_radps for sample in ordered], dtype=np.float64)
    gt_heading = np.asarray(
        [np.nan if sample.gt_heading_rad is None else sample.gt_heading_rad for sample in ordered],
        dtype=np.float64,
    )
    estimated_heading = np.asarray(
        [
            np.nan if sample.estimated_heading_rad is None else sample.estimated_heading_rad
            for sample in ordered
        ],
        dtype=np.float64,
    )

    acceleration_active = np.abs(gt_acceleration) >= acceleration_threshold_mps2
    turn_active = (
        (np.abs(gt_yaw_rate) >= turn_rate_threshold_radps)
        & (gt_speed >= minimum_heading_speed_mps)
    )
    speed_response = _response_lag(
        timestamps,
        gt_speed,
        estimated_speed,
        acceleration_active,
        angular=False,
        max_lag_ms=max_lag_ms,
        lag_step_ms=lag_step_ms,
    )
    if speed_response is not None:
        speed_response["change_gain"] = _change_gain(
            gt_speed, estimated_speed, acceleration_active
        )

    heading_response = _response_lag(
        timestamps,
        gt_heading,
        estimated_heading,
        turn_active,
        angular=True,
        max_lag_ms=max_lag_ms,
        lag_step_ms=lag_step_ms,
    )
    if heading_response is not None:
        heading_response["zero_lag_mae_deg"] = float(
            heading_response.pop("zero_lag_mae") * 180.0 / pi
        )
        heading_response["lag_adjusted_mae_deg"] = float(
            heading_response.pop("lag_adjusted_mae") * 180.0 / pi
        )
        heading_response["mae_improvement_deg"] = float(
            heading_response.pop("mae_improvement") * 180.0 / pi
        )

    return {
        "acceleration_sample_count": int(np.count_nonzero(acceleration_active)),
        "turn_sample_count": int(np.count_nonzero(turn_active)),
        "speed": speed_response,
        "heading": heading_response,
    }
