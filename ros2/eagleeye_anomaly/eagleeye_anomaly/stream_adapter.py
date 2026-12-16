"""Convert a fused ROS track into the feature calculator's observation contract."""

from __future__ import annotations

import math


def stamp_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def build_observation(obj, state_timestamp_ns: int, lane: dict | None, *,
                      max_lane_distance_m: float, max_prediction_age_ns: int,
                      max_prediction_position_std_m: float | None = None) -> dict:
    measurement_ns = stamp_ns(obj.measurement_stamp)
    age_ns = state_timestamp_ns - measurement_ns
    measured = (
        obj.tracking_status == "MEASURED" and obj.measurement_accepted
        and 0 <= age_ns <= max_prediction_age_ns
    )
    position_std = getattr(obj, "position_std_m", None)
    uncertainty_valid = getattr(obj, "position_uncertainty_valid", position_std is not None)
    if position_std is not None and (not math.isfinite(float(position_std)) or float(position_std) < 0):
        uncertainty_valid = False
    uncertainty_acceptable = (
        max_prediction_position_std_m is None
        or (uncertainty_valid and position_std is not None
            and float(position_std) <= max_prediction_position_std_m)
    )
    predicted = (
        obj.tracking_status == "PREDICTED" and 0 <= age_ns <= max_prediction_age_ns
        and uncertainty_acceptable
    )
    lane_valid = lane is not None and lane["distance_m"] <= max_lane_distance_m
    fields_valid = obj.position_valid and obj.velocity_valid and obj.heading_valid and lane_valid
    confidence_usable = (measured and obj.confidence >= 0.7) or predicted
    valid = bool(fields_valid and 0 <= age_ns and (measured or predicted))
    # The heading calculator subtracts ego heading from both vehicle and lane
    # heading; map-frame zero is the exact neutral reference, not an Ego estimate.
    return {
        "timestamp_ns": state_timestamp_ns,
        "tracking_id": int(obj.id),
        "position_x": float(obj.position.x) if obj.position_valid else None,
        "position_y": float(obj.position.y) if obj.position_valid else None,
        "heading_rad": float(obj.heading) if obj.heading_valid else None,
        "ego_heading_rad": 0.0,
        "speed_mps": math.hypot(obj.velocity.x, obj.velocity.y) if obj.velocity_valid else None,
        "lane_id": lane["link_id"] if lane_valid else None,
        "valid": valid,
        "confidence": "HIGH" if valid and confidence_usable else "LOW",
        "reason": None if valid and confidence_usable else "INVALID_OR_STALE_TRACK",
        "tracking_status": obj.tracking_status,
        "measurement_accepted": bool(obj.measurement_accepted),
        "measurement_age_ms": age_ns / 1_000_000 if age_ns >= 0 else None,
        "position_std_m": float(position_std) if uncertainty_valid else None,
    }
