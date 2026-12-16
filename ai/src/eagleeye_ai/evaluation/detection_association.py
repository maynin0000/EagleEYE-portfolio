"""Camera-detection-conditioned Camera-LiDAR association metrics."""

from __future__ import annotations

from collections import Counter
from collections.abc import Iterable, Mapping


def _boolean(value: object, *, field: str) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, str) and value.lower() in ("true", "false"):
        return value.lower() == "true"
    raise ValueError(f"{field} must be true or false")


def summarize_detection_associations(
    association_rows: Iterable[Mapping[str, object]],
    sync_rows: Iterable[Mapping[str, object]],
) -> dict[str, object]:
    """Score LiDAR matches per tracked camera vehicle on valid sync frames.

    This measures association availability, not detection recall or GT identity
    correctness. The runtime never receives GT from this evaluator.
    """

    valid_timestamps: set[int] = set()
    sync_timestamps: set[int] = set()
    for row in sync_rows:
        timestamp_ns = int(row["lidar_timestamp_ns"])
        if timestamp_ns in sync_timestamps:
            raise ValueError(f"duplicate sync timestamp: {timestamp_ns}")
        sync_timestamps.add(timestamp_ns)
        if _boolean(row["valid"], field="valid"):
            valid_timestamps.add(timestamp_ns)

    if not sync_timestamps:
        raise ValueError("Camera-LiDAR association evaluation requires sync frames")

    seen_detections: set[tuple[int, int]] = set()
    detection_count = 0
    matched_count = 0
    skipped_unsynchronized_count = 0
    failure_reasons: Counter[str] = Counter()
    for row in association_rows:
        timestamp_ns = int(row["timestamp_ns"])
        track_id = int(row["track_id"])
        if timestamp_ns not in sync_timestamps:
            raise ValueError(f"association timestamp absent from sync frames: {timestamp_ns}")
        key = (timestamp_ns, track_id)
        if key in seen_detections:
            raise ValueError(f"duplicate camera track at LiDAR timestamp: {key}")
        seen_detections.add(key)
        matched = _boolean(row["lidar_matched"], field="lidar_matched")
        if timestamp_ns not in valid_timestamps:
            skipped_unsynchronized_count += 1
            continue
        detection_count += 1
        if matched:
            matched_count += 1
        else:
            failure_reasons[str(row.get("reason") or "UNSPECIFIED")] += 1

    return {
        "basis": "tracked_camera_detections_on_valid_camera_lidar_sync_frames",
        "sync_frame_count": len(sync_timestamps),
        "valid_sync_frame_count": len(valid_timestamps),
        "detected_vehicle_sample_count": detection_count,
        "lidar_matched_sample_count": matched_count,
        "association_rate": matched_count / detection_count if detection_count else None,
        "unmatched_reason_counts": dict(sorted(failure_reasons.items())),
        "skipped_unsynchronized_detection_count": skipped_unsynchronized_count,
    }
