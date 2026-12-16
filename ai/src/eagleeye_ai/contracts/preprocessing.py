"""Common preprocessing observation produced by sensor mapping."""

from __future__ import annotations

from dataclasses import asdict, dataclass
import json
from math import atan2, hypot, isfinite
from pathlib import Path
from typing import Iterable, Mapping


PREPROCESSING_SCHEMA_VERSION = "1.2.0"
MAX_FEATURE_PREDICTION_AGE_MS = 300.0
MAX_FEATURE_PREDICTION_POSITION_STD_M = 2.0


def _optional_float(row: Mapping[str, object], name: str) -> float | None:
    value = row.get(name)
    if value in (None, ""):
        return None
    number = float(value)
    return number if isfinite(number) else None


def _optional_int(row: Mapping[str, object], name: str) -> int | None:
    value = row.get(name)
    return None if value in (None, "") else int(value)


def _boolean(row: Mapping[str, object], name: str) -> bool:
    value = row.get(name)
    if isinstance(value, bool):
        return value
    return str(value).strip().lower() == "true"


def _first_present(*values: object) -> object | None:
    return next((value for value in values if value is not None and value != ""), None)


def _confidence_label(
    score: float | None, valid: bool, tracking_status: str, measurement_age_ms: float | None,
    position_std_m: float | None,
) -> str:
    """Feature usability with bounded prediction age and uncertainty."""
    if not valid:
        return "LOW"
    if tracking_status == "PREDICTED":
        return "HIGH" if (
            measurement_age_ms is not None and 0 <= measurement_age_ms <= MAX_FEATURE_PREDICTION_AGE_MS
            and position_std_m is not None and 0 <= position_std_m <= MAX_FEATURE_PREDICTION_POSITION_STD_M
        ) else "LOW"
    return "HIGH" if tracking_status == "MEASURED" and score is not None and score >= 0.7 else "LOW"


@dataclass(frozen=True, slots=True)
class PreprocessedObservation:
    """One vehicle observation consumable by feature calculation modules."""

    schema_version: str
    timestamp_ns: int
    tracking_id: int
    camera_tracking_id: int | None
    relative_x: float | None
    relative_y: float | None
    position_x: float | None
    position_y: float | None
    heading_rad: float | None
    ego_heading_rad: float | None
    speed_mps: float | None
    lane_id: str | None
    valid: bool
    confidence: str
    reason: str | None
    position_valid: bool
    position_source: str
    position_confidence: float | None
    position_reason: str | None
    speed_valid: bool
    speed_source: str
    speed_confidence: float | None
    speed_reason: str | None
    heading_valid: bool
    heading_source: str
    heading_confidence: float | None
    heading_reason: str | None
    lane_valid: bool
    lane_source: str
    lane_reason: str | None
    lidar_matched: bool
    measurement_age_ms: float | None
    tracking_status: str
    measurement_timestamp_ns: int | None
    measurement_accepted: bool
    position_std_m: float | None
    speed_std_mps: float | None

    def __post_init__(self) -> None:
        if self.schema_version != PREPROCESSING_SCHEMA_VERSION:
            raise ValueError("unsupported preprocessing schema version")
        if self.timestamp_ns < 0 or self.tracking_id < 0:
            raise ValueError("timestamp and tracking ID must be non-negative")
        if self.confidence not in {"HIGH", "LOW"}:
            raise ValueError("confidence must be HIGH or LOW")
        for value in asdict(self).values():
            if isinstance(value, float) and not isfinite(value):
                raise ValueError("numeric observation values must be finite")
        if self.position_valid != (self.position_x is not None and self.position_y is not None):
            raise ValueError("position_valid must match position fields")
        if self.speed_valid != (self.speed_mps is not None):
            raise ValueError("speed_valid must match speed_mps")
        if self.heading_valid != (self.heading_rad is not None):
            raise ValueError("heading_valid must match heading_rad")
        if self.lane_valid != (self.lane_id is not None):
            raise ValueError("lane_valid must match lane_id")
        if self.measurement_timestamp_ns is not None and not 0 <= self.measurement_timestamp_ns <= self.timestamp_ns:
            raise ValueError("measurement timestamp must be within the state timeline")
        if self.position_std_m is not None and self.position_std_m < 0:
            raise ValueError("position uncertainty must be non-negative")
        if self.speed_std_mps is not None and self.speed_std_mps < 0:
            raise ValueError("speed uncertainty must be non-negative")

    def to_dict(self) -> dict[str, object]:
        return asdict(self)


def join_pipeline_rows(
    state_rows: Iterable[Mapping[str, object]],
    association_rows: Iterable[Mapping[str, object]],
    *,
    minimum_heading_speed_mps: float = 0.8,
) -> tuple[PreprocessedObservation, ...]:
    """Join vehicle-state and LiDAR-association rows without inventing missing values."""

    associations = {
        (int(row["timestamp_ns"]), int(row["track_id"])): row
        for row in association_rows
    }
    observations: list[PreprocessedObservation] = []
    last_timestamp_by_track: dict[int, int] = {}

    for state in sorted(state_rows, key=lambda row: (int(row["timestamp_ns"]), int(row["track_id"]))):
        timestamp_ns = int(state["timestamp_ns"])
        tracking_id = int(_first_present(state.get("fusion_track_id"), state["track_id"]))
        camera_tracking_id = _optional_int(state, "camera_track_id")
        previous_timestamp = last_timestamp_by_track.get(tracking_id)
        if previous_timestamp is not None and timestamp_ns <= previous_timestamp:
            raise ValueError(f"timestamps must increase for tracking_id={tracking_id}")
        last_timestamp_by_track[tracking_id] = timestamp_ns

        association = associations.get((timestamp_ns, camera_tracking_id)) if camera_tracking_id is not None else None
        lidar_matched = association is not None and _boolean(association, "lidar_matched")
        position_x = _optional_float(state, "position_x")
        position_y = _optional_float(state, "position_y")
        position_valid = position_x is not None and position_y is not None
        tracking_status = str(state.get("tracking_status") or "UNKNOWN")
        measurement_accepted = _boolean(state, "measurement_accepted")
        position_source = (
            "LIDAR_CENTER_MEASUREMENT"
            if position_valid and measurement_accepted
            else "STATE_FILTER_PREDICTION"
            if position_valid
            else "UNAVAILABLE"
        )
        position_reason = None if position_valid else str(state.get("filter_reason") or "POSITION_UNAVAILABLE")
        center_confidence = _optional_float(association or {}, "center_confidence")
        position_std_m = _optional_float(state, "position_std_m")
        speed_std_mps = _optional_float(state, "speed_std_mps")

        velocity_x = _optional_float(state, "velocity_x")
        velocity_y = _optional_float(state, "velocity_y")
        velocity_valid = _boolean(state, "velocity_valid") and velocity_x is not None and velocity_y is not None
        speed_mps = hypot(velocity_x, velocity_y) if velocity_valid else None
        speed_reason = None if velocity_valid else str(state.get("filter_reason") or "SPEED_UNAVAILABLE")
        speed_confidence = center_confidence if velocity_valid else None

        if "heading_valid" in state:
            heading_valid = _boolean(state, "heading_valid")
            heading_rad = _optional_float(state, "heading_rad") if heading_valid else None
            if heading_valid and heading_rad is None:
                raise ValueError("heading_valid requires a finite heading_rad")
            heading_source = str(state.get("heading_source") or "UNAVAILABLE")
            heading_reason = str(state.get("heading_reason") or "") or None
        else:
            heading_valid = (
                velocity_valid
                and speed_mps is not None
                and speed_mps >= minimum_heading_speed_mps
            )
            heading_rad = atan2(velocity_y, velocity_x) if heading_valid else None
            heading_source = "VELOCITY_DIRECTION" if heading_valid else "UNAVAILABLE"
            heading_reason = None if heading_valid else (
                "LOW_SPEED" if speed_mps is not None else "HEADING_UNAVAILABLE"
            )
        lane_value = _first_present(state.get("lane_id"), association.get("lane_id") if association else None)
        lane_id = str(lane_value) if lane_value is not None else None

        relative_x = _optional_float(association or {}, "center_relative_x")
        relative_y = _optional_float(association or {}, "center_relative_y")
        valid = position_valid
        confidence = _confidence_label(
            center_confidence, valid and (measurement_accepted or tracking_status == "PREDICTED"),
            tracking_status, _optional_float(state, "measurement_age_ms"), position_std_m,
        )
        if not valid:
            reason = position_reason
        elif confidence == "HIGH":
            reason = None
        elif tracking_status == "PREDICTED":
            age = _optional_float(state, "measurement_age_ms")
            reason = (
                "STALE_PREDICTION" if age is None or not 0 <= age <= MAX_FEATURE_PREDICTION_AGE_MS
                else "PREDICTION_UNCERTAINTY_UNAVAILABLE_OR_HIGH"
            )
        else:
            reason = "LOW_CONFIDENCE"

        observations.append(PreprocessedObservation(
            schema_version=PREPROCESSING_SCHEMA_VERSION,
            timestamp_ns=timestamp_ns,
            tracking_id=tracking_id,
            camera_tracking_id=camera_tracking_id,
            relative_x=relative_x,
            relative_y=relative_y,
            position_x=position_x,
            position_y=position_y,
            heading_rad=heading_rad,
            ego_heading_rad=_optional_float(state, "ego_heading_rad"),
            speed_mps=speed_mps,
            lane_id=lane_id,
            valid=valid,
            confidence=confidence,
            reason=reason,
            position_valid=position_valid,
            position_source=position_source,
            position_confidence=center_confidence if position_valid else None,
            position_reason=position_reason,
            speed_valid=velocity_valid,
            speed_source="STATE_FILTER" if velocity_valid else "UNAVAILABLE",
            speed_confidence=speed_confidence,
            speed_reason=speed_reason,
            heading_valid=heading_valid,
            heading_source=heading_source,
            heading_confidence=speed_confidence if heading_valid else None,
            heading_reason=heading_reason,
            lane_valid=lane_id is not None,
            lane_source="MGEO_LINK" if lane_id is not None else "UNAVAILABLE",
            lane_reason=None if lane_id is not None else "LANE_NOT_FOUND",
            lidar_matched=lidar_matched,
            measurement_age_ms=_optional_float(state, "measurement_age_ms"),
            tracking_status=tracking_status,
            measurement_timestamp_ns=_optional_int(state, "source_timestamp_ns"),
            measurement_accepted=measurement_accepted,
            position_std_m=position_std_m,
            speed_std_mps=speed_std_mps,
        ))
    return tuple(observations)


def write_observations_jsonl(path: str | Path, observations: Iterable[PreprocessedObservation]) -> None:
    output = Path(path)
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", encoding="utf-8", newline="\n") as file:
        for observation in observations:
            file.write(json.dumps(observation.to_dict(), ensure_ascii=False, separators=(",", ":")) + "\n")
