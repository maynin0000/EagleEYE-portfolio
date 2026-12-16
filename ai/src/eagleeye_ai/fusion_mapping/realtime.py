"""Causal, bounded runtime helpers for the 5 Hz Camera-LiDAR state path."""

from __future__ import annotations

from collections import deque
from copy import deepcopy
from dataclasses import dataclass
from math import isfinite, sqrt
from statistics import median
from threading import Lock
from typing import Generic, Iterable, TypeVar

import numpy as np

from .filter_config import (
    VehicleStateFilterConfig,
    measurement_covariance_from_quality,
    rotate_covariance_to_map,
)
from .fixed_rate import snapshot_at
from .motion_heading import MotionHeading, MotionHeadingConfig, MotionHeadingEstimator
from .track_filter import (
    ConstantAccelerationTrackFilter,
    ConstantVelocityTrackFilter,
    EgoPose,
    VehicleState,
    relative_to_map,
)
from .track_reassociation import (
    MapStateTrackReassociator,
    TrackObservation,
    TrackReassociationConfig,
    requires_kinematic_reinitialization,
)


T = TypeVar("T")


@dataclass(frozen=True, slots=True)
class TimestampedRuntimeSample(Generic[T]):
    timestamp_ns: int
    received_at_ns: int
    value: T

    def __post_init__(self) -> None:
        if self.timestamp_ns < 0 or self.received_at_ns < 0:
            raise ValueError("runtime timestamps must be non-negative")


class LatestValueSlot(Generic[T]):
    """A thread-safe capacity-one queue that drops work instead of building lag."""

    def __init__(self) -> None:
        self._value: T | None = None
        self._lock = Lock()
        self.dropped_count = 0
        self.maximum_depth = 0

    def put(self, value: T) -> None:
        with self._lock:
            if self._value is not None:
                self.dropped_count += 1
            self._value = value
            self.maximum_depth = 1

    def take(self) -> T | None:
        with self._lock:
            value, self._value = self._value, None
            return value

    def peek(self) -> T | None:
        with self._lock:
            return self._value


class CausalSampleBuffer(Generic[T]):
    """Keep a small time-ordered history and never return a future sample."""

    def __init__(self, max_samples: int) -> None:
        if max_samples <= 0:
            raise ValueError("max_samples must be positive")
        self._samples: deque[TimestampedRuntimeSample[T]] = deque(maxlen=max_samples)
        self._lock = Lock()
        self.dropped_count = 0
        self.rejected_count = 0
        self.evicted_count = 0

    def append(self, sample: TimestampedRuntimeSample[T]) -> bool:
        with self._lock:
            if self._samples and sample.timestamp_ns <= self._samples[-1].timestamp_ns:
                self.dropped_count += 1
                self.rejected_count += 1
                return False
            if len(self._samples) == self._samples.maxlen:
                self.dropped_count += 1
                self.evicted_count += 1
            self._samples.append(sample)
            return True

    def latest_at_or_before(
        self,
        timestamp_ns: int,
        *,
        max_age_ns: int | None = None,
        available_by_ns: int | None = None,
    ) -> TimestampedRuntimeSample[T] | None:
        if (timestamp_ns < 0 or (max_age_ns is not None and max_age_ns < 0)
                or (available_by_ns is not None and available_by_ns < 0)):
            raise ValueError("causal lookup bounds must be non-negative")
        with self._lock:
            selected = next(
                (
                    sample for sample in reversed(self._samples)
                    if sample.timestamp_ns <= timestamp_ns
                    and (available_by_ns is None or sample.received_at_ns <= available_by_ns)
                ),
                None,
            )
        if selected is None:
            return None
        if max_age_ns is not None and timestamp_ns - selected.timestamp_ns > max_age_ns:
            return None
        return selected

    def snapshot(self) -> tuple[TimestampedRuntimeSample[T], ...]:
        with self._lock:
            return tuple(self._samples)


@dataclass(frozen=True, slots=True)
class RealtimeMappedObservation:
    camera_track_id: int
    center_relative_x: float
    center_relative_y: float
    center_covariance_xy: tuple[float, float, float, float] | None
    point_count: int
    range_std_m: float
    association_confidence: float
    appearance: tuple[float, ...] | None = None


@dataclass(frozen=True, slots=True)
class RealtimeVehicleState:
    timestamp_ns: int
    source_timestamp_ns: int
    published_at_ns: int
    fusion_track_id: int
    camera_track_id: int
    position_x: float | None
    position_y: float | None
    velocity_x: float | None
    velocity_y: float | None
    acceleration_x: float | None
    acceleration_y: float | None
    heading_rad: float | None
    position_valid: bool
    velocity_valid: bool
    heading_valid: bool
    measurement_accepted: bool
    tracking_status: str
    measurement_age_ms: float
    position_std_m: float | None
    speed_std_mps: float | None
    filter_reason: str | None
    reassociated: bool


@dataclass(slots=True)
class _TrackRuntime:
    camera_track_id: int
    source_timestamp_ns: int
    track_filter: ConstantVelocityTrackFilter | ConstantAccelerationTrackFilter
    heading_estimator: MotionHeadingEstimator
    last_state: VehicleState
    last_heading: MotionHeading
    reassociated: bool


def _state_std(covariance: tuple[float, ...] | None, first_index: int) -> float | None:
    if covariance is None or len(covariance) <= first_index + 1:
        return None
    variance = max(covariance[first_index], covariance[first_index + 1])
    return sqrt(variance) if isfinite(variance) and variance >= 0 else None


class RealtimeVehicleStateEngine:
    """The offline-validated filter/reassociation path with causal live inputs."""

    def __init__(
        self,
        filter_config: VehicleStateFilterConfig,
        reassociation_config: TrackReassociationConfig,
        heading_config: MotionHeadingConfig,
    ) -> None:
        active_policy = (
            filter_config.constant_velocity
            if filter_config.active_model == "CV"
            else filter_config.constant_acceleration
        )
        if (
            reassociation_config.policy.kinematic_reinitialization_seconds
            < active_policy.max_prediction_gap_seconds
        ):
            raise ValueError("kinematic reinitialization must not precede prediction expiry")
        self.filter_config = filter_config
        self.reassociation_config = reassociation_config
        self.heading_config = heading_config
        self.reassociator = MapStateTrackReassociator(reassociation_config.policy)
        self._tracks: dict[int, _TrackRuntime] = {}
        self._last_measurement_timestamp_ns: int | None = None

    def _new_filter(self, track_id: int):
        policy = (
            self.filter_config.constant_velocity
            if self.filter_config.active_model == "CV"
            else self.filter_config.constant_acceleration
        )
        common = {
            "measurement_position_std": self.filter_config.measurement_noise.fallback_position_std_m,
            "max_prediction_gap_seconds": policy.max_prediction_gap_seconds,
            "min_initialization_dt_seconds": policy.min_initialization_dt_seconds,
            "max_initialization_dt_seconds": policy.max_initialization_dt_seconds,
            "max_initial_speed_mps": policy.max_initial_speed_mps,
            "innovation_gate_threshold": policy.innovation_gate_threshold,
        }
        if self.filter_config.active_model == "CV":
            return ConstantVelocityTrackFilter(
                track_id,
                process_acceleration_std=policy.process_noise_std,
                **common,
            )
        return ConstantAccelerationTrackFilter(
            track_id,
            process_jerk_std=policy.process_noise_std,
            **common,
        )

    def ingest(
        self,
        timestamp_ns: int,
        ego_pose: EgoPose,
        observations: Iterable[RealtimeMappedObservation],
    ) -> tuple[int, ...]:
        if ego_pose.timestamp_ns > timestamp_ns:
            raise ValueError("future Ego pose cannot be used for a measurement")
        if (
            self._last_measurement_timestamp_ns is not None
            and timestamp_ns <= self._last_measurement_timestamp_ns
        ):
            raise ValueError("live measurement timestamps must be strictly increasing")
        batch = tuple(observations)
        map_rows = []
        for item in batch:
            map_x, map_y = relative_to_map(
                item.center_relative_x,
                item.center_relative_y,
                ego_pose,
            )
            map_rows.append((item, map_x, map_y))
        decisions = self.reassociator.assign(
            timestamp_ns,
            tuple(
                TrackObservation(
                    camera_track_id=item.camera_track_id,
                    position_x=map_x,
                    position_y=map_y,
                    appearance=item.appearance,
                )
                for item, map_x, map_y in map_rows
            ),
        )
        updated = []
        for (item, map_x, map_y), decision in zip(map_rows, decisions, strict=True):
            runtime = self._tracks.get(decision.fusion_track_id)
            reinitialize = (
                runtime is None
                or (
                    (
                        decision.reassociated
                        or decision.reason == "CAMERA_ID_RECOVERED_BY_LAST_POSITION"
                    )
                    and requires_kinematic_reinitialization(
                        decision,
                        self.reassociation_config.policy.kinematic_reinitialization_seconds,
                    )
                )
            )
            if reinitialize:
                runtime = _TrackRuntime(
                    camera_track_id=item.camera_track_id,
                    source_timestamp_ns=timestamp_ns,
                    track_filter=self._new_filter(decision.fusion_track_id),
                    heading_estimator=MotionHeadingEstimator(self.heading_config.policy),
                    last_state=None,  # type: ignore[arg-type]
                    last_heading=None,  # type: ignore[arg-type]
                    reassociated=decision.reassociated,
                )
                self._tracks[decision.fusion_track_id] = runtime
            ego_covariance = measurement_covariance_from_quality(
                center_covariance_xy=item.center_covariance_xy,
                point_count=item.point_count,
                range_std_m=item.range_std_m,
                association_confidence=item.association_confidence,
                policy=self.filter_config.measurement_noise,
            )
            state = runtime.track_filter.update(
                timestamp_ns,
                None if decision.measurement_rejected else (map_x, map_y),
                measurement_covariance=(
                    None if decision.measurement_rejected else rotate_covariance_to_map(
                        ego_covariance, ego_pose.heading_rad,
                    )
                ),
            )
            heading = runtime.heading_estimator.update(
                timestamp_ns,
                state.velocity_x if state.velocity_valid else None,
                state.velocity_y if state.velocity_valid else None,
            )
            runtime.camera_track_id = item.camera_track_id
            if not decision.measurement_rejected:
                runtime.source_timestamp_ns = timestamp_ns
            runtime.last_state = state
            runtime.last_heading = heading
            runtime.reassociated = decision.reassociated
            updated.append(decision.fusion_track_id)
        self._last_measurement_timestamp_ns = timestamp_ns
        return tuple(updated)

    def publish(
        self,
        timestamp_ns: int,
        *,
        published_at_ns: int,
    ) -> tuple[RealtimeVehicleState, ...]:
        if timestamp_ns < 0 or published_at_ns < 0:
            raise ValueError("publication timestamps must be non-negative")
        retired = []
        output = []
        for fusion_track_id, runtime in sorted(self._tracks.items()):
            age_seconds = (timestamp_ns - runtime.source_timestamp_ns) / 1_000_000_000
            if age_seconds < 0:
                raise ValueError("cannot publish a measurement from the future")
            if age_seconds > self.reassociation_config.policy.retirement_seconds:
                retired.append(fusion_track_id)
                continue
            state = snapshot_at(runtime.track_filter, runtime.last_state, timestamp_ns)
            heading = (
                runtime.last_heading
                if timestamp_ns == runtime.last_state.timestamp_ns
                else deepcopy(runtime.heading_estimator).update(
                    timestamp_ns,
                    state.velocity_x if state.velocity_valid else None,
                    state.velocity_y if state.velocity_valid else None,
                )
            )
            output.append(
                RealtimeVehicleState(
                    timestamp_ns=timestamp_ns,
                    source_timestamp_ns=runtime.source_timestamp_ns,
                    published_at_ns=published_at_ns,
                    fusion_track_id=fusion_track_id,
                    camera_track_id=runtime.camera_track_id,
                    position_x=state.position_x,
                    position_y=state.position_y,
                    velocity_x=state.velocity_x,
                    velocity_y=state.velocity_y,
                    acceleration_x=state.acceleration_x,
                    acceleration_y=state.acceleration_y,
                    heading_rad=heading.heading_rad,
                    position_valid=state.position_x is not None and state.position_y is not None,
                    velocity_valid=state.velocity_valid,
                    heading_valid=heading.valid,
                    measurement_accepted=state.measurement_accepted,
                    tracking_status=state.tracking_status,
                    measurement_age_ms=state.measurement_age_ms,
                    position_std_m=_state_std(state.covariance, 0),
                    speed_std_mps=_state_std(state.covariance, 2) if state.velocity_valid else None,
                    filter_reason=state.filter_reason,
                    reassociated=runtime.reassociated and age_seconds < 0.2,
                )
            )
        for fusion_track_id in retired:
            del self._tracks[fusion_track_id]
        return tuple(output)


class RealtimeMetrics:
    """Collect bounded-stage and fixed-rate timing without mixing clock domains."""

    def __init__(self, period_ns: int = 200_000_000, deadline_tolerance_ns: int = 10_000_000):
        if period_ns <= 0 or deadline_tolerance_ns < 0:
            raise ValueError("metric timing bounds are invalid")
        self.period_ns = period_ns
        self.deadline_tolerance_ns = deadline_tolerance_ns
        self._stages: dict[str, list[float]] = {}
        self._publish_times: list[int] = []
        self._sensor_ages: dict[str, list[float]] = {}
        self._track_counts: list[int] = []
        self._clock_valid_count = 0
        self._lock = Lock()

    def record_stage(self, name: str, duration_ms: float) -> None:
        if not name or duration_ms < 0 or not np.isfinite(duration_ms):
            raise ValueError("stage timing is invalid")
        with self._lock:
            self._stages.setdefault(name, []).append(float(duration_ms))

    def record_publish(
        self,
        monotonic_ns: int,
        sensor_ages_ms: dict[str, float],
        *,
        track_count: int = 0,
        latency_clock_valid: bool = False,
    ) -> None:
        if monotonic_ns < 0 or track_count < 0:
            raise ValueError("publish time and track count must be non-negative")
        with self._lock:
            if self._publish_times and monotonic_ns <= self._publish_times[-1]:
                raise ValueError("publish times must be strictly increasing")
            self._publish_times.append(monotonic_ns)
            self._track_counts.append(track_count)
            self._clock_valid_count += int(latency_clock_valid)
            for name, value in sensor_ages_ms.items():
                if value >= 0 and np.isfinite(value):
                    self._sensor_ages.setdefault(name, []).append(float(value))

    @staticmethod
    def _summary(values: list[float]) -> dict[str, float | int] | None:
        if not values:
            return None
        return {
            "count": len(values),
            "p50": float(np.percentile(values, 50)),
            "p95": float(np.percentile(values, 95)),
            "max": float(max(values)),
        }

    def snapshot(
        self,
        *,
        dropped: dict[str, int] | None = None,
        evicted: dict[str, int] | None = None,
    ) -> dict[str, object]:
        with self._lock:
            stages = {name: list(values) for name, values in self._stages.items()}
            publish_times = list(self._publish_times)
            sensor_ages = {name: list(values) for name, values in self._sensor_ages.items()}
            track_counts = list(self._track_counts)
            clock_valid_count = self._clock_valid_count
        intervals_ms = [
            (right - left) / 1_000_000
            for left, right in zip(publish_times, publish_times[1:])
        ]
        period_ms = self.period_ns / 1_000_000
        deadline_ms = (self.period_ns + self.deadline_tolerance_ns) / 1_000_000
        deadline_misses = sum(value > deadline_ms for value in intervals_ms)
        return {
            "target_hz": 1_000_000_000 / self.period_ns,
            "publish_count": len(publish_times),
            "elapsed_seconds": (
                (publish_times[-1] - publish_times[0]) / 1_000_000_000
                if len(publish_times) >= 2
                else 0.0
            ),
            "published_track_count": self._summary([float(value) for value in track_counts]),
            "maximum_simultaneous_tracks": max(track_counts, default=0),
            "latency_clock_valid_count": clock_valid_count,
            "latency_clock_valid_rate": (
                clock_valid_count / len(publish_times) if publish_times else 0.0
            ),
            "publish_interval_ms": self._summary(intervals_ms),
            "publish_jitter_ms": (
                None
                if not intervals_ms
                else self._summary([abs(value - period_ms) for value in intervals_ms])
            ),
            "deadline_miss_count": deadline_misses,
            "deadline_miss_rate": deadline_misses / len(intervals_ms) if intervals_ms else 0.0,
            "stage_latency_ms": {name: self._summary(values) for name, values in stages.items()},
            "sensor_age_ms": {name: self._summary(values) for name, values in sensor_ages.items()},
            "dropped": dict(dropped or {}),
            "history_evicted": dict(evicted or {}),
        }


def median_clock_offset_ns(samples: Iterable[tuple[int, int]]) -> int | None:
    """Median wall-minus-sensor offset for an explicitly validated clock check."""

    offsets = [wall_ns - sensor_ns for sensor_ns, wall_ns in samples]
    return None if not offsets else int(median(offsets))
