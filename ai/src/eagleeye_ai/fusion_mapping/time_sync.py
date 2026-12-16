"""Timestamp synchronization for camera, LiDAR, GPS, and IMU observations."""

from __future__ import annotations

from bisect import bisect_left
from dataclasses import dataclass
from typing import Generic, Iterable, TypeVar


T = TypeVar("T")


@dataclass(frozen=True, slots=True)
class TimestampedSample(Generic[T]):
    """A sensor payload with an explicitly identified alignment and receive clock."""

    timestamp_ns: int
    value: T
    received_at_ns: int | None = None
    timestamp_basis: str = "sensor_acquisition"
    receive_clock_basis: str = "host_epoch"

    def __post_init__(self) -> None:
        if self.timestamp_ns < 0 or (self.received_at_ns is not None and self.received_at_ns < 0):
            raise ValueError("sensor timestamps must be non-negative")
        if self.timestamp_basis not in {"sensor_acquisition", "host_receive", "ros_header"}:
            raise ValueError("unknown timestamp basis")
        if self.receive_clock_basis not in {"host_epoch", "process_monotonic"}:
            raise ValueError("unknown receive clock basis")


@dataclass(frozen=True, slots=True)
class TimeSyncPolicy:
    """Maximum absolute timestamp differences accepted for each sensor."""

    camera_max_delta_ns: int = 100_000_000
    gps_max_delta_ns: int = 200_000_000
    imu_max_delta_ns: int = 100_000_000

    def __post_init__(self) -> None:
        values = (
            self.camera_max_delta_ns,
            self.gps_max_delta_ns,
            self.imu_max_delta_ns,
        )
        if any(value < 0 for value in values):
            raise ValueError("maximum timestamp differences must be non-negative")


@dataclass(frozen=True, slots=True)
class SynchronizedSensorFrame(Generic[T]):
    """Sensor observations selected for one LiDAR acquisition timestamp."""

    timestamp_ns: int
    lidar: TimestampedSample[object]
    camera: TimestampedSample[object] | None
    gps: TimestampedSample[object] | None
    imu: TimestampedSample[object] | None
    camera_delta_ns: int | None
    gps_delta_ns: int | None
    imu_delta_ns: int | None
    valid: bool
    reasons: tuple[str, ...]


def _materialize_monotonic(
    samples: Iterable[TimestampedSample[object]], sensor_name: str
) -> tuple[TimestampedSample[object], ...]:
    result = tuple(samples)
    if any(
        previous.timestamp_ns >= current.timestamp_ns
        for previous, current in zip(result, result[1:])
    ):
        raise ValueError(f"{sensor_name} timestamps must be strictly increasing")
    return result


def _nearest_within(
    samples: tuple[TimestampedSample[object], ...],
    timestamps: tuple[int, ...],
    reference_ns: int,
    max_delta_ns: int,
) -> tuple[TimestampedSample[object] | None, int | None]:
    if not samples:
        return None, None

    insertion = bisect_left(timestamps, reference_ns)
    indices = (insertion - 1, insertion)
    candidates = [samples[index] for index in indices if 0 <= index < len(samples)]
    nearest = min(
        candidates,
        key=lambda sample: (abs(sample.timestamp_ns - reference_ns), sample.timestamp_ns),
    )
    delta_ns = nearest.timestamp_ns - reference_ns
    if abs(delta_ns) > max_delta_ns:
        return None, delta_ns
    return nearest, delta_ns


def synchronize_to_lidar(
    lidar_samples: Iterable[TimestampedSample[object]],
    camera_samples: Iterable[TimestampedSample[object]],
    gps_samples: Iterable[TimestampedSample[object]],
    imu_samples: Iterable[TimestampedSample[object]],
    policy: TimeSyncPolicy | None = None,
) -> tuple[SynchronizedSensorFrame[object], ...]:
    """Select the nearest Camera, GPS, and IMU samples for every LiDAR sample.

    LiDAR acquisition time is the output time base. A sample outside its allowed
    absolute delta is represented by ``None`` and a failure reason; values are
    never replaced with a numeric zero.
    """

    active_policy = policy or TimeSyncPolicy()
    lidar = _materialize_monotonic(lidar_samples, "LiDAR")
    camera = _materialize_monotonic(camera_samples, "Camera")
    gps = _materialize_monotonic(gps_samples, "GPS")
    imu = _materialize_monotonic(imu_samples, "IMU")
    camera_times = tuple(sample.timestamp_ns for sample in camera)
    gps_times = tuple(sample.timestamp_ns for sample in gps)
    imu_times = tuple(sample.timestamp_ns for sample in imu)

    frames: list[SynchronizedSensorFrame[object]] = []
    for lidar_sample in lidar:
        camera_sample, camera_delta = _nearest_within(
            camera, camera_times, lidar_sample.timestamp_ns, active_policy.camera_max_delta_ns
        )
        gps_sample, gps_delta = _nearest_within(
            gps, gps_times, lidar_sample.timestamp_ns, active_policy.gps_max_delta_ns
        )
        imu_sample, imu_delta = _nearest_within(
            imu, imu_times, lidar_sample.timestamp_ns, active_policy.imu_max_delta_ns
        )

        reasons = tuple(
            reason
            for sample, reason in (
                (camera_sample, "CAMERA_TIMESTAMP_OUT_OF_RANGE"),
                (gps_sample, "GPS_TIMESTAMP_OUT_OF_RANGE"),
                (imu_sample, "IMU_TIMESTAMP_OUT_OF_RANGE"),
            )
            if sample is None
        )
        frames.append(
            SynchronizedSensorFrame(
                timestamp_ns=lidar_sample.timestamp_ns,
                lidar=lidar_sample,
                camera=camera_sample,
                gps=gps_sample,
                imu=imu_sample,
                camera_delta_ns=camera_delta,
                gps_delta_ns=gps_delta,
                imu_delta_ns=imu_delta,
                valid=not reasons,
                reasons=reasons,
            )
        )

    return tuple(frames)


def causal_latest(
    samples: Iterable[TimestampedSample[T]],
    reference_ns: int,
    available_by_ns: int,
    max_age_ns: int,
    *,
    timestamp_basis: str,
    receive_clock_basis: str = "host_epoch",
) -> tuple[TimestampedSample[T] | None, int | None]:
    """Select only an already-arrived, non-future sample on a named time axis.

    The two clocks are compared within their own domains. This does not infer
    a GPS/IMU acquisition time from a host receive time or a network latency.
    """
    if min(reference_ns, available_by_ns, max_age_ns) < 0:
        raise ValueError("causal lookup bounds must be non-negative")
    eligible = []
    for index, sample in enumerate(samples):
        if sample.timestamp_basis != timestamp_basis or sample.receive_clock_basis != receive_clock_basis:
            raise ValueError("sensor clock basis differs from lookup basis")
        if sample.received_at_ns is None:
            raise ValueError("causal lookup needs a receive timestamp")
        if sample.timestamp_ns <= reference_ns and sample.received_at_ns <= available_by_ns:
            eligible.append((sample.timestamp_ns, index, sample))
    if not eligible:
        return None, None
    selected = max(eligible)[2]
    age_ns = reference_ns - selected.timestamp_ns
    return (selected if age_ns <= max_age_ns else None), -age_ns


def audit_timestamp_sequence(
    samples: Iterable[TimestampedSample[object]], *, jump_threshold_ns: int,
) -> dict[str, int]:
    """Count raw clock anomalies without sorting, correcting, or dropping data."""
    if jump_threshold_ns <= 0:
        raise ValueError("jump threshold must be positive")
    items = tuple(samples)
    deltas = [right.timestamp_ns - left.timestamp_ns for left, right in zip(items, items[1:])]
    receive_deltas = [
        right.received_at_ns - left.received_at_ns
        for left, right in zip(items, items[1:])
        if left.received_at_ns is not None and right.received_at_ns is not None
    ]
    return {
        "sample_count": len(items),
        "alignment_duplicate_count": sum(delta == 0 for delta in deltas),
        "alignment_reversal_count": sum(delta < 0 for delta in deltas),
        "alignment_jump_count": sum(delta > jump_threshold_ns for delta in deltas),
        "receive_duplicate_count": sum(delta == 0 for delta in receive_deltas),
        "receive_reversal_count": sum(delta < 0 for delta in receive_deltas),
        "receive_jump_count": sum(delta > jump_threshold_ns for delta in receive_deltas),
        "missing_receive_count": sum(item.received_at_ns is None for item in items),
    }


def synchronize_causally_to_lidar(
    lidar_samples: Iterable[TimestampedSample[object]],
    camera_samples: Iterable[TimestampedSample[object]],
    gps_samples: Iterable[TimestampedSample[object]],
    imu_samples: Iterable[TimestampedSample[object]],
    policy: TimeSyncPolicy | None = None,
) -> tuple[SynchronizedSensorFrame[object], ...]:
    """Recreate sensor-arrival decisions at each completed LiDAR frame.

    Camera/LiDAR align by acquisition epoch. GPS/IMU have only recorded host
    receive timestamps, so they align to the LiDAR receive epoch as proxies.
    Detector computation time is not encoded in raw sensor files.
    """
    active_policy = policy or TimeSyncPolicy()
    lidar = _materialize_monotonic(lidar_samples, "LiDAR")
    camera = tuple(camera_samples)
    gps = tuple(gps_samples)
    imu = tuple(imu_samples)
    result = []
    for lidar_sample in lidar:
        if lidar_sample.timestamp_basis != "sensor_acquisition" or lidar_sample.received_at_ns is None:
            raise ValueError("LiDAR acquisition and receive timestamps are required")
        cutoff = lidar_sample.received_at_ns
        camera_sample, camera_delta = causal_latest(
            camera, lidar_sample.timestamp_ns, cutoff, active_policy.camera_max_delta_ns,
            timestamp_basis="sensor_acquisition",
        )
        gps_sample, gps_delta = causal_latest(
            gps, cutoff, cutoff, active_policy.gps_max_delta_ns,
            timestamp_basis="host_receive",
        )
        imu_sample, imu_delta = causal_latest(
            imu, cutoff, cutoff, active_policy.imu_max_delta_ns,
            timestamp_basis="host_receive",
        )
        reasons = tuple(reason for sample, reason in (
            (camera_sample, "CAMERA_UNAVAILABLE_OR_STALE"),
            (gps_sample, "GPS_UNAVAILABLE_OR_STALE"),
            (imu_sample, "IMU_UNAVAILABLE_OR_STALE"),
        ) if sample is None)
        result.append(SynchronizedSensorFrame(
            lidar_sample.timestamp_ns, lidar_sample, camera_sample, gps_sample, imu_sample,
            camera_delta, gps_delta, imu_delta, not reasons, reasons,
        ))
    return tuple(result)
