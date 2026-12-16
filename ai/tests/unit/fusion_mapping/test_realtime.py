import pytest

from eagleeye_ai.fusion_mapping import (
    EgoPose,
    load_motion_heading_config,
    load_track_reassociation_config,
    load_vehicle_state_filter_config,
)
from eagleeye_ai.fusion_mapping.realtime import (
    CausalSampleBuffer,
    LatestValueSlot,
    RealtimeMappedObservation,
    RealtimeMetrics,
    RealtimeVehicleStateEngine,
    TimestampedRuntimeSample,
)


AI_ROOT = __import__("pathlib").Path(__file__).resolve().parents[3]
CONFIG = AI_ROOT / "configs" / "fusion_mapping"


def sample(timestamp_ns, value):
    return TimestampedRuntimeSample(timestamp_ns, timestamp_ns + 10, value)


def observation(track_id, x, appearance=None):
    return RealtimeMappedObservation(
        camera_track_id=track_id,
        center_relative_x=x,
        center_relative_y=0.0,
        center_covariance_xy=(0.04, 0.0, 0.0, 0.04),
        point_count=40,
        range_std_m=0.1,
        association_confidence=0.9,
        appearance=appearance,
    )


def engine():
    return RealtimeVehicleStateEngine(
        load_vehicle_state_filter_config(CONFIG / "vehicle_state_filter.json"),
        load_track_reassociation_config(CONFIG / "track_reassociation.json"),
        load_motion_heading_config(CONFIG / "motion_heading.json"),
    )


def test_latest_slot_drops_superseded_work():
    slot = LatestValueSlot[int]()
    slot.put(1)
    slot.put(2)
    assert slot.take() == 2
    assert slot.take() is None
    assert slot.dropped_count == 1
    assert slot.maximum_depth == 1


def test_causal_buffer_never_returns_future_sample():
    buffer = CausalSampleBuffer[str](3)
    assert buffer.append(sample(100, "past"))
    assert buffer.append(sample(300, "future"))
    assert buffer.latest_at_or_before(200).value == "past"
    assert buffer.latest_at_or_before(50) is None
    assert buffer.latest_at_or_before(250, max_age_ns=100) is None
    assert buffer.latest_at_or_before(200, available_by_ns=105) is None
    assert buffer.latest_at_or_before(200, available_by_ns=210).value == "past"
    assert not buffer.append(sample(250, "out-of-order"))
    assert buffer.dropped_count == 1
    assert buffer.rejected_count == 1
    assert buffer.evicted_count == 0


def test_causal_buffer_separates_history_eviction_from_rejection():
    buffer = CausalSampleBuffer[str](2)
    assert buffer.append(sample(100, "first"))
    assert buffer.append(sample(200, "second"))
    assert buffer.append(sample(300, "third"))
    assert buffer.evicted_count == 1
    assert buffer.rejected_count == 0
    assert buffer.dropped_count == 1


def test_realtime_engine_publishes_measured_predicted_and_lost_states():
    active = engine()
    t0 = 1_000_000_000
    pose = EgoPose(t0, 100.0, 200.0, 0.0)
    active.ingest(t0, pose, [observation(7, 10.0)])
    active.ingest(t0 + 200_000_000, EgoPose(t0 + 200_000_000, 100.0, 200.0, 0.0), [observation(7, 11.0)])

    measured = active.publish(t0 + 200_000_000, published_at_ns=t0 + 250_000_000)[0]
    predicted = active.publish(t0 + 400_000_000, published_at_ns=t0 + 450_000_000)[0]
    lost = active.publish(t0 + 800_000_000, published_at_ns=t0 + 850_000_000)[0]

    assert measured.tracking_status == "MEASURED"
    assert measured.velocity_valid and measured.velocity_x == pytest.approx(5.0, rel=0.1)
    assert measured.position_std_m is not None and measured.position_std_m >= 0
    assert measured.speed_std_mps is not None and measured.speed_std_mps >= 0
    assert predicted.tracking_status == "PREDICTED"
    assert predicted.measurement_age_ms == pytest.approx(200.0)
    assert predicted.position_std_m is not None
    assert predicted.position_std_m >= measured.position_std_m
    assert lost.tracking_status == "LOST"
    assert not lost.position_valid and not lost.velocity_valid
    assert lost.speed_std_mps is None


def test_realtime_engine_rejects_future_pose():
    active = engine()
    with pytest.raises(ValueError, match="future Ego pose"):
        active.ingest(100, EgoPose(101, 0.0, 0.0, 0.0), [observation(1, 5.0)])


def test_realtime_engine_ignores_one_camera_outlier_without_changing_its_id():
    active = engine()
    start = 1_000_000_000
    first = (1.0, 0.0)
    second = (0.0, 1.0)
    for offset, positions in (
        (0, (10.0, 20.0)),
        (200_000_000, (11.0, 20.1)),
        (400_000_000, (35.0, 20.2)),
    ):
        timestamp = start + offset
        active.ingest(timestamp, EgoPose(timestamp, 0.0, 0.0, 0.0), [
            observation(1, positions[0], first),
            observation(2, positions[1], second),
        ])

    ignored = active.publish(start + 400_000_000, published_at_ns=start + 450_000_000)
    assert len(ignored) == 2
    assert ignored[0].fusion_track_id == 1
    assert ignored[0].source_timestamp_ns == start + 200_000_000
    assert not ignored[0].measurement_accepted
    assert ignored[0].position_x < 20.0

    active.ingest(start + 600_000_000, EgoPose(start + 600_000_000, 0.0, 0.0, 0.0), [
        observation(1, 12.0, first), observation(2, 20.3, second),
    ])
    recovered = active.publish(start + 600_000_000, published_at_ns=start + 650_000_000)
    assert len(recovered) == 2
    assert recovered[0].fusion_track_id == 1
    assert recovered[0].source_timestamp_ns == start + 600_000_000
    assert recovered[0].position_x == pytest.approx(12.0, abs=1.0)


def test_realtime_last_position_recovery_resets_stale_motion_but_keeps_id():
    active = engine()
    start = 1_000_000_000
    first = (1.0, 0.0)
    second = (0.0, 1.0)
    for offset, positions in (
        (0, (10.0, 20.0)),
        (200_000_000, (14.0, 20.1)),
        (400_000_000, (35.0, 20.2)),
    ):
        timestamp = start + offset
        active.ingest(timestamp, EgoPose(timestamp, 0.0, 0.0, 0.0), [
            observation(1, positions[0], first),
            observation(2, positions[1], second),
        ])

    recovered_at = start + 1_500_000_000
    active.ingest(recovered_at, EgoPose(recovered_at, 0.0, 0.0, 0.0), [
        observation(1, 15.0, first),
    ])
    state = active.publish(recovered_at, published_at_ns=recovered_at + 50_000_000)[0]
    assert state.fusion_track_id == 1
    assert state.position_x == pytest.approx(15.0)
    assert not state.velocity_valid
    assert state.source_timestamp_ns == recovered_at


def test_runtime_metrics_separates_period_jitter_stage_and_sensor_age():
    metrics = RealtimeMetrics()
    metrics.record_stage("yolo", 20.0)
    metrics.record_stage("yolo", 30.0)
    metrics.record_publish(
        0, {"camera": 50.0, "lidar": 30.0}, track_count=1, latency_clock_valid=True
    )
    metrics.record_publish(
        200_000_000,
        {"camera": 60.0, "lidar": 40.0},
        track_count=2,
        latency_clock_valid=True,
    )
    metrics.record_publish(430_000_000, {"camera": 70.0, "lidar": 50.0}, track_count=5)

    result = metrics.snapshot(dropped={"camera": 2})

    assert result["target_hz"] == 5.0
    assert result["elapsed_seconds"] == pytest.approx(0.43)
    assert result["publish_interval_ms"]["p50"] == 215.0
    assert result["deadline_miss_count"] == 1
    assert result["stage_latency_ms"]["yolo"]["p95"] == pytest.approx(29.5)
    assert result["sensor_age_ms"]["camera"]["max"] == 70.0
    assert result["maximum_simultaneous_tracks"] == 5
    assert result["latency_clock_valid_rate"] == pytest.approx(2 / 3)
    assert result["dropped"] == {"camera": 2}
