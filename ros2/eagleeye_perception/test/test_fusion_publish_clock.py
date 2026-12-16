import threading
from types import SimpleNamespace

import pytest

from eagleeye_perception import camera_lidar_fusion_node as module


def test_measurement_arriving_during_tick_is_not_published_in_the_past(monkeypatch):
    node = SimpleNamespace(
        _clock_lock=threading.Lock(), _fusion_lock=threading.Lock(),
        _clock_anchor_sensor_ns=1_000, _clock_anchor_monotonic_ns=100,
        _last_state_timestamp_ns=-1,
    )
    times = iter([100, 250])
    monkeypatch.setattr(module.time, 'perf_counter_ns', lambda: next(times))

    def process_pair():
        node._clock_anchor_sensor_ns = 1_100
        node._clock_anchor_monotonic_ns = 200

    class PublicationReached(Exception):
        pass

    def publish(timestamp_ns, **kwargs):
        assert timestamp_ns == 1_150
        assert timestamp_ns >= 1_100
        raise PublicationReached

    node._process_ready_pair = process_pair
    node._state_timestamp_ns = lambda: module.CameraLidarFusionNode._state_timestamp_ns(node)
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1_150))
    node.engine = SimpleNamespace(publish=publish)
    with pytest.raises(PublicationReached):
        module.CameraLidarFusionNode.on_publish_tick(node)


def test_publication_time_remains_increasing_after_anchor_adjustment(monkeypatch):
    node = SimpleNamespace(
        _clock_lock=threading.Lock(), _clock_anchor_sensor_ns=900,
        _clock_anchor_monotonic_ns=100, _last_state_timestamp_ns=1_000,
    )
    monkeypatch.setattr(module.time, 'perf_counter_ns', lambda: 110)
    assert module.CameraLidarFusionNode._state_timestamp_ns(node) == 1_001
    assert module.CameraLidarFusionNode._state_timestamp_ns(node) == 1_002
