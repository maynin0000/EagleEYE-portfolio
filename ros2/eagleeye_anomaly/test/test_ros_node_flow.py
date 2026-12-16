"""ROS message -> MGeo/feature calculator -> TCN -> AnomalyScore integration."""

import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip("rclpy")
torch = pytest.importorskip("torch")
from eagleeye_msgs.msg import TrackedObject, TrackedObjectArray
from eagleeye_ai.anomaly.model import FEATURES, ModelConfig, TCNAutoencoder, UNITS
from eagleeye_anomaly.node import AnomalyNode


def test_ros_messages_reach_anomaly_publisher(tmp_path, monkeypatch):
    links = [{"idx": "lane-0", "points": [[0, 0], [50, 0], [100, 0]],
              "width_start": 4.0, "width_end": 4.0}]
    map_path = tmp_path / "link_set.json"
    map_path.write_text(json.dumps(links), encoding="utf-8")
    model = TCNAutoencoder(ModelConfig())
    checkpoint = tmp_path / "model.pt"
    torch.save({
        "format_version": 1, "model_version": "ros-integration-fixture",
        "model_config": {"timesteps": 25, "hidden": 32, "latent": 16,
                         "kernel_size": 3, "dilations": (1, 2, 4, 8), "dropout": 0.1},
        "state_dict": model.state_dict(), "feature_order": list(FEATURES),
        "units": list(UNITS), "sample_hz": 5,
        "scaler": {"mean": [0.0] * 7, "scale": [1.0] * 7},
        "threshold": 1.0, "behavior_trained": False,
        "behavior_classes_seen": [],
    }, checkpoint)
    rclpy.init(args=["--ros-args", "-p", f"model.checkpoint:={checkpoint}",
                     "-p", f"mgeo.link_set:={map_path}"])
    node = None
    try:
        node = AnomalyNode()
        published = []
        monkeypatch.setattr(node, "publisher", SimpleNamespace(publish=published.append))
        for tick in range(30):
            state_time = 1_000_000_000 + tick * 200_000_000
            frame = TrackedObjectArray()
            frame.header.stamp.sec = state_time // 1_000_000_000
            frame.header.stamp.nanosec = state_time % 1_000_000_000
            obj = TrackedObject()
            obj.id = 1
            obj.classification = TrackedObject.CLASS_VEHICLE
            obj.position.x = tick * 0.5
            obj.position.y = 0.5
            obj.position_valid = True
            obj.velocity.x = 2.5
            obj.velocity_valid = True
            obj.heading = 0.0
            obj.heading_valid = True
            obj.measurement_accepted = True
            obj.tracking_status = "MEASURED"
            obj.confidence = 1.0
            obj.measurement_stamp = frame.header.stamp
            frame.objects.append(obj)
            node.on_tracks(frame)
        assert len(published) >= 2
        assert all(score.track_id == 1 for score in published)
        assert all(math.isfinite(score.score) for score in published)
        assert all(score.window_sec == 5.0 for score in published)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
