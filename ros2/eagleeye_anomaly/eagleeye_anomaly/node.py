"""5 Hz fused vehicle states -> seven features -> per-track TCN scores."""

from __future__ import annotations

import json
import hashlib
import os
from pathlib import Path
import sys
from time import monotonic_ns, perf_counter_ns

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from eagleeye_ai.anomaly.runtime import Predictor
from eagleeye_ai.anomaly.streaming import StreamingAnomalyPipeline, StreamingContract
from eagleeye_common import dds_env
from eagleeye_msgs.msg import AnomalyScore, TrackedObject, TrackedObjectArray

from .stream_adapter import build_observation, stamp_ns


class AnomalyNode(Node):
    def __init__(self) -> None:
        super().__init__("eagleeye_anomaly")
        ai_root = Path(os.environ.get("EAGLEEYE_AI_ROOT", Path.cwd() / "ai")).resolve()
        if not (ai_root / "feature" / "runtime").is_dir():
            raise RuntimeError("Set EAGLEEYE_AI_ROOT to the repository ai directory")
        sys.path.insert(0, str(ai_root))
        from feature.runtime import FEATURE_NAMES, FeatureSampleCalculator
        from feature.runtime.velocity_acceleration_utils import find_lane, make_lane_segments

        self._find_lane = find_lane
        self.declare_parameter("model.checkpoint", "")
        self.declare_parameter("model.device", "cpu")
        self.declare_parameter("metrics.output", "/tmp/eagleeye_anomaly_metrics.json")
        self.declare_parameter("model.contract", str(ai_root / "configs" / "pipelines" / "active_model.yaml"))
        self.declare_parameter("mgeo.link_set", str(
            ai_root.parent / "ros2" / "reference" / "morai_standard" / "morai_standard"
            / "autonomous_driving" / "mgeo" / "lib" / "mgeo_data" / "R_KR_PG_KIAPI" / "link_set.json"
        ))
        self.declare_parameter("mgeo.max_lane_distance_m", 3.5)
        checkpoint = str(self.get_parameter("model.checkpoint").value)
        if not checkpoint or not Path(checkpoint).is_file():
            raise ValueError("A trained model checkpoint is required: model.checkpoint")
        link_set = str(self.get_parameter("mgeo.link_set").value) or str(
            ai_root.parent / "ros2" / "reference" / "morai_standard" / "morai_standard"
            / "autonomous_driving" / "mgeo" / "lib" / "mgeo_data"
            / "R_KR_PG_KIAPI" / "link_set.json"
        )
        links = json.loads(Path(link_set).read_text(encoding="utf-8"))
        self.lane_segments = make_lane_segments(links)
        self.max_lane_distance_m = float(self.get_parameter("mgeo.max_lane_distance_m").value)
        if self.max_lane_distance_m <= 0:
            raise ValueError("mgeo.max_lane_distance_m must be positive")
        contract = StreamingContract.load(
            str(self.get_parameter("model.contract").value), FEATURE_NAMES
        )
        predictor = Predictor(checkpoint, str(self.get_parameter("model.device").value))
        self.pipeline = StreamingAnomalyPipeline(
            FeatureSampleCalculator(links), predictor, contract
        )
        self.publisher = self.create_publisher(AnomalyScore, "/ai/anomaly", qos_profile_sensor_data)
        self._metrics_path = Path(str(self.get_parameter("metrics.output").value))
        self._checkpoint_sha256 = hashlib.sha256(Path(checkpoint).read_bytes()).hexdigest()
        self._metrics_started_ns = monotonic_ns()
        self._message_count = 0
        self._vehicle_count = 0
        self._callback_durations_ms: list[float] = []
        self.create_timer(5.0, self.flush_metrics)
        self.subscription = self.create_subscription(
            TrackedObjectArray, "/perception/tracks", self.on_tracks, qos_profile_sensor_data
        )
        self.get_logger().info("7-feature 25-sample TCN ready; source=/perception/tracks")

    def on_tracks(self, message: TrackedObjectArray) -> None:
        callback_started_ns = perf_counter_ns()
        self._message_count += 1
        timestamp_ns = stamp_ns(message.header.stamp)
        self.pipeline.prune(timestamp_ns)
        for obj in message.objects:
            if obj.id == 0 or obj.classification != TrackedObject.CLASS_VEHICLE:
                continue  # TrackedObject.id=0 means untracked in the ROS contract.
            self._vehicle_count += 1
            lane = None
            if obj.position_valid:
                lane = self._find_lane(
                    float(obj.position.x), float(obj.position.y), self.lane_segments
                )
            observation = build_observation(
                obj, timestamp_ns, lane,
                max_lane_distance_m=self.max_lane_distance_m,
                max_prediction_age_ns=self.pipeline.contract.max_prediction_age_ns,
                max_prediction_position_std_m=self.pipeline.contract.max_prediction_position_std_m,
            )
            result = self.pipeline.ingest(observation)
            if result is None:
                continue
            score = AnomalyScore()
            score.header = message.header
            score.track_id = result["tracking_id"]
            score.score = result["score"]
            score.evidence_codes = ["UNKNOWN"] if result["above_threshold"] else []
            score.evidence_values = [result["raw_error"]] if result["above_threshold"] else []
            score.window_sec = result["window_sec"]
            score.model_version = result["model_version"]
            self.publisher.publish(score)
        self._callback_durations_ms.append((perf_counter_ns() - callback_started_ns) / 1_000_000)

    def flush_metrics(self) -> None:
        durations = sorted(self._callback_durations_ms)
        p95 = durations[min(len(durations) - 1, int(0.95 * len(durations)))] if durations else None
        elapsed_s = (monotonic_ns() - self._metrics_started_ns) / 1_000_000_000
        payload = {
            "schema_version": 1,
            "runtime": {
                "elapsed_seconds": elapsed_s,
                "track_message_count": self._message_count,
                "vehicle_observation_count": self._vehicle_count,
                "valid_feature_count": self.pipeline.valid_feature_count,
                "inference_count": self.pipeline.inference_count,
                "valid_feature_by_track": self.pipeline.valid_feature_by_track,
                "inference_by_track": self.pipeline.inference_by_track,
                "callback_processing_p95_ms": p95,
                "queue_wait_ms": None,
                "queue_depth": None,
                "sensor_to_result_ms": None,
                "latency_clock_basis": "host_monotonic_callback_processing_only",
            },
            "model": {
                "checkpoint_sha256": self._checkpoint_sha256,
                "version": self.pipeline.predictor.version,
                "device": str(self.get_parameter("model.device").value),
            },
        }
        self._metrics_path.parent.mkdir(parents=True, exist_ok=True)
        pending = self._metrics_path.with_suffix(self._metrics_path.suffix + ".tmp")
        pending.write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        pending.replace(self._metrics_path)


def main(args=None) -> None:
    dds_env.claim_participant_index(dds_env.INDEX_ANOMALY)
    rclpy.init(args=args)
    node = AnomalyNode()
    try:
        rclpy.spin(node)
    finally:
        node.flush_metrics()
        node.destroy_node()
        rclpy.shutdown()
