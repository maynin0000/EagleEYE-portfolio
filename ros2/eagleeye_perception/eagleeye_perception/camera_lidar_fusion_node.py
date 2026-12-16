"""5 Hz causal Camera-YOLO-LiDAR vehicle-state publisher.

The node keeps sensor callbacks short, runs YOLO on a capacity-one worker queue,
and publishes the offline-validated map-state filter on a fixed 200 ms timer.
Only samples that have arrived are used. Camera and Ego pose lookups are causal:
their acquisition timestamps must not be newer than the LiDAR measurement.
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import threading
import time

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, Vector3
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, PointCloud2
from std_msgs.msg import String
from .camera_tracks_node import camera_targets
from .camera_identity import camera_sensor_ids

from eagleeye_ai.detection import TrackerConfig, UltralyticsVehicleTracker
from eagleeye_ai.fusion_mapping import (
    CameraCalibration,
    CausalSampleBuffer,
    EgoPose,
    LidarAssociationPolicy,
    LatestValueSlot,
    RealtimeMappedObservation,
    RealtimeMetrics,
    RealtimeVehicleStateEngine,
    SensorPose,
    TimestampedRuntimeSample,
    associate_lidar_to_tracks,
    load_motion_heading_config,
    load_sensor_rig_calibration,
    load_track_reassociation_config,
    load_vehicle_center_calibrations,
    load_vehicle_state_filter_config,
    project_lidar_to_image,
)
from eagleeye_common import dds_env
from eagleeye_msgs.msg import TrackedObject, TrackedObjectArray

from .morai_topics import BRIDGE_TOPICS
from .perception.lidar_cluster import pointcloud2_to_xyz


TOPIC_POSE = "/perception/pose"
TOPIC_TRACKS = "/perception/tracks"


def _message_time_ns(message) -> int:
    stamp = message.header.stamp
    value = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
    return value


def _time_message(timestamp_ns: int) -> Time:
    message = Time()
    message.sec = int(timestamp_ns // 1_000_000_000)
    message.nanosec = int(timestamp_ns % 1_000_000_000)
    return message


def _yaw_from_quaternion(message) -> float:
    x, y, z, w = message.x, message.y, message.z, message.w
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _find_ai_root() -> Path:
    configured = os.environ.get("EAGLEEYE_AI_ROOT")
    if configured:
        candidate = Path(configured).expanduser().resolve()
        if (candidate / "src" / "eagleeye_ai").is_dir():
            return candidate
        raise RuntimeError(f"EAGLEEYE_AI_ROOT does not contain eagleeye_ai: {candidate}")
    candidates = [Path.cwd() / "ai", Path.cwd().parent / "ai"]
    candidates.extend(parent / "ai" for parent in Path(__file__).resolve().parents)
    for candidate in candidates:
        if (candidate / "src" / "eagleeye_ai").is_dir():
            return candidate.resolve()
    raise RuntimeError("AI root not found; set EAGLEEYE_AI_ROOT to the repository ai directory")


def _sensor_pose(document: dict) -> SensorPose:
    return SensorPose(
        x=float(document["x"]),
        y=float(document["y"]),
        z=float(document["z"]),
        roll=math.radians(float(document["roll_deg"])),
        pitch=math.radians(float(document["pitch_deg"])),
        yaw=math.radians(float(document["yaw_deg"])),
    )


class CameraLidarFusionNode(Node):
    def __init__(self) -> None:
        super().__init__("camera_lidar_fusion")
        ai_root = _find_ai_root()
        repository_root = ai_root.parent
        package_share = Path(get_package_share_directory("eagleeye_perception"))

        self.declare_parameter("publish.rate_hz", 5.0)
        self.declare_parameter("output.topic", TOPIC_TRACKS)
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("model", str(repository_root / "yolo11n.pt"))
        self.declare_parameter("device", "0")
        self.declare_parameter("candidate_confidence", 0.15)
        self.declare_parameter("warmup.frames", 2)
        self.declare_parameter(
            "calibration",
            str(package_share / "config" / "camera_lidar_fusion.json"),
        )
        self.declare_parameter(
            "metrics.output",
            "/tmp/eagleeye_camera_lidar_fusion_metrics.json",
        )

        self.rate_hz = float(self.get_parameter("publish.rate_hz").value)
        if self.rate_hz <= 0:
            raise ValueError("publish.rate_hz must be positive")
        self.output_topic = str(self.get_parameter("output.topic").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.metrics_path = Path(str(self.get_parameter("metrics.output").value))
        calibration_path = Path(str(self.get_parameter("calibration").value))
        runtime_config = json.loads(calibration_path.read_text(encoding="utf-8"))
        synchronization = runtime_config["synchronization"]
        self.camera_max_age_ns = round(float(synchronization["camera_max_age_ms"]) * 1_000_000)
        self.pose_max_age_ns = round(float(synchronization["pose_max_age_ms"]) * 1_000_000)
        self.wall_clock_tolerance_ns = round(
            float(runtime_config["clock_validation"]["maximum_wall_offset_seconds"])
            * 1_000_000_000
        )

        camera = runtime_config["camera"]
        lidar = runtime_config["lidar3d"]
        self.camera_calibration = CameraCalibration(
            width=int(camera["width"]),
            height=int(camera["height"]),
            fx=float(camera["fx"]),
            fy=float(camera["fy"]),
            cx=float(camera["cx"]),
            cy=float(camera["cy"]),
        )
        camera_pose = _sensor_pose(camera["pose_flu"])
        lidar_pose = _sensor_pose(lidar["pose_flu"])
        config_root = ai_root / "configs" / "fusion_mapping"
        rig = load_sensor_rig_calibration(config_root / "sensor_rig_calibration.json")
        self.camera_pose = rig.correct_camera(int(camera["sensor_id"]), camera_pose)
        self.lidar_pose = rig.correct_lidar3d(int(lidar["sensor_id"]), lidar_pose)
        self.center_calibrations = load_vehicle_center_calibrations(
            config_root / "vehicle_center_calibration_v2.json"
        )
        if self.center_calibrations.split_id != rig.split_id:
            raise ValueError("sensor-rig and vehicle-center calibration split IDs do not match")
        filter_path = config_root / "vehicle_state_filter.json"
        reassociation_path = config_root / "track_reassociation.json"
        heading_path = config_root / "motion_heading.json"
        self.engine = RealtimeVehicleStateEngine(
            load_vehicle_state_filter_config(filter_path),
            load_track_reassociation_config(reassociation_path),
            load_motion_heading_config(heading_path),
        )

        tracker_config = TrackerConfig(
            model=str(self.get_parameter("model").value),
            tracker=ai_root / "configs" / "botsort_vehicle_reid.yaml",
            confidence=float(self.get_parameter("candidate_confidence").value),
            device=str(self.get_parameter("device").value) or None,
        )
        model_started = time.perf_counter_ns()
        self.tracker = UltralyticsVehicleTracker.load(tracker_config)
        self.metrics = RealtimeMetrics(period_ns=round(1_000_000_000 / self.rate_hz))
        self.metrics.record_stage("model_load", (time.perf_counter_ns() - model_started) / 1_000_000)
        warmup_frames = int(self.get_parameter("warmup.frames").value)
        if warmup_frames < 0:
            raise ValueError("warmup.frames must be non-negative")
        blank = np.zeros((self.camera_calibration.height, self.camera_calibration.width, 3), dtype=np.uint8)
        for sequence in range(warmup_frames):
            started = time.perf_counter_ns()
            self.tracker.track(blank, acquired_at_ns=sequence, frame_sequence=sequence)
            self.metrics.record_stage("warmup", (time.perf_counter_ns() - started) / 1_000_000)
        self._camera_sequence = warmup_frames
        self.runtime_metadata = {
            "model": tracker_config.model,
            "device": tracker_config.device or "auto",
            "warmup_frames": warmup_frames,
            "runtime_config": str(calibration_path),
            "sensor_rig_split_id": rig.split_id,
            "vehicle_center_split_id": self.center_calibrations.split_id,
            "filter_config": str(filter_path),
            "reassociation_config": str(reassociation_path),
            "motion_heading_config": str(heading_path),
            "causal_policy": "camera<=lidar and pose<=lidar",
            "queue_policy": "camera latest-only; bounded causal histories",
        }

        self.image_slot = LatestValueSlot[TimestampedRuntimeSample[bytes]]()
        self.camera_results = CausalSampleBuffer(
            int(synchronization["camera_history_frames"])
        )
        self.lidar_frames = CausalSampleBuffer(
            int(synchronization["lidar_history_frames"])
        )
        self.pose_history = CausalSampleBuffer(
            int(synchronization["pose_history_frames"])
        )
        self._image_ready = threading.Event()
        self._worker_stop = threading.Event()
        self._worker = threading.Thread(target=self._camera_worker, daemon=True)
        self._worker.start()

        self._last_fused_lidar_ns = -1
        self._last_state_timestamp_ns = -1
        self._clock_anchor_sensor_ns: int | None = None
        self._clock_anchor_monotonic_ns: int | None = None
        self._last_pair_ready_monotonic_ns: int | None = None
        self._last_source_timestamp_ns: int | None = None
        self._last_camera_timestamp_ns: int | None = None
        self._last_lidar_timestamp_ns: int | None = None
        self._last_pose_timestamp_ns: int | None = None
        self._dropped_lidar_frames = 0
        self._fusion_lock = threading.Lock()
        self._clock_lock = threading.Lock()

        sensor_group = ReentrantCallbackGroup()
        publish_group = MutuallyExclusiveCallbackGroup()
        report_group = MutuallyExclusiveCallbackGroup()
        qos = qos_profile_sensor_data
        self.create_subscription(
            CompressedImage,
            BRIDGE_TOPICS["image"],
            self.on_image,
            qos,
            callback_group=sensor_group,
        )
        self.create_subscription(
            PointCloud2,
            BRIDGE_TOPICS["lidar"],
            self.on_lidar,
            qos,
            callback_group=sensor_group,
        )
        self.create_subscription(
            Odometry,
            TOPIC_POSE,
            self.on_pose,
            qos,
            callback_group=sensor_group,
        )
        self.camera_publisher = self.create_publisher(String, '/perception/camera_targets', qos_profile_sensor_data)
        self.publisher = self.create_publisher(
            TrackedObjectArray,
            self.output_topic,
            qos,
        )
        self.create_timer(1.0 / self.rate_hz, self.on_publish_tick, callback_group=publish_group)
        self.create_timer(1.0, self.on_report_tick, callback_group=report_group)
        self.get_logger().info(
            f"Camera-LiDAR YOLO 융합 → {self.output_topic} {self.rate_hz:.1f} Hz "
            f"model={tracker_config.model} device={tracker_config.device or 'auto'}"
        )

    def on_image(self, message: CompressedImage) -> None:
        timestamp_ns = _message_time_ns(message)
        if timestamp_ns <= 0:
            return
        received_at_ns = time.perf_counter_ns()
        self.image_slot.put(
            TimestampedRuntimeSample(timestamp_ns, received_at_ns, bytes(message.data))
        )
        self._image_ready.set()

    def on_lidar(self, message: PointCloud2) -> None:
        timestamp_ns = _message_time_ns(message)
        if timestamp_ns <= 0:
            return
        started = time.perf_counter_ns()
        points = pointcloud2_to_xyz(message, stride=1)
        received_at_ns = time.perf_counter_ns()
        self.metrics.record_stage("lidar_decode", (received_at_ns - started) / 1_000_000)
        with self._clock_lock:
            if self.lidar_frames.append(
                TimestampedRuntimeSample(timestamp_ns, received_at_ns, points)
            ):
                self._clock_anchor_sensor_ns = timestamp_ns
                self._clock_anchor_monotonic_ns = received_at_ns

    def on_pose(self, message: Odometry) -> None:
        timestamp_ns = _message_time_ns(message)
        if timestamp_ns <= 0:
            return
        position = message.pose.pose.position
        pose = EgoPose(
            timestamp_ns,
            float(position.x),
            float(position.y),
            _yaw_from_quaternion(message.pose.pose.orientation),
        )
        self.pose_history.append(
            TimestampedRuntimeSample(timestamp_ns, time.perf_counter_ns(), pose)
        )

    def _camera_worker(self) -> None:
        while not self._worker_stop.is_set():
            self._image_ready.wait(0.1)
            self._image_ready.clear()
            sample = self.image_slot.take()
            if sample is None:
                continue
            decode_started = time.perf_counter_ns()
            image = cv2.imdecode(np.frombuffer(sample.value, dtype=np.uint8), cv2.IMREAD_COLOR)
            decoded_at = time.perf_counter_ns()
            self.metrics.record_stage("camera_decode", (decoded_at - decode_started) / 1_000_000)
            if image is None:
                continue
            try:
                tracked = self.tracker.track(
                    image,
                    acquired_at_ns=sample.timestamp_ns,
                    frame_sequence=self._camera_sequence,
                )
            except Exception as error:  # noqa: BLE001
                self.get_logger().error(f"YOLO 추론 실패: {error}")
                continue
            finished_at = time.perf_counter_ns()
            self.metrics.record_stage("yolo_tracking", (finished_at - decoded_at) / 1_000_000)
            self._camera_sequence += 1
            self.camera_results.append(
                TimestampedRuntimeSample(
                    sample.timestamp_ns,
                    finished_at,
                    tracked.frame,
                )
            )

    def _latest_ready_pair(self):
        decision_at_ns = time.perf_counter_ns()
        for lidar in reversed(self.lidar_frames.snapshot()):
            if lidar.timestamp_ns <= self._last_fused_lidar_ns:
                break
            if lidar.received_at_ns > decision_at_ns:
                continue
            camera = self.camera_results.latest_at_or_before(
                lidar.timestamp_ns,
                max_age_ns=self.camera_max_age_ns,
                available_by_ns=decision_at_ns,
            )
            pose = self.pose_history.latest_at_or_before(
                lidar.timestamp_ns,
                max_age_ns=self.pose_max_age_ns,
                available_by_ns=decision_at_ns,
            )
            if camera is not None and pose is not None:
                return camera, lidar, pose
        return None

    def _process_ready_pair(self) -> None:
        pair = self._latest_ready_pair()
        if pair is None:
            return
        camera, lidar, pose = pair
        self._dropped_lidar_frames += sum(
            self._last_fused_lidar_ns < sample.timestamp_ns < lidar.timestamp_ns
            for sample in self.lidar_frames.snapshot()
        )
        started = time.perf_counter_ns()
        projected = project_lidar_to_image(
            lidar.value,
            self.lidar_pose,
            self.camera_pose,
            self.camera_calibration,
            max_range_m=80.0,
        )
        associated = associate_lidar_to_tracks(
            projected,
            camera.value.detections,
            LidarAssociationPolicy(),
            center_calibrations=self.center_calibrations,
        )
        mapped = []
        appearance_by_track = {
            detection.track_id: detection.appearance
            for detection in camera.value.detections
        }
        for item in associated:
            if (
                not item.lidar_matched
                or item.center_relative_x is None
                or item.center_relative_y is None
                or item.range_std_m is None
            ):
                continue
            mapped.append(
                RealtimeMappedObservation(
                    camera_track_id=item.track_id,
                    center_relative_x=item.center_relative_x,
                    center_relative_y=item.center_relative_y,
                    center_covariance_xy=item.center_covariance_xy,
                    point_count=item.point_count,
                    range_std_m=item.range_std_m,
                    association_confidence=item.confidence,
                    appearance=appearance_by_track.get(item.track_id),
                )
            )
        mapped_at = time.perf_counter_ns()
        self.metrics.record_stage("lidar_mapping", (mapped_at - started) / 1_000_000)
        with self._fusion_lock:
            self.engine.ingest(lidar.timestamp_ns, pose.value, mapped)
        state_at = time.perf_counter_ns()
        self.metrics.record_stage("state_update", (state_at - mapped_at) / 1_000_000)
        self.metrics.record_stage("fusion_total", (state_at - started) / 1_000_000)
        self._last_fused_lidar_ns = lidar.timestamp_ns
        self._last_pair_ready_monotonic_ns = max(
            camera.received_at_ns,
            lidar.received_at_ns,
            pose.received_at_ns,
        )
        self._last_source_timestamp_ns = lidar.timestamp_ns
        self._last_camera_timestamp_ns = camera.timestamp_ns
        self._last_lidar_timestamp_ns = lidar.timestamp_ns
        self._last_pose_timestamp_ns = pose.timestamp_ns

    def _state_timestamp_ns(self) -> int:
        # Sample publication time after fusion, atomically with the LiDAR clock
        # anchor. The tick's start can predate a measurement ingested this tick.
        with self._clock_lock:
            monotonic_ns = time.perf_counter_ns()
            candidate = 0
            if self._clock_anchor_sensor_ns is not None and self._clock_anchor_monotonic_ns is not None:
                candidate = self._clock_anchor_sensor_ns + (
                    monotonic_ns - self._clock_anchor_monotonic_ns
                )
            candidate = max(candidate, self._last_state_timestamp_ns + 1)
            self._last_state_timestamp_ns = candidate
            return candidate

    def _data_age_ms(self, state_timestamp_ns: int, source_timestamp_ns: int | None) -> float:
        if source_timestamp_ns is None:
            return -1.0
        return float(max(0, state_timestamp_ns - source_timestamp_ns) / 1_000_000)

    def on_publish_tick(self) -> None:
        publish_started = time.perf_counter_ns()
        self._process_ready_pair()
        state_timestamp_ns = self._state_timestamp_ns()
        published_at_ns = self.get_clock().now().nanoseconds
        with self._fusion_lock:
            states = self.engine.publish(
                state_timestamp_ns,
                published_at_ns=published_at_ns,
            )
        message = TrackedObjectArray()
        message.header.stamp = _time_message(state_timestamp_ns)
        message.header.frame_id = self.frame_id
        message.published_at = _time_message(published_at_ns)
        message.latency_clock_valid = (
            abs(published_at_ns - state_timestamp_ns) <= self.wall_clock_tolerance_ns
        )
        message.end_to_end_latency_ms = (
            self._data_age_ms(published_at_ns, self._last_source_timestamp_ns)
            if message.latency_clock_valid
            else -1.0
        )
        message.processing_latency_ms = (
            (publish_started - self._last_pair_ready_monotonic_ns) / 1_000_000
            if self._last_pair_ready_monotonic_ns is not None
            else -1.0
        )
        message.camera_age_ms = self._data_age_ms(
            state_timestamp_ns, self._last_camera_timestamp_ns
        )
        message.lidar_age_ms = self._data_age_ms(
            state_timestamp_ns, self._last_lidar_timestamp_ns
        )
        message.pose_age_ms = self._data_age_ms(
            state_timestamp_ns, self._last_pose_timestamp_ns
        )
        message.dropped_camera_frames = int(self.image_slot.dropped_count)
        message.dropped_lidar_frames = int(
            self._dropped_lidar_frames + self.lidar_frames.rejected_count
        )
        for state in states:
            item = TrackedObject()
            item.id = state.fusion_track_id
            item.classification = TrackedObject.CLASS_VEHICLE
            item.position = Point(
                x=state.position_x or 0.0,
                y=state.position_y or 0.0,
                z=0.0,
            )
            item.velocity = Vector3(
                x=state.velocity_x or 0.0,
                y=state.velocity_y or 0.0,
                z=0.0,
            )
            item.heading = float(state.heading_rad or 0.0)
            item.source = "camera_lidar_fused"
            item.confidence = {
                "MEASURED": 1.0,
                "INITIALIZING": 0.6,
                "PREDICTED": 0.4,
                "LOST": 0.0,
            }.get(state.tracking_status, 0.0)
            item.size = Vector3(x=0.0, y=0.0, z=0.0)
            item.measurement_stamp = _time_message(state.source_timestamp_ns)
            item.position_valid = state.position_valid
            item.velocity_valid = state.velocity_valid
            item.heading_valid = state.heading_valid
            item.measurement_accepted = state.measurement_accepted
            item.tracking_status = state.tracking_status
            item.measurement_age_ms = float(state.measurement_age_ms)
            item.position_uncertainty_valid = state.position_std_m is not None
            item.position_std_m = float(state.position_std_m or 0.0)
            item.speed_uncertainty_valid = state.speed_std_mps is not None
            item.speed_std_mps = float(state.speed_std_mps or 0.0)
            item.quality_reason = state.filter_reason or ""
            message.objects.append(item)
        self.publisher.publish(message)
        cameras = self.camera_results.snapshot()
        if cameras and time.perf_counter_ns() - cameras[-1].received_at_ns < 1_000_000_000:
            camera_message = camera_targets(cameras[-1].value)
            ids = camera_sensor_ids(states)
            for target in camera_message['targets']:
                target['sensor_track_id'] = ids.get(int(target['track_id'][4:]))
            camera_message['identity_source'] = 'camera_lidar_fusion'
            self.camera_publisher.publish(String(data=json.dumps(camera_message)))
        else:
            self.camera_publisher.publish(String(data='{"targets": [], "identity_source": "camera_lidar_fusion"}'))
        finished = time.perf_counter_ns()
        self.metrics.record_stage("publish", (finished - publish_started) / 1_000_000)
        self.metrics.record_publish(
            finished,
            {
                "camera": message.camera_age_ms,
                "lidar": message.lidar_age_ms,
                "pose": message.pose_age_ms,
                "processing": message.processing_latency_ms,
                "end_to_end": message.end_to_end_latency_ms,
            },
            track_count=len(message.objects),
            latency_clock_valid=message.latency_clock_valid,
        )

    def _metrics_document(self) -> dict[str, object]:
        return {
            "story": "S15P21A205-216",
            "output_topic": self.output_topic,
            "configuration": self.runtime_metadata,
            "runtime": self.metrics.snapshot(
                dropped={
                    "camera_queue": self.image_slot.dropped_count,
                    "lidar_processing": self._dropped_lidar_frames,
                    "camera_out_of_order": self.camera_results.rejected_count,
                    "lidar_out_of_order": self.lidar_frames.rejected_count,
                    "pose_out_of_order": self.pose_history.rejected_count,
                },
                evicted={
                    "camera_history": self.camera_results.evicted_count,
                    "lidar_history": self.lidar_frames.evicted_count,
                    "pose_history": self.pose_history.evicted_count,
                }
            ),
        }

    def _write_metrics(self) -> None:
        self.metrics_path.parent.mkdir(parents=True, exist_ok=True)
        self.metrics_path.write_text(
            json.dumps(self._metrics_document(), ensure_ascii=False, indent=2),
            encoding="utf-8",
        )

    def on_report_tick(self) -> None:
        self._write_metrics()
        snapshot = self._metrics_document()["runtime"]
        interval = snapshot["publish_interval_ms"]
        yolo = snapshot["stage_latency_ms"].get("yolo_tracking")
        parts = ["5Hz 융합", f"publish={snapshot['publish_count']}"]
        parts.append(
            f"interval_p95={interval['p95']:.1f}ms" if interval else "interval=대기"
        )
        parts.append(f"yolo_p95={yolo['p95']:.1f}ms" if yolo else "yolo=대기")
        parts.append(
            f"tracks_max={snapshot['maximum_simultaneous_tracks']} "
            f"drop(camera={self.image_slot.dropped_count}, lidar={self._dropped_lidar_frames})"
        )
        self.get_logger().info(" ".join(parts))

    def close(self) -> None:
        self._worker_stop.set()
        self._image_ready.set()
        self._worker.join(timeout=2.0)
        self._write_metrics()


def main(args=None) -> None:
    dds_env.claim_participant_index(dds_env.INDEX_CAMERA_FUSION)
    rclpy.init(args=args)
    executor = MultiThreadedExecutor(num_threads=4)
    node = CameraLidarFusionNode()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
