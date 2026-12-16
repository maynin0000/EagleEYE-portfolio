"""Publish camera-local vehicle IDs for the monitoring page.

This node reads the same compressed image as camera_whip. It does not change
the LiDAR/radar tracks used by driving and decision nodes.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import sys
import threading

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from eagleeye_common import dds_env

from .morai_topics import BRIDGE_TOPICS


TOPIC_CAMERA_TARGETS = '/perception/camera_targets'


def _ai_root() -> Path:
    configured = os.environ.get('EAGLEEYE_AI_ROOT')
    candidates = [Path(configured).expanduser()] if configured else [
        Path.cwd() / 'ai',
        Path.cwd().parent / 'ai',
        *(parent / 'ai' for parent in Path(__file__).resolve().parents),
    ]
    for candidate in candidates:
        if (candidate / 'src' / 'eagleeye_ai').is_dir():
            return candidate.resolve()
    raise RuntimeError('AI 폴더를 찾지 못했습니다. EAGLEEYE_AI_ROOT를 지정하세요.')


def camera_targets(frame) -> dict:
    """A camera ID is local to this tracker process, never a MORAI actor ID."""
    return {
        'image_width': frame.image_width,
        'image_height': frame.image_height,
        'targets': [
            {
                'track_id': f'CAM-{item.track_id}',
                'bbox': [item.bbox.x1, item.bbox.y1, item.bbox.x2, item.bbox.y2],
            }
            for item in frame.detections
            if item.class_id == 2
        ],
    }


class CameraTracksNode(Node):
    def __init__(self) -> None:
        super().__init__('camera_tracks')
        ai_root = _ai_root()
        ai_source = str(ai_root / 'src')
        if ai_source not in sys.path:
            sys.path.insert(0, ai_source)
        self.declare_parameter('model', str(ai_root.parent / 'yolo11n.pt'))
        self.declare_parameter('device', 'cpu')
        self.declare_parameter('confidence', 0.15)
        self.declare_parameter('tracker', 'bytetrack.yaml')
        cv2.setNumThreads(2)

        # Load after ROS parameters exist. This node is deliberately independent
        # of camera_lidar_fusion, which may be disabled during a patrol.
        from eagleeye_ai.detection import TrackerConfig, UltralyticsVehicleTracker

        config = TrackerConfig(
            model=str(self.get_parameter('model').value),
            tracker=str(self.get_parameter('tracker').value),
            confidence=float(self.get_parameter('confidence').value),
            device=str(self.get_parameter('device').value) or None,
        )
        self.tracker = UltralyticsVehicleTracker.load(config)
        self.publisher = self.create_publisher(String, TOPIC_CAMERA_TARGETS, qos_profile_sensor_data)
        self.create_subscription(CompressedImage, BRIDGE_TOPICS['image'],
                                 self.on_image, qos_profile_sensor_data)
        self._lock = threading.Lock()
        self._ready = threading.Event()
        self._stop = threading.Event()
        self._latest: tuple[int, bytes] | None = None
        self._sequence = 0
        self._received = 0
        self._last_ids: list[str] = []
        self._worker = threading.Thread(target=self._run_tracker, daemon=True)
        self._worker.start()
        self.create_timer(5.0, self._report)
        self.get_logger().info(f'카메라 차량 ID: {BRIDGE_TOPICS["image"]} → '
                               f'{TOPIC_CAMERA_TARGETS} · {config.model} · {config.device}')

    def on_image(self, message: CompressedImage) -> None:
        stamp = message.header.stamp
        timestamp_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)
        with self._lock:
            self._latest = (timestamp_ns, bytes(message.data))
            self._received += 1
        self._ready.set()

    def _run_tracker(self) -> None:
        while not self._stop.is_set():
            self._ready.wait(0.2)
            self._ready.clear()
            with self._lock:
                sample, self._latest = self._latest, None
            if sample is None:
                continue
            timestamp_ns, compressed = sample
            image = cv2.imdecode(np.frombuffer(compressed, dtype=np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                continue
            try:
                tracked = self.tracker.track(
                    image, acquired_at_ns=timestamp_ns, frame_sequence=self._sequence
                )
                self._sequence += 1
                message = String()
                result = camera_targets(tracked.frame)
                self._last_ids = [item['track_id'] for item in result['targets']]
                message.data = json.dumps(result)
                self.publisher.publish(message)
            except Exception as error:  # noqa: BLE001 - keep tracking after a bad frame
                self.get_logger().error(f'카메라 추적 실패: {error}')

    def _report(self) -> None:
        self.get_logger().info(
            f'카메라 수신={self._received} 추적 프레임={self._sequence} '
            f'차량 ID={",".join(self._last_ids) or "없음"}'
        )

    def destroy_node(self) -> None:
        self._stop.set()
        self._ready.set()
        self._worker.join(timeout=2)
        super().destroy_node()


def main(args=None) -> None:
    dds_env.claim_participant_index(dds_env.INDEX_CAMERA_TRACKS)
    rclpy.init(args=args)
    node = CameraTracksNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
