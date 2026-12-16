"""ROS 2 CompressedImage를 MediaMTX WHIP endpoint로 송출한다."""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

from eagleeye_common import dds_env

from .camera_stats import CameraStats
from .whip_publisher import GStreamerConfig, GStreamerWhipPublisher


class CameraWhipNode(Node):

    def __init__(self) -> None:
        super().__init__('camera_whip')
        self.declare_parameter('topic', '/eagleeye/image')
        self.declare_parameter(
            'whip_url', 'http://127.0.0.1:8889/pv_001/whip')
        self.declare_parameter('python_binary', '/usr/bin/python3')
        self.declare_parameter('fps', 10)
        self.declare_parameter('video_bitrate_kbps', 1000)
        self.declare_parameter('gop_size', 10)
        self.declare_parameter('connect_timeout_sec', 15)
        self.declare_parameter('stale_after_sec', 2.0)
        self.declare_parameter('report_period_sec', 5.0)

        self.topic = str(self.get_parameter('topic').value)
        config = GStreamerConfig(
            whip_url=str(self.get_parameter('whip_url').value),
            python_binary=str(self.get_parameter('python_binary').value),
            fps=int(self.get_parameter('fps').value),
            video_bitrate_kbps=int(
                self.get_parameter('video_bitrate_kbps').value),
            gop_size=int(self.get_parameter('gop_size').value),
            connect_timeout_sec=int(
                self.get_parameter('connect_timeout_sec').value),
        )
        self.stats = CameraStats()
        self.publisher = GStreamerWhipPublisher(
            config,
            stale_after_sec=float(self.get_parameter('stale_after_sec').value),
            on_info=self.get_logger().info,
            on_warning=self.get_logger().warning,
        )
        self.publisher.start()

        self.create_subscription(
            CompressedImage,
            self.topic,
            self.on_image,
            qos_profile_sensor_data,
        )
        self.create_timer(
            float(self.get_parameter('report_period_sec').value), self.report)
        self.get_logger().info(
            f'{self.topic} → {config.whip_url} 대기 중 '
            '(SensorData QoS, H.264 Baseline)')

    def on_image(self, message: CompressedImage) -> None:
        frame = bytes(message.data)
        received_at = self.get_clock().now().nanoseconds / 1e9
        if not self.stats.observe(frame, message.format, received_at):
            self.get_logger().warning(
                f'유효하지 않은 JPEG 생략: {self.stats.last_error}',
                throttle_duration_sec=5.0)
            return
        self.publisher.submit(frame)

    def report(self) -> None:
        snap = self.stats.snapshot(self.get_clock().now().nanoseconds / 1e9)
        self.get_logger().info(
            f'WHIP streaming={self.publisher.streaming} '
            f'수신={snap.valid_frames} 송출={self.publisher.published_frames} '
            f'드롭={self.publisher.dropped_frames} '
            f'재시작={self.publisher.restart_count}')

    def destroy_node(self) -> bool:
        self.publisher.close()
        return super().destroy_node()


def main(args=None) -> None:
    dds_env.claim_participant_index(dds_env.INDEX_VIDEO)
    rclpy.init(args=args)
    node = CameraWhipNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
