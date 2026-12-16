"""`/eagleeye/image` CompressedImage의 형식·크기·주기를 실측한다."""

from __future__ import annotations

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

from eagleeye_common import dds_env

from .camera_stats import CameraStats


class CameraProbeNode(Node):

    def __init__(self) -> None:
        super().__init__('camera_probe')
        self.declare_parameter('topic', '/eagleeye/image')
        self.declare_parameter('report_period_sec', 5.0)
        self.declare_parameter('stale_after_sec', 2.0)

        self.topic = str(self.get_parameter('topic').value)
        self.stale_after_sec = float(
            self.get_parameter('stale_after_sec').value)
        report_period_sec = float(
            self.get_parameter('report_period_sec').value)
        self.stats = CameraStats()
        self.first_valid_logged = False

        self.create_subscription(
            CompressedImage,
            self.topic,
            self.on_image,
            qos_profile_sensor_data,
        )
        self.create_timer(report_period_sec, self.report)
        self.get_logger().info(
            f'{self.topic} 대기 중 — SensorData QoS(BEST_EFFORT), '
            'MORAI 센서를 Disconnect → Connect 할 것')

    def on_image(self, message: CompressedImage) -> None:
        valid = self.stats.observe(
            bytes(message.data), message.format, time.monotonic())
        if valid and not self.first_valid_logged:
            snap = self.stats.snapshot(time.monotonic())
            self.get_logger().info(
                f'첫 유효 프레임 {snap.width}x{snap.height} '
                f'format={snap.last_format} bytes={snap.total_bytes}')
            self.first_valid_logged = True
        elif not valid:
            self.get_logger().warn(
                f'잘못된 카메라 프레임: {self.stats.last_error}',
                throttle_duration_sec=5.0)

    def report(self) -> None:
        snap = self.stats.snapshot(time.monotonic())
        if snap.total_frames == 0:
            self.get_logger().warn(
                f'{self.topic} 프레임 0건 — publisher/QoS와 MORAI 센서 연결 확인',
                throttle_duration_sec=10.0)
            return
        if (snap.seconds_since_last_frame is not None
                and snap.seconds_since_last_frame > self.stale_after_sec):
            self.get_logger().warn(
                f'카메라 입력 중단 {snap.seconds_since_last_frame:.1f}s — '
                f'마지막 누계 {snap.total_frames}건',
                throttle_duration_sec=5.0)
            return

        average_kib = (snap.total_bytes / max(1, snap.total_frames)) / 1024
        self.get_logger().info(
            f'카메라 {snap.width}x{snap.height} {snap.average_fps:.2f}fps '
            f'평균 {average_kib:.1f}KiB 유효 {snap.valid_frames}/'
            f'{snap.total_frames} 오류 {snap.invalid_frames}')


def main(args=None) -> None:
    dds_env.claim_participant_index(dds_env.INDEX_VIDEO)
    rclpy.init(args=args)
    node = CameraProbeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
