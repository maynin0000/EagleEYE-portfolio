"""센서 브리지 — MORAI rosbridge 를 받아 ROS 2 토픽으로 재발행한다.

제어 노드와 분리한 이유는 하나다. **MORAI 의 센서 브리지는 끊기면 스스로
재접속하지 않는다.** 브리지가 제어 노드 안에 있으면 노드를 재시작할 때마다
사람이 MORAI 에서 Disconnect → Connect 를 다섯 번 눌러야 한다. 개발 중에
노드를 수십 번 돌리는 걸 생각하면 성립하지 않는다.

    MORAI ──rosbridge:9090──▶ [이 노드] ──ROS 2──▶ control_node
    (Connect 는 여기 띄울 때 한 번)         (마음대로 재시작)

전송 경계가 별도 프로세스로 떨어지므로 명세 §2.2.1 의 "전송 차이를 한 곳에
격리한다"에도 부합한다. 나중에 MORAI 가 ROS 2 로 센서를 제대로 발행하면
이 노드만 빼고 토픽 이름을 바꾸면 된다.

    ros2 run eagleeye_perception sensor_bridge
"""

import threading
import time

import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, Quaternion, Vector3
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Imu, PointCloud2, PointField
from std_msgs.msg import Header

from eagleeye_common import dds_env

from . import sensor_json
from .morai_sensors import GPSMessage, RadarDetection, RadarDetections
from .morai_topics import BRIDGE_TOPICS, MORAI_TOPICS, OUT_PREFIX
from .rosbridge_server import RosbridgeServer

SRC_GPS = MORAI_TOPICS['gps'][0]
SRC_IMU = MORAI_TOPICS['imu'][0]
SRC_LIDAR = MORAI_TOPICS['lidar'][0]
SRC_RADAR = MORAI_TOPICS['radar'][0]
SRC_IMAGE = MORAI_TOPICS['image'][0]


def _header(msg, clock):
    h = Header()
    sec, nsec = sensor_json.stamp_parts(msg)
    if sec or nsec:
        h.stamp = Time(sec=sec, nanosec=nsec)
    else:
        h.stamp = clock.now().to_msg()
    h.frame_id = sensor_json.frame_id(msg)
    return h


def _vec3(d):
    d = d or {}
    return Vector3(x=float(d.get('x', 0.0)),
                   y=float(d.get('y', 0.0)),
                   z=float(d.get('z', 0.0)))


class SensorBridgeNode(Node):

    def __init__(self):
        super().__init__('sensor_bridge')

        self.declare_parameter('rosbridge.port', 9090)
        self.declare_parameter('topic.gps', SRC_GPS)
        self.declare_parameter('topic.imu', SRC_IMU)
        self.declare_parameter('topic.lidar', SRC_LIDAR)
        self.declare_parameter('topic.radar', SRC_RADAR)
        self.declare_parameter('topic.image', SRC_IMAGE)

        q = qos_profile_sensor_data
        self.pub_gps = self.create_publisher(GPSMessage, BRIDGE_TOPICS['gps'], q)
        self.pub_imu = self.create_publisher(Imu, BRIDGE_TOPICS['imu'], q)
        self.pub_lidar = self.create_publisher(PointCloud2, BRIDGE_TOPICS['lidar'], q)
        self.pub_radar = self.create_publisher(RadarDetections, BRIDGE_TOPICS['radar'], q)
        self.pub_image = self.create_publisher(CompressedImage, BRIDGE_TOPICS['image'], q)

        self.counts = {}
        # 토픽별 콜백 처리 시간 [누적 ms, 최대 ms, 건수]. report 가 5 초마다 찍고 비운다.
        # 콜백은 MORAI 연결마다 다른 스레드에서 불리므로 잠금을 둔다.
        self.cost = {}
        self._cost_lock = threading.Lock()

        port = self.get_parameter('rosbridge.port').value
        self.bridge = RosbridgeServer(port=port, logger=self.get_logger())
        for topic, msg_type, cb in (
            (self.get_parameter('topic.gps').value,
             MORAI_TOPICS['gps'][1], self.on_gps),
            (self.get_parameter('topic.imu').value,
             MORAI_TOPICS['imu'][1], self.on_imu),
            (self.get_parameter('topic.lidar').value,
             MORAI_TOPICS['lidar'][1], self.on_lidar),
            (self.get_parameter('topic.radar').value,
             MORAI_TOPICS['radar'][1], self.on_radar),
            (self.get_parameter('topic.image').value,
             MORAI_TOPICS['image'][1], self.on_image),
        ):
            self.bridge.subscribe(topic, msg_type, cb)
        self.bridge.start()

        self.create_timer(5.0, self.report)
        self.get_logger().info(
            f'센서 브리지 — rosbridge :{port} → ROS 2 {OUT_PREFIX}/*  '
            f'(MORAI 에서 센서 Disconnect → Connect 를 한 번 누를 것)')

    def _tick(self, name, started):
        """발행 한 건을 센다. started 는 콜백 시작 perf_counter — 처리 시간을 모은다."""
        ms = (time.perf_counter() - started) * 1000.0
        with self._cost_lock:
            self.counts[name] = self.counts.get(name, 0) + 1
            c = self.cost.setdefault(name, [0.0, 0.0, 0])
            c[0] += ms
            c[1] = max(c[1], ms)
            c[2] += 1

    # ── 변환 · 재발행 ───────────────────────────────────────
    def on_gps(self, msg):
        started = time.perf_counter()
        m = GPSMessage()
        m.header = _header(msg, self.get_clock())
        # JSON 쪽 필드 이름 함정은 sensor_json 이 흡수한다. 여기서 카멜 이름을
        # 그대로 대입하면 AttributeError 가 나서 GPS 만 한 건도 발행되지 않는다.
        lat, lon, east, north = sensor_json.gps_fields(msg)
        m.latitude = lat
        m.longitude = lon
        m.altitude = float(msg.get('altitude', 0.0) or 0.0)
        m.east_offset = east
        m.north_offset = north
        m.status = int(msg.get('status', 0) or 0)
        self.pub_gps.publish(m)
        self._tick('gps', started)

    def on_imu(self, msg):
        started = time.perf_counter()
        m = Imu()
        m.header = _header(msg, self.get_clock())
        qx, qy, qz, qw = sensor_json.imu_quat(msg)
        m.orientation = Quaternion(x=qx, y=qy, z=qz, w=qw)
        m.angular_velocity = _vec3(msg.get('angular_velocity'))
        m.linear_acceleration = _vec3(msg.get('linear_acceleration'))
        self.pub_imu.publish(m)
        self._tick('imu', started)

    def on_lidar(self, msg):
        started = time.perf_counter()
        m = PointCloud2()
        m.header = _header(msg, self.get_clock())
        m.height = int(msg.get('height', 1) or 1)
        m.width = int(msg.get('width', 0) or 0)
        m.is_bigendian = bool(msg.get('is_bigendian', False))
        m.point_step = int(msg.get('point_step', 0) or 0)
        m.row_step = int(msg.get('row_step', 0) or 0)
        m.is_dense = bool(msg.get('is_dense', True))
        m.fields = [
            PointField(name=str(f.get('name', '')),
                       offset=int(f.get('offset', 0)),
                       datatype=int(f.get('datatype', 7)),
                       count=int(f.get('count', 1)))
            for f in (msg.get('fields') or [])
        ]
        # array.array('B') 로 넣는다 — bytes 면 대입자가 원소마다 검사해 한 장에 103 ms (sensor_json.b64_uint8)
        m.data = sensor_json.b64_uint8(msg.get('data'))
        self.pub_lidar.publish(m)
        self._tick('lidar', started)

    def on_radar(self, msg):
        started = time.perf_counter()
        m = RadarDetections()
        m.header = _header(msg, self.get_clock())
        dets = []
        for d in (msg.get('detections') or []):
            rd = RadarDetection()
            rd.detection_id = int(d.get('detection_id', 0) or 0)
            p = d.get('position') or {}
            rd.position = Point(x=float(p.get('x', 0.0)),
                                y=float(p.get('y', 0.0)),
                                z=float(p.get('z', 0.0)))
            rd.azimuth = float(d.get('azimuth', 0.0))
            rd.rangerate = float(d.get('rangerate', 0.0))
            rd.amplitude = float(d.get('amplitude', 0.0))
            dets.append(rd)
        m.detections = dets
        self.pub_radar.publish(m)
        self._tick('radar', started)

    def on_image(self, msg):
        started = time.perf_counter()
        m = CompressedImage()
        m.header = _header(msg, self.get_clock())
        m.format = str(msg.get('format', 'jpeg'))
        m.data = sensor_json.b64_uint8(msg.get('data'))
        self.pub_image.publish(m)
        self._tick('image', started)

    # ── 상태 ────────────────────────────────────────────────
    def report(self):
        if not self.bridge.connected:
            self.get_logger().warn(
                'rosbridge 미연결 — MORAI 센서의 Disconnect → Connect 를 누를 것',
                throttle_duration_sec=15.0)
            return
        with self._cost_lock:
            got = '  '.join(f'{k} {v}' for k, v in sorted(self.counts.items()))
            # 콜백 처리 시간(평균/최대 ms) — 이 5 초 동안. LiDAR 가 100 ms 에 가까우면 10 Hz 를 못 따라간다.
            cost = ' · '.join(f'{k} {c[0] / c[2]:.1f}/{c[1]:.1f}'
                              for k, c in sorted(self.cost.items()) if c[2])
            self.cost.clear()
        self.get_logger().info(f'수신 {got or "(없음)"}' + (f'  처리 ms {cost}' if cost else ''))

    def shutdown(self):
        self.bridge.stop()


def main(args=None):
    # 계기판·주행과 겹치지 않는 ParticipantIndex. 겹치면 나중에 뜨는 쪽이
    # rmw_create_node 에서 죽는데, 메시지에 포트 충돌이라는 단서가 없다.
    dds_env.claim_participant_index(dds_env.INDEX_BRIDGE)
    rclpy.init(args=args)
    node = SensorBridgeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001
        # Ctrl+C 에서 rclpy 는 컨텍스트부터 내린다. 그 사이 실행기가 대기 집합을 만들거나 타이머가
        # publish 하면 "context is not valid" 로 던진다(2026-09-13 · 09-14 실측). 종료 중이면
        # 삼키고, 아니면 진짜 오류이므로 올린다.
        if rclpy.ok():
            raise
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
