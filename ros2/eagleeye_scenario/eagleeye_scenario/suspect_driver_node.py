# -*- coding: utf-8 -*-
"""suspect_driver — SUSPECT(둘째 Ego)를 참값으로 모는 ROS 2 노드.

    시나리오 노드 ──/suspect/global_path──▶ 여기 ──/ego_2/dafault_topic──▶ MORAI
                  ──/suspect/enable─────▶

**이 파일이 이 패키지에서 유일하게 `morai_ros2_msgs` 를 import 한다.** 주행 로직
(`ad/`)은 SI 단위만 다루고, MORAI 규약(-1~1 정규화·부호·`longl_cmd_type`)은
여기서만 붙는다. 관리 페이지 쪽은 gRPC 만 쓴다.

두 모드 모두 SUSPECT 는 이 노드가 몬다. 갈리는 것은 PATROL 쪽이다
(`runtime/config.py` 의 MODES 참고).

## 토픽 이름은 **둘째 Ego 를 어떻게 만들었는지에 따라 다르다**

2026-09-14 실측 — 같은 "둘째 Ego" 인데 만든 방법에 따라 네임스페이스도 제어 토픽
이름도 다르다. 하나로 박아 두면 다른 쪽에서 조용히 아무 데도 안 닿는다.

| 만든 방법 | 상태 토픽 | 제어 토픽 |
|---|---|---|
| gRPC `SpawnVehicle(multi_ego)` id=1 | `/ego_1/ego_vehicle_status` | `/ego_1/ctrl_cmd` |
| SIM UI 의 multi-ego | `/ego_2/ego_vehicle_status` | `/ego_2/dafault_topic` |

기본값은 **gRPC 스폰 쪽**이다. 시나리오 노드가 그 방법으로 SUSPECT 를 만들기
때문이다. UI 로 띄운 차량을 몰려면 파라미터로 바꾼다.

`dafault` 는 MORAI 쪽 오타다 (ros2/TROUBLESHOOTING.md §1-4, 2026-09-10 실측).

## 종료할 때 반드시 정지 명령을 보낸다

MORAI 는 마지막으로 받은 제어 명령을 계속 유지한다. 노드만 죽으면 차가 마지막
스로틀 그대로 굴러간다. rclpy 기본 시그널 핸들러는 SIGINT 를 받으면 spin 을
깨우기 전에 컨텍스트부터 내려서, 그때 보내는 정지 명령이
`publisher's context is invalid` 로 실패한다 — 실측으로 Ctrl+C 뒤에도 차가
59 km/h 로 계속 달렸다. 그래서 rclpy 핸들러를 끄고 직접 받는다.
"""
from __future__ import annotations

import math
import signal

import rclpy
from geometry_msgs.msg import Point as RosPoint
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import PoseStamped, Quaternion
from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus, GetTrafficLightStatus, ObjectStatusList
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import SetBool

from .ad import ObjectInfo, VehicleState, stoplines
from .ad.driver import DEFAULTS, SuspectDriver
from .mgeo.graph import map_dir

# ROS 파라미터 이름 -> 참값 AD 손잡이 이름과 형변환 (`ad/driver.py:PARAM_PATH`).
#   시나리오 노드가 제원·최고속도·회피 시작 거리를 이 파라미터로 보내 준다.
DRIVE_PARAMS = {
    'max_velocity_kmh': ('max_velocity', float),
    'local_path_size': ('local_path_size', int),
    'is_closed_path': ('is_closed_path', bool),
    'wheelbase': ('wheelbase', float),
    'vehicle_length': ('vehicle_length', float),
    'max_steering_deg': ('max_steering', float),
}

# 경로는 한 번 발행하고 계속 유효해야 한다. 늦게 뜬 이 노드도 마지막 경로를 받도록
# TRANSIENT_LOCAL 로 받는다. 시나리오 노드도 같은 프로파일로 발행한다.
PATH_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
)
# SIM 은 RELIABLE 로 구독한다. BEST_EFFORT 로 발행하면 매칭이 안 돼 명령이 조용히 사라진다.
SIM_QOS = 10


class SuspectDriverNode(Node):

    def __init__(self):
        super().__init__('suspect_driver')

        # ── 전송 ──
        self.declare_parameter('ctrl_topic', '/ego_1/ctrl_cmd')
        self.declare_parameter('status_topic', '/ego_1/ego_vehicle_status')
        self.declare_parameter('object_topic', '/ego_1/object_status')
        self.declare_parameter('traffic_light_topic', '/ego_1/traffic_light_status')
        self.declare_parameter('path_topic', '/suspect/global_path')
        self.declare_parameter('enable_service', '/suspect/enable')
        self.declare_parameter('publish_odom', True)

        # ── 주행 ──
        self.declare_parameter('control.rate_hz', DEFAULTS['sampling_rate'])
        self.declare_parameter('max_velocity_kmh', DEFAULTS['max_velocity'])
        self.declare_parameter('is_closed_path', DEFAULTS['is_closed_path'])
        self.declare_parameter('local_path_size', DEFAULTS['local_path_size'])
        # 차량 제원. 시나리오 노드가 GetVehicleSpec 으로 읽어 넣어 주는 것이 원칙이고,
        # 아래는 닿지 못했을 때 쓰는 예비값이다. max_steering 을 베껴 적었다가
        # 36.25(실제 30.985)로 굳어 요구 조향의 85.5% 만 나간 적이 있다.
        self.declare_parameter('wheelbase', DEFAULTS['wheelbase'])
        self.declare_parameter('max_steering_deg', DEFAULTS['max_steering'])
        self.declare_parameter('vehicle_length', DEFAULTS['vehicle_length'])
        # 기동 직후 자동으로 달릴지. 기본은 false — 시나리오 노드가 켠다.
        self.declare_parameter('start_enabled', False)

        # ── 신호 정지 (S15P21A205-232) ──
        #   정지선 지도를 만드는 재료다. 둘 다 있어야 신호를 지킨다. 비어 있으면
        #   예전처럼 적색을 그냥 지나간다 (`ad/stoplines.py` 머리말).
        #   경로(`nav_msgs/Path`)에는 링크 id 를 실을 자리가 없어 시나리오 노드가
        #   파라미터로 보낸다. **경로보다 먼저 올 수도, 나중에 올 수도 있다.**
        self.declare_parameter('map', '')
        self.declare_parameter('route_links', [''])

        p = self.get_parameter
        self.rate_hz = float(p('control.rate_hz').value)
        self.max_steering_rad = math.radians(float(p('max_steering_deg').value))
        self.enabled = bool(p('start_enabled').value)

        self.driver = SuspectDriver(params={
            'sampling_rate': self.rate_hz,
            'max_velocity': float(p('max_velocity_kmh').value),
            'is_closed_path': bool(p('is_closed_path').value),
            'local_path_size': int(p('local_path_size').value),
            'wheelbase': float(p('wheelbase').value),
            'max_steering': float(p('max_steering_deg').value),
            'vehicle_length': float(p('vehicle_length').value),
        })

        self.vehicle_state = VehicleState()
        self.objects = []
        self.traffic_light = []
        self.has_status = False
        self.has_objects = False
        self._warned_no_path = False
        self._last_report = ''
        self.map_name = str(p('map').value or '')
        self.route_links = [v for v in (p('route_links').value or ()) if v]
        self.stop_lines = None         # StopLineMap. 없으면 신호 정지가 꺼진다

        # ── 배선 ──
        self.ctrl_pub = self.create_publisher(CtrlCmd, p('ctrl_topic').value, SIM_QOS)
        self.odom_pub = (self.create_publisher(Odometry, '/suspect/odom', SIM_QOS)
                         if p('publish_odom').value else None)
        self.local_path_pub = self.create_publisher(Path, '/suspect/local_path', SIM_QOS)

        self.create_subscription(
            EgoVehicleStatus, p('status_topic').value, self._on_status, SIM_QOS)
        self.create_subscription(
            ObjectStatusList, p('object_topic').value, self._on_objects, SIM_QOS)
        self.create_subscription(
            GetTrafficLightStatus, p('traffic_light_topic').value,
            self._on_traffic_light, SIM_QOS)
        self.create_subscription(
            Path, p('path_topic').value, self._on_path, PATH_QOS)

        self.create_service(SetBool, p('enable_service').value, self._on_enable)
        # **파라미터를 받는 즉시 반영한다.** 예전에는 기동할 때 한 번만 읽어서,
        # 시나리오 노드가 보내 주는 제원·최고속도·회피 시작 거리가 전부 조용히
        # 버려졌다. 노드가 먼저 떠 있으면 늘 기본값으로 달렸다는 뜻이다.
        self.add_on_set_parameters_callback(self._on_params)

        self.create_timer(1.0 / self.rate_hz, self._tick)
        self.create_timer(1.0, self._report)

        self.get_logger().info(
            '기동 — 제어 %s · 상태 %s · 경로 %s'
            % (p('ctrl_topic').value, p('status_topic').value, p('path_topic').value))

    # ── 수신 ────────────────────────────────────────────────
    def _on_status(self, msg):
        self.vehicle_state = VehicleState(
            msg.position.x, msg.position.y,
            math.radians(msg.heading),      # MORAI 는 도, 주행 로직은 라디안
            msg.velocity.x)                 # m/s. 변환 불필요
        self.has_status = True

    def _on_objects(self, msg):
        self.objects = [
            ObjectInfo(o.position.x, o.position.y, o.velocity.x, o.type)
            for o in (msg.npc_list + msg.obstacle_list + msg.pedestrian_list)
        ]
        self.has_objects = True

    def _on_traffic_light(self, msg):
        self.traffic_light = [msg.traffic_light_index, msg.traffic_light_status]

    def _on_path(self, msg):
        """새 경로를 받는다. 주행 중에 갈아 끼워도 된다."""
        points = [[ps.pose.position.x, ps.pose.position.y] for ps in msg.poses]
        stop_lines = self._build_stop_lines(points)
        try:
            self.driver.set_path(points, stop_line_map=stop_lines)
        except ValueError as exc:
            # 들고 있던 정지선 지도는 그대로 둔다. 경로가 바뀌지 않았으므로
            # 지금 것이 여전히 맞다.
            self.get_logger().error('경로를 받지 못했다: %s' % exc)
            return
        self.stop_lines = stop_lines
        self._warned_no_path = False
        self.get_logger().info('경로 수신 — 점 %d개' % len(points))

    def _build_stop_lines(self, points):
        """경로 위 정지선 지도. 재료가 없거나 어긋나면 None.

        **주행을 막지 않는다.** 만들지 못하면 예전처럼 신호를 무시하고 달릴 뿐이고,
        그 사실이 로그와 상태 줄에 남는다.
        """
        if not self.map_name or not self.route_links:
            self.get_logger().warn(
                '링크 정보가 없어 신호를 지키지 않는다 — 시나리오 노드가 map · '
                'route_links 파라미터를 보내면 경로를 다시 깔며 켠다')
            return None
        folder = map_dir(self.map_name)
        if folder is None:
            self.get_logger().warn('맵 폴더를 찾지 못했다 (%s). 신호를 지키지 않는다'
                                   % self.map_name)
            return None
        try:
            smap = stoplines.build(folder, points, stoplines.unpack(self.route_links))
        except ValueError as exc:
            self.get_logger().warn('정지선을 만들지 못했다 (%s). 신호를 지키지 않는다'
                                   % exc)
            return None
        self.get_logger().info('경로 위 정지선 %d 곳' % len(smap.stop_lines))
        return smap

    def _on_params(self, params):
        """바뀐 파라미터를 주행 로직에 넣는다. 실패해도 노드를 죽이지 않는다.

        경로 길이·속도 프로파일에 영향을 주는 값(`max_velocity_kmh` ·
        `local_path_size`)은 경로를 다시 깔아야 반영되므로, 들고 있는 경로로
        `set_path` 를 한 번 더 부른다.
        """
        try:
            values = {}
            relay = False
            for param in params:
                # 정지선 지도의 재료. 경로보다 늦게 와도 되게 여기서 다시 깐다
                # (`RosBridge.set_path` — 파라미터와 경로의 순서는 보장되지 않는다).
                if param.name == 'map':
                    self.map_name = str(param.value or '')
                    relay = True
                    continue
                if param.name == 'route_links':
                    self.route_links = [v for v in (param.value or ()) if v]
                    relay = True
                    continue
                if param.name not in DRIVE_PARAMS:
                    continue
                key, cast = DRIVE_PARAMS[param.name]
                values[key] = cast(param.value)
                if param.name == 'max_steering_deg':
                    # 전송 경계의 정규화에도 쓴다. 틀리면 요구 조향의 일부만 나간다.
                    self.max_steering_rad = math.radians(float(param.value))
            # 이미 세워진 제어기에 값을 넣는 것까지 주행 쪽이 맡는다. 무엇이
            # 경로를 다시 깔아야 하는 값인지도 그쪽이 안다.
            replan = self.driver.update_params(values)
            if (replan or relay) and self.driver.ready:
                points = [[pt.x, pt.y] for pt in self.driver.path]
                if relay:
                    self.stop_lines = self._build_stop_lines(points)
                # **정지선 지도를 같이 넘긴다.** 빼면 파라미터 하나 바뀔 때마다
                # 신호 정지가 조용히 꺼진다 (`set_path` 가 매번 다시 세운다).
                self.driver.set_path(points, lane_map=self.driver.lane_map,
                                     stop_line_map=self.stop_lines)
        except Exception as exc:              # noqa: BLE001 — 파라미터 하나로 노드가 죽으면 안 된다
            self.get_logger().error('파라미터를 반영하지 못했다: %s' % exc)
            return SetParametersResult(successful=False, reason=str(exc))
        return SetParametersResult(successful=True)

    def _on_enable(self, request, response):
        self.enabled = bool(request.data)
        if not self.enabled:
            self._send_stop_once()
        response.success = True
        response.message = '주행 시작' if self.enabled else '정지'
        self.get_logger().info(response.message)
        return response

    # ── 제어 ────────────────────────────────────────────────
    def _tick(self):
        if not self.enabled:
            return
        if not self.driver.ready:
            if not self._warned_no_path:
                self.get_logger().warn('경로가 없어 대기한다')
                self._warned_no_path = True
            return
        # 원본과 같은 게이트다. Object Info 채널이 없으면 제어가 시작되지 않는다.
        if not (self.has_status and self.has_objects):
            return

        control, local_path = self.driver.execute(
            self.vehicle_state, self.objects, self.traffic_light)
        self._publish(control, local_path)

    def _publish(self, control, local_path):
        # longl_cmd_type 을 안 넣으면 0 으로 나가는데 유효값은 1/2/3 이라
        # SIM 이 명령을 통째로 무시한다.
        self.ctrl_pub.publish(CtrlCmd(
            longl_cmd_type=1,
            accel=float(control.accel),
            brake=float(control.brake),
            front_steer=self._to_front_steer(control.steering_angle),
        ))
        self.local_path_pub.publish(self._to_ros_path(local_path))
        if self.odom_pub is not None:
            self.odom_pub.publish(self._to_odometry())

    def _to_front_steer(self, steering_angle):
        """조향각(rad) -> MORAI front_steer.

        MORAI 는 -1~1 정규화 값으로 받는다 (`.msg` 주석의 [rad] 는 틀렸다).
        실제 조향각 = 보낸값 x max_steering. 부호도 반대라 뒤집는다.
        pure pursuit 는 저속에서 lfd 가 min_lfd 에 걸려 1 을 넘는 값을 요구하므로 자른다.
        """
        value = -float(steering_angle) / self.max_steering_rad
        return float(max(-1.0, min(1.0, value)))

    def _to_ros_path(self, points):
        path = Path()
        path.header.frame_id = 'map'        # 앞에 슬래시를 붙이면 tf2 가 거부한다
        path.header.stamp = self.get_clock().now().to_msg()
        for point in points:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position = RosPoint(x=float(point.x), y=float(point.y), z=0.0)
            pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
            path.poses.append(pose)
        return path

    def _to_odometry(self):
        odom = Odometry()
        odom.header.frame_id = 'map'
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.child_frame_id = 'suspect'
        odom.pose.pose.position = RosPoint(
            x=float(self.vehicle_state.position.x),
            y=float(self.vehicle_state.position.y), z=0.0)
        half = self.vehicle_state.yaw / 2.0
        odom.pose.pose.orientation = Quaternion(
            x=0.0, y=0.0, z=math.sin(half), w=math.cos(half))
        odom.twist.twist.linear.x = float(self.vehicle_state.velocity)
        return odom

    # ── 정지 ────────────────────────────────────────────────
    def _send_stop_once(self):
        self.ctrl_pub.publish(CtrlCmd(
            longl_cmd_type=1, accel=0.0, brake=1.0,
            front_steer=0.0, rear_steer=0.0))

    def send_stop(self):
        """종료 시 정지. 유실에 대비해 여러 번 보낸다.

        실패하면 차가 계속 굴러가는 상황이므로 조용히 넘기지 않고 크게 알린다.
        """
        import time
        stop = CtrlCmd(longl_cmd_type=1, accel=0.0, brake=1.0,
                       front_steer=0.0, rear_steer=0.0)
        for _ in range(10):
            try:
                self.ctrl_pub.publish(stop)
            except Exception as exc:            # noqa: BLE001
                print('[경고] 정지 명령 발행 실패 — 차량이 계속 주행합니다: %s' % exc)
                return False
            time.sleep(0.02)
        return True

    # ── 상태 한 줄 ──────────────────────────────────────────
    def _report(self):
        if not self.enabled:
            line = '대기 (enable 대기 중)'
        elif not self.driver.ready:
            line = '대기 (경로 없음)'
        elif not self.has_status:
            line = '대기 (차량 상태 없음 — SIM Network Settings 확인)'
        elif not self.has_objects:
            line = '대기 (Object Info 없음 — 채널이 없으면 제어가 시작되지 않는다)'
        else:
            snap = self.driver.snapshot()
            line = ('주행 %5.1f km/h · 목표 %5.1f · 경로점 %d/%d%s'
                    % (self.vehicle_state.velocity * 3.6,
                       (snap['target_velocity'] or 0.0) * 3.6,
                       snap['waypoint'] or 0, snap['path_points'],
                       self._signal_report()))
        if line != self._last_report:
            self.get_logger().info(line)
            self._last_report = line

    def _signal_report(self):
        """상태 줄 끝에 붙일 신호 정지 상황. 꺼져 있으면 그렇다고 적는다.

        **꺼진 것이 조용하면 안 된다.** 이 기능이 빠져 있던 것도 아무 데도 티가
        나지 않았기 때문이다 (`ad/stoplines.py` 머리말).
        """
        if self.stop_lines is None:
            return ' · 신호 무시'
        planner = self.driver.stop_line_planner
        if planner is None or not planner.state:
            return ''
        if planner.distance is None:
            return ' · 신호 %s' % planner.state
        return ' · 신호 %s (정지선 %.1f m)' % (planner.state, planner.distance)


def main(args=None):
    # rclpy 기본 시그널 핸들러를 끄고 직접 받는다. 그래야 아래 finally 의
    # send_stop() 이 살아 있는 컨텍스트에서 나간다.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = SuspectDriverNode()

    def raise_interrupt(signum, frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGINT, raise_interrupt)
    signal.signal(signal.SIGTERM, raise_interrupt)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.send_stop():
            print('정지 명령을 보내고 종료합니다.')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
