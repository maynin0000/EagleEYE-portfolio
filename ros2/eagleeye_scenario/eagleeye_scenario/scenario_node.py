# -*- coding: utf-8 -*-
"""scenario_node — 관리 페이지 · 시뮬레이터 연동 · 시나리오 오케스트레이션.

    브라우저 ──HTTP 8820──▶ 여기 ──gRPC 7789──▶ MORAI
                             │
                             └──ROS 2──▶ suspect_driver (경로 · 주행 on/off)

**이 노드는 `morai_ros2_msgs` 를 import 하지 않는다.** 시뮬레이터와는 gRPC 로만
말하고, SUSPECT 주행은 `suspect_driver` 에 맡긴다. MORAI 메시지를 아는 곳은
그 노드 하나뿐이다.

ROS 2 링크가 막혀 있으면 `suspect.transport:=grpc` 로 폴백한다. 그러면 이 노드가
같은 참값 AD 를 직접 돌리고 gRPC 로 내보낸다. 주행 로직은 같고 전송만 바뀐다.

**순찰 스택과 주고받는 것** — 판단 노드 쪽이 계약을 쥔다.

    발행  /scenario/patrol_route        String(JSON)  → 판단  관리 패널이 짠 순찰 코스 (eagleeye_decision/panel_route.py)
          /scenario/track_hint          String(JSON)  → 판단  시연 추적 힌트 — 큐 TRACK_SUSPECT (eagleeye_decision/demo_hint.py)
          /scenario/suspect_fix         String(JSON)  → 판단 · 제어  힌트 뒤 SUSPECT 참값 위치 30 Hz (eagleeye_common/suspect_fix.py)
          /scenario/demo_monitor        String(JSON)  → comm  관제 표시 모의 AI 5 Hz — demo_monitor.enabled 일 때만 (runtime/demo_monitor.py)
    구독  /decision/state               PatrolState   ← 판단  추적 카드
          /decision/track_hint_result   String(JSON)  ← 판단  추적 카드 — 힌트를 어떻게 처리했나
          /perception/tracks            TrackedObjectArray ← 인지  추적 카드 — 대상의 자리 · 속도
          /control/cmd                  ControlCmd    ← 제어  추적 카드 — 제어 노드가 살아 있나(도착 시각만)
"""
from __future__ import annotations

import json
import signal
import threading

import rclpy
from geometry_msgs.msg import Point as RosPoint
from geometry_msgs.msg import PoseStamped, Quaternion
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String
from std_srvs.srv import SetBool

try:                                    # 추적 카드만 쓴다 — 없으면 카드가 빈 채로 노드는 뜬다
    from eagleeye_msgs.msg import ControlCmd, PatrolState, TrackedObjectArray
except ImportError:                     # pragma: no cover — eagleeye_msgs 를 빌드하지 않은 PC
    ControlCmd = PatrolState = TrackedObjectArray = None

from .ad import stoplines
from .runtime.app import ScenarioApp
from .runtime.runner import TRANSPORTS, ScenarioRunner
from .sim.client import SimClient, SimError
from .web import server as web

# suspect_driver 와 같은 프로파일이어야 한다. 늦게 뜬 구독자도 마지막 경로를 받는다.
PATH_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
)

# 판단 노드가 관리 패널 경로를 받는 프로파일(eagleeye_decision/panel_route.py 머리말). **TRANSIENT_LOCAL 이어야
# 한다** — 판단은 받은 코스를 메모리에만 올리므로, 판단이 재기동하거나 늦게 뜨면 이 노드가 들고 있던 마지막
# 10건을 다시 받아야 보낸 코스가 살아난다.
PATROL_ROUTE_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
)

# 시연 추적 힌트와 그 결과 — 판단 노드의 /comm/command 와 같은 이벤트 프로파일. **VOLATILE 이어야 한다** — 판단이
# 늦게 떴을 때 지난 힌트가 배달되면 엉뚱한 차를 잡는다(eagleeye_decision/demo_hint.py 머리말).
TRACK_HINT_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
)
# 제어 지령 — 제어 노드의 발행 프로파일(eagleeye_control QOS_CONTROL_CMD)과 같다.
CONTROL_CMD_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    history=HistoryPolicy.KEEP_LAST,
)
# 판단 상태 — 판단의 발행 프로파일(RELIABLE · TRANSIENT_LOCAL)과 맞춘다. 늦게 떠도 마지막 상태를 받는다.
DECISION_STATE_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
)


class RosBridge:
    """`ScenarioRunner` 가 쓰는 ROS 2 쪽 손잡이.

    실행기는 ROS 를 모른다. 경로를 보내고 주행을 켜는 두 가지만 여기로 위임한다.
    """

    def __init__(self, node):
        self.node = node
        self.path_pub = node.create_publisher(
            Path, node.get_parameter('path_topic').value, PATH_QOS)
        self.enable_cli = node.create_client(
            SetBool, node.get_parameter('enable_service').value)

    def set_path(self, points, max_velocity_kmh, spec=None, local_path_size=None,
                 route_links=None, map_name=None):
        """경로를 발행하고, 제원과 속도를 suspect_driver 파라미터로 넣는다.

        제원은 시뮬레이터에서 읽은 값이다. 베껴 적은 기본값보다 이쪽이 옳다.
        `local_path_size` 는 관리 페이지가 정한 회피 시작 거리를 점 개수로 환산한
        값이다 (`runtime/runner.py:_points_for`).

        `route_links` 와 `map_name` 은 받는 쪽이 정지선 지도를 만드는 재료다
        (`ad/stoplines.py`). `nav_msgs/Path` 에 링크 id 를 실을 자리가 없어
        파라미터로 간다. **파라미터와 경로의 도착 순서는 보장되지 않는다** —
        받는 쪽이 어느 쪽이 먼저 와도 되게 되어 있다(`suspect_driver_node`).
        """
        self._set_remote_params(max_velocity_kmh, spec or {}, local_path_size,
                                route_links=route_links, map_name=map_name)
        msg = Path()
        msg.header.frame_id = 'map'            # 앞에 슬래시를 붙이면 tf2 가 거부한다
        msg.header.stamp = self.node.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position = RosPoint(x=float(x), y=float(y), z=0.0)
            pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
            msg.poses.append(pose)
        self.path_pub.publish(msg)

    def _set_remote_params(self, max_velocity_kmh, spec, local_path_size=None,
                           route_links=None, map_name=None):
        """suspect_driver 의 파라미터를 갱신한다. 실패해도 주행은 막지 않는다.

        **받는 쪽이 이 값을 실제로 반영하는지가 중요하다.** 노드는 기동할 때 한 번만
        읽었으므로 여기서 보낸 값이 조용히 버려졌다 — 제원도 최고속도도 그랬다.
        `suspect_driver_node` 에 파라미터 콜백을 달아 즉시 반영하게 고쳤다.
        """
        from rcl_interfaces.srv import SetParameters
        target = self.node.get_parameter('suspect_node').value
        client = self.node.create_client(SetParameters, '%s/set_parameters' % target)
        if not client.wait_for_service(timeout_sec=2.0):
            self.node.get_logger().warn(
                '%s 의 파라미터를 못 바꿨다. 노드 기본값으로 달린다' % target)
            return
        params = [Parameter('max_velocity_kmh', Parameter.Type.DOUBLE,
                            float(max_velocity_kmh))]
        if local_path_size:
            params.append(Parameter('local_path_size', Parameter.Type.INTEGER,
                                    int(local_path_size)))
        for key, name in (('wheelbase', 'wheelbase'),
                          ('max_steering', 'max_steering_deg'),
                          ('vehicle_length', 'vehicle_length')):
            if spec.get(key):
                params.append(Parameter(name, Parameter.Type.DOUBLE, float(spec[key])))
        if map_name:
            params.append(Parameter('map', Parameter.Type.STRING, str(map_name)))
        if route_links:
            # 점마다가 아니라 이어지는 링크를 묶어 보낸다 (`ad/stoplines.pack`).
            params.append(Parameter('route_links', Parameter.Type.STRING_ARRAY,
                                    stoplines.pack(route_links)))
        request = SetParameters.Request()
        request.parameters = [p.to_parameter_msg() for p in params]
        client.call_async(request)

    def enable(self, on):
        if not self.enable_cli.wait_for_service(timeout_sec=3.0):
            raise SimError('suspect_driver 의 enable 서비스가 없다. 노드가 떠 있는지 확인할 것')
        request = SetBool.Request()
        request.data = bool(on)
        self.enable_cli.call_async(request)


class ScenarioNode(Node):

    def __init__(self):
        super().__init__('scenario_node')

        self.declare_parameter('web.port', web.DEFAULT_PORT)
        self.declare_parameter('web.host', '127.0.0.1')
        self.declare_parameter('web.open_browser', True)
        self.declare_parameter('map_name', 'R_KR_PG_KIAPI')
        self.declare_parameter('mgeo_dir', '')
        # 비워 두면 WSL 게이트웨이 -> 127.0.0.1 순으로 찾는다
        self.declare_parameter('grpc.target', '')
        self.declare_parameter('grpc.client_key', 'eagleeye-scenario')
        self.declare_parameter('control.rate_hz', 30.0)
        self.declare_parameter('patrol_id', '0')
        self.declare_parameter('suspect_id', '1')
        # 'ros2' = suspect_driver 가 몬다 (기본) · 'grpc' = 이 노드가 직접 몬다
        self.declare_parameter('suspect.transport', 'ros2')
        self.declare_parameter('path_topic', '/suspect/global_path')
        self.declare_parameter('enable_service', '/suspect/enable')
        self.declare_parameter('suspect_node', '/suspect_driver')
        # PATROL 순찰 루트 편집기(S15P21A205-136) — 판단으로 보내는 토픽과 코스 표 폴더.
        # 폴더를 비우면 소스 트리의 eagleeye_decision/config 를 찾는다(`runtime/patrol_courses.py`).
        self.declare_parameter('patrol_route_topic', '/scenario/patrol_route')
        self.declare_parameter('patrol_courses_dir', '')
        # 시연 추적(큐 TRACK_SUSPECT)과 추적 카드. 판단 노드를 demo_hint:=true 로 띄워야 힌트를 받는다.
        self.declare_parameter('track_hint_topic', '/scenario/track_hint')
        self.declare_parameter('suspect_fix_topic', '/scenario/suspect_fix')
        self.declare_parameter('track_hint_result_topic', '/decision/track_hint_result')
        self.declare_parameter('decision_state_topic', '/decision/state')
        self.declare_parameter('tracks_topic', '/perception/tracks')
        self.declare_parameter('control_cmd_topic', '/control/cmd')
        # 관제 표시 모의 AI(`runtime/demo_monitor.py`) — 켜면 주행 중 5 Hz 로 주변 차량 속도 · 모의 점수 · 의심/확정 단계를
        # 낸다. comm 노드도 demo_monitor.enabled 로 띄워야 관제에 간다(stack.sh demo_monitor:=true 가 둘 다 켠다).
        self.declare_parameter('demo_monitor.enabled', False)
        self.declare_parameter('demo_monitor_topic', '/scenario/demo_monitor')
        # 관제 연동(4단계) — 모니터링 채널을 구독할 백엔드와 우리 차 코드. comm 노드의 backend.url ·
        # vehicle_code 와 같은 값이어야 한다. 운용자 계정은 환경변수로만 받는다(`runtime/control_link.py`).
        self.declare_parameter('control_link.url', 'http://127.0.0.1:3000')
        self.declare_parameter('control_link.vehicle_code', 'PV_001')

        p = self.get_parameter
        transport = str(p('suspect.transport').value)
        # **모르는 값을 조용히 받아 주지 않는다.** 예전에는 'grpc' 가 아니면 전부
        # ROS 2 로 보내서, 오타 하나(`grp`)가 전송을 바꿔 놓고도 아무 말이 없었다
        # (`runtime/runner.py` 의 TRANSPORTS 주석에 실측을 적었다).
        if transport not in TRANSPORTS:
            raise RuntimeError(
                'suspect.transport 값이 잘못됐다: %r. %s 중 하나여야 한다'
                % (transport, ' 또는 '.join(TRANSPORTS)))

        # ── 시뮬레이터 ──
        # 채널은 종료할 때 반드시 닫는다. gRPC 는 데몬이 아닌 폴링 스레드를 띄우므로
        # 열어 둔 채로는 인터프리터가 끝나지 않는다 — 실측에서 SIGINT·SIGTERM 을
        # 받고도 안 죽어 launch 가 SIGKILL 로 끝냈다.
        self.sim = None
        sim = None
        try:
            sim = SimClient(target=p('grpc.target').value or None,
                            client_key=p('grpc.client_key').value)
            if sim.ping():
                self.sim = sim
                self.get_logger().info('시뮬레이터 연결 — %s (%s)'
                                       % (sim.version(), sim.target))
            else:
                self.get_logger().warn(
                    '시뮬레이터에 닿지 못했다 (후보 %s). 화면은 뜨지만 시작은 안 된다'
                    % ', '.join(sim._candidates))
                sim.close()
                sim = None
        except SimError as exc:
            self.get_logger().warn('gRPC 준비 실패 — %s' % exc)

        # ── 실행기 ──
        runner = None
        if sim is not None:
            bridge = RosBridge(self) if transport != 'grpc' else None
            runner = ScenarioRunner(
                sim, rate_hz=float(p('control.rate_hz').value),
                log=self.get_logger().info,
                suspect_transport=transport, ros_bridge=bridge,
                patrol_id=str(p('patrol_id').value),
                suspect_id=str(p('suspect_id').value))

        # ── 관리 페이지 ──
        self.app = ScenarioApp(
            mgeo_dir=p('mgeo_dir').value or None,
            runner=runner,
            map_name=p('map_name').value,
            courses_dir=p('patrol_courses_dir').value or None)
        # 시뮬레이터가 없어도 보낼 수 있다 — 판단 노드는 시뮬레이터와 무관하게 코스를 받는다.
        self.patrol_route_pub = self.create_publisher(
            String, p('patrol_route_topic').value, PATROL_ROUTE_QOS)
        self.app.patrol_courses.publisher = self._publish_patrol_route
        self._setup_tracking(runner)
        self.app.control_link.url = str(p('control_link.url').value).rstrip('/')
        self.app.control_link.vehicle_code = str(p('control_link.vehicle_code').value)
        if runner is None:
            self.app.log('warn', '시뮬레이터에 붙어 있지 않다. 지도와 설정만 확인할 수 있다')
        elif transport == 'grpc':
            self.app.log('info', 'SUSPECT 를 이 노드가 gRPC 로 몬다 (ROS 2 폴백)')

        self.httpd, _thread, url = web.serve(
            self.app, port=int(p('web.port').value), host=p('web.host').value,
            open_browser=bool(p('web.open_browser').value), background=True)
        self.get_logger().info('관리 페이지 %s' % url)

        # **타이머가 없으면 Ctrl+C 로 안 죽는다.**
        #   이 노드는 주기 작업이 없다(추적 카드 구독은 순찰 스택이 없으면 조용하다). 그러면 rclpy.spin 이
        #   rcl_wait 안에서 무한정 블록하고, 파이썬은 C 호출 중에 시그널 핸들러를
        #   돌리지 못한다. 실측 — SIGINT 와 SIGTERM 을 다 무시하고 SIGKILL 로 죽었다.
        #   주행 루프는 별도 스레드라 이 타이머가 하는 일은 spin 을 깨우는 것뿐이다.
        self.create_timer(0.2, self._wake)

    def _publish_patrol_route(self, text):
        self.patrol_route_pub.publish(String(data=text))

    # ── 시연 추적 ─────────────────────────────────────────────
    def _setup_tracking(self, runner):
        """힌트 발행을 실행기에 달고, 추적 카드가 볼 판단 상태 · 인지 트랙 · 힌트 결과를 구독한다."""
        p = self.get_parameter
        self.map_name = str(p('map_name').value)
        self.track_hint_pub = self.create_publisher(String, p('track_hint_topic').value, TRACK_HINT_QOS)
        self.suspect_fix_pub = self.create_publisher(String, p('suspect_fix_topic').value, TRACK_HINT_QOS)
        if runner is not None:
            runner.hint_sink = self._publish_track_hint
            runner.fix_sink = self._publish_suspect_fix
            runner.tracking_probe = self.app.tracking.target_xy
        if bool(p('demo_monitor.enabled').value):
            self.demo_monitor_pub = self.create_publisher(String, p('demo_monitor_topic').value, TRACK_HINT_QOS)
            if runner is not None:
                runner.demo_sink = self._publish_demo_monitor
            self.get_logger().warn('관제 표시 모의 AI 켜짐 — 주변 차량 점수 · 의심/확정은 참값으로 만든 값이다 (%s)'
                                   % p('demo_monitor_topic').value)
        self.create_subscription(String, p('track_hint_result_topic').value,
                                 lambda msg: self.app.tracking.on_hint_result(msg.data), TRACK_HINT_QOS)
        if PatrolState is None:
            self.get_logger().warn('eagleeye_msgs 가 없다 — 추적 카드에 판단 상태 · 대상이 안 보인다')
            return
        self.create_subscription(PatrolState, p('decision_state_topic').value, self._on_decision_state,
                                 DECISION_STATE_QOS)
        # 센서 프로파일(BEST_EFFORT)로 받는다 — 인지 발행과 맞고, 늦은 표본은 필요 없다.
        self.create_subscription(TrackedObjectArray, p('tracks_topic').value, self._on_tracks,
                                 qos_profile_sensor_data)
        # 제어 지령은 살아 있는지만 본다. 제어의 발행 QoS(RELIABLE · VOLATILE · depth 1)와 맞춘다 — 지난 지령을 쌓아 둘
        # 까닭이 없다. 30 Hz 라 콜백은 시각만 찍는다.
        self.create_subscription(ControlCmd, p('control_cmd_topic').value,
                                 lambda _msg: self.app.tracking.on_control(), CONTROL_CMD_QOS)

    def _publish_track_hint(self, hint):
        """실행기가 만든 힌트(dict)에 맵 이름을 붙여 판단 노드로 보낸다."""
        body = dict(hint, map_name=self.map_name)
        self.track_hint_pub.publish(String(data=json.dumps(body, ensure_ascii=False)))

    def _publish_suspect_fix(self, fix):
        self.suspect_fix_pub.publish(String(data=json.dumps(fix)))

    def _publish_demo_monitor(self, frame):
        self.demo_monitor_pub.publish(String(data=json.dumps(frame, ensure_ascii=False)))

    def _on_decision_state(self, msg):
        self.app.tracking.on_state(msg.state, msg.target_id, msg.risk_score, msg.hold_reason, msg.abort_reason)

    def _on_tracks(self, msg):
        self.app.tracking.on_tracks((o.id, o.position.x, o.position.y, o.velocity.x, o.velocity.y)
                                    for o in msg.objects)

    def _wake(self):
        """spin 을 주기적으로 깨워 시그널이 전달되게 한다. 하는 일은 없다."""

    def shutdown(self):
        """주행을 세우고, 웹 서버와 gRPC 채널을 닫는다.

        하나가 막혀 프로세스가 안 죽으면 차가 마지막 지령으로 계속 굴러간다.
        그래서 각 단계를 독립시키고 기다리는 시간에 상한을 둔다.
        """
        try:
            if self.app.runner is not None:
                self.app.stop()
        except Exception as exc:                # noqa: BLE001
            self.get_logger().warn('정지 중 실패 — %s' % exc)
        # 관제 연동을 먼저 끊는다 — 끄는 중에 세션 이벤트가 와서 시나리오를 다시 띄우면 안 된다.
        try:
            self.app.control_link.close()
        except Exception:                       # noqa: BLE001
            pass
        # 신호 조회 스레드도 gRPC 를 쓴다. 채널을 닫기 전에 세운다.
        try:
            self.app.signals.close()
        except Exception:                       # noqa: BLE001
            pass
        # httpd.shutdown() 은 serve_forever 가 빠져나올 때까지 기다린다.
        closer = threading.Thread(target=self._close_http, daemon=True)
        closer.start()
        closer.join(timeout=3.0)
        # gRPC 채널을 닫지 않으면 폴링 스레드가 남아 인터프리터가 끝나지 않는다.
        if self.sim is not None:
            try:
                self.sim.close()
            except Exception:                   # noqa: BLE001
                pass

    def _close_http(self):
        try:
            self.httpd.shutdown()
            self.httpd.server_close()
        except Exception:                       # noqa: BLE001
            pass


def main(args=None):
    # rclpy 기본 핸들러는 SIGINT 에서 컨텍스트부터 내린다. 그러면 종료 시 차를
    # 세우는 gRPC 호출과 로그가 나가지 못한다. 직접 받는다.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = ScenarioNode()

    def raise_interrupt(signum, frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGINT, raise_interrupt)
    signal.signal(signal.SIGTERM, raise_interrupt)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
