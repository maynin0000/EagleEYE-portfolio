"""MORAI 경계 노드 — 내부 토픽과 시뮬레이터 사이를 잇는다. ROS 2 진입점.

  구독  /control/cmd            eagleeye_msgs/ControlCmd          ← eagleeye_control   30 Hz
  gRPC  ControlVehicle          80 Hz 반복 송신(command_pump)       → MORAI   기본 전송
        SetVehicleTailLight     turn_signal 이 바뀔 때              → MORAI   방향지시등
  발행  /ctrl_cmd               MORAI CtrlCmd                     → MORAI   관측 · transport ros2 의 전송
        /lamps                  MORAI Lamps (바뀔 때)              → MORAI   〃
  구독  /ego_vehicle_status · /object_status                      ← MORAI   참값
  발행  /ground_truth/ego       nav_msgs/Odometry                 → 평가 · 제어 노드 use_gt
        /ground_truth/objects   eagleeye_msgs/TrackedObjectArray  → 〃
  gRPC  GetIntersectionTLInfo   교차로 제어기마다 10 Hz(조회 스레드) ← MORAI   신호 상태
        GetTrafficLightInfo     제어기 응답에 없는 차량 신호(id)      ← MORAI   〃
  발행  /ground_truth/traffic_lights  eagleeye_msgs/TrafficLightArray → 제어 노드 신호 정지

**상위 노드가 MORAI 를 모르게 하는 자리다**(명세 03 §2.4-(7) · 요구사항 SIM-21). 명세가 이
경계에 준 책임 셋이 여기 있다.

  단위 정규화   조향각 rad → CtrlCmd.front_steer(-1~1 · 부호 반대), 참값 deg · km/h → rad · m/s
  버전 전환     MORAI 메시지 타입(convert.py) · 토픽 이름(topic.* 파라미터)
  전송 전환     control.transport — gRPC ControlVehicle 과 ROS 2 /ctrl_cmd 중 무엇으로 몰지

**제어권은 이 노드가 쥔다.** 뜰 때 AUTO_MODE · 기어 D · 시뮬 Start 를 걸고, 끝날 때 제동 →
기어 P · KEYBOARD 로 돌려준다. 제어 노드는 고쳐 가며 몇 분에 한 번씩 다시 띄우는데, 그때마다
기어를 풀었다 걸 이유가 없다. 차를 옮길 때(place_on_route.py)는 이 노드를 띄우기 전에 옮긴다 —
옮기면 기어가 P 로 서고, D 는 이 노드가 뜰 때만 건다.

**/control/cmd 가 control.stale_sec(0.5 s) 넘게 끊기면 제동한다.** 제어 노드가 죽거나 멈춰도
마지막 스로틀을 계속 밀어 넣지 않는다. 제어 노드가 뜨기 전에도 제동이다. gRPC 는 펌프가,
ROS 2 /ctrl_cmd 는 감시 타이머가 같은 창으로 건다.

**방향지시등은 바뀔 때만 보낸다.** /control/cmd 는 30 Hz 로 오지만 turn_signal 은 교차로 · 차선 변경 ·
ABORT 때만 바뀐다. gRPC 송신이 실패하면 보낸 것으로 치지 않고 다음 명령에서 다시 보낸다. 제어 노드가
끊겨도 마지막 상태를 그대로 두고, 이 노드가 끝날 때 끈다. 송신은 명령 수신 콜백에서 하지만 주행 명령은
펌프 스레드가 따로 보내므로 막히지 않는다.

**신호 상태는 조회 스레드가 읽는다**(S15P21A205-100). 교차로 제어기(MGeo intersection_controller_set.json)마다
GetIntersectionTLInfo 를 부르면 K-City 7곳 한 바퀴가 11~20 ms(2026-09-15 실측)이고 시뮬이 느려지면 더 걸린다.
명령 수신과 같은 콜백 그룹에서 부르면 그만큼 /control/cmd 가 막힌다. 제어기 응답에 없는 차량 신호는 id 로 읽는다
(traffic_light_poller 주석). 발행 타이머는 새로 읽은 스냅숏만 낸다. 시뮬레이터 신호 상태는 참값이라 /ground_truth/
아래에 둔다 — 제어 노드가 운영 경로에서 구독하는 유일한 참값이다(eagleeye_msgs/TrafficLightArray 주석).

**상태 줄은 명령 수신과 다른 스레드에서 찍는다.** 리포가 /mnt/c(WSL 9P)에 있으면 rclpy 로그 한
줄이 92 ms 걸린다(control_node 모듈 주석). /control/cmd 는 depth 1 이라, 콜백이 막힌 사이에 온
명령은 버려진다. 방향지시등 전환 로그도 같은 이유로 상태 줄 스레드가 찍는다.
"""

import collections
import math
import os
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu

from eagleeye_common import dds_env, route, traffic_light
from eagleeye_msgs.msg import ControlCmd, TrackedObjectArray, TrafficLightArray

from . import convert, ground_truth, sensor_link
from .command_pump import BRAKE, CommandPump
from .sim_bootstrap import DEFAULT_ENDPOINT, SimBootstrap
from .traffic_light_poller import TrafficLightPoller

# 내부 토픽(ICD §(3)). 이름은 노드 간 계약이라 제어 노드와 글자 그대로 같아야 한다.
TOPIC_CONTROL_CMD = '/control/cmd'
TOPIC_GT_EGO = '/ground_truth/ego'
TOPIC_GT_OBJECTS = '/ground_truth/objects'
TOPIC_GT_TRAFFIC_LIGHTS = '/ground_truth/traffic_lights'

# ICD §(4) 제어 지령. 제어 노드의 발행 프로파일과 같게 둔다 — 구독 쪽이 더 엄격하면 매칭이
# 안 되고, 증상은 상태 줄의 '제어 명령 0.0 Hz' 뿐이다.
QOS_CONTROL_CMD = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
# MORAI 쪽은 Default(RELIABLE). BEST_EFFORT 로 내면 SIM 의 RELIABLE 구독자와 매칭되지 않아
# 명령이 조용히 사라진다.
QOS_MORAI = 10

# 펌프 한 번 송신의 gRPC 타임아웃(초). 주기(80 Hz → 12.5 ms)보다는 길게, 시뮬이
# 멈췄을 때 송신 스레드가 오래 묶이지 않을 만큼은 짧게 둔다.
PUMP_SEND_TIMEOUT_SEC = 0.1

# 방향지시등 gRPC 타임아웃(초). 명령 수신 콜백에서 부르므로 펌프와 같은 이유로 짧게 둔다.
SIGNAL_SEND_TIMEOUT_SEC = 0.1

# 종료할 때 기어 P 를 걸기 전에 펌프로 제동을 보내는 시간(초). 브레이크 1.0 이
# 9.09 m/s²(실측)이면 40 km/h 에서 서는 데 1.2 초다. 나머지는 기어 P 가 잡는다.
SHUTDOWN_BRAKE_SEC = 1.0

# ROS 2 /ctrl_cmd 쪽 끊김 감시 주기(Hz). gRPC 쪽은 펌프가 송신할 때마다 본다.
WATCH_HZ = 20.0

# 센서 설정 파일 기본 이름. MORAI 센서 편집 화면에서 불러오는 그 파일이고, 규칙은
# sim_setup.py 와 같다(`SensorInfo_<차량 모델>`). 순찰차를 바꾸면 이 값도 바꾼다.
DEFAULT_SENSOR_FILE = 'SensorInfo_2021_Hyundai_GV70_Sensor'

# 상태 줄 간격(초). 받은 명령 · 송신 주기를 이 창으로 잰다.
REPORT_SEC = 5.0

# 방향지시등 전환 로그를 비우는 간격(초). 전환 시각은 로그에 따로 싣는다.
EVENT_LOG_SEC = 0.5

# 신호 상태 발행 확인 주기(Hz). 조회 스레드(traffic_light.hz)보다 자주 보고, 새 스냅숏이 있을 때만 낸다.
TRAFFIC_LIGHT_PUBLISH_HZ = 20.0


def _signal_name(signal):
    return '없음' if signal is None else convert.TURN_SIGNAL_NAMES.get(signal, str(signal))


class MoraiIoNode(Node):

    def __init__(self):
        super().__init__('morai_io_node')

        self.declare_parameter('vehicle_id', 'Ego')
        self.declare_parameter('grpc.endpoint', DEFAULT_ENDPOINT)
        # 'grpc' | 'ros2'. ROS 2 /ctrl_cmd 는 명령이 도달은 하지만(EgoVehicleStatus 에
        # 반영됨) AUTO_MODE 에서 차량이 가속하지 않는 것을 실측했다. 기본값은 gRPC.
        self.declare_parameter('control.transport', 'grpc')
        # gRPC 송신 주기(Hz) — command_pump.py 실측표.
        self.declare_parameter('control.grpc_hz', 80.0)
        # /control/cmd 가 이 시간(초) 넘게 끊기면 제동한다.
        self.declare_parameter('control.stale_sec', 0.5)
        # CtrlCmd.front_steer 정규화 분모(deg). gRPC GetVehicleSpec 이 주면 그 값을 쓴다.
        self.declare_parameter('vehicle.max_steering_deg', 35.58)
        # MORAI 토픽 이름(버전 전환). 명세는 /ctrl_cmd_0 이나 26.R1.H3 실측은 /ctrl_cmd 다.
        self.declare_parameter('topic.ctrl_cmd', '/ctrl_cmd')
        self.declare_parameter('topic.lamps', '/lamps')
        self.declare_parameter('topic.ego_status', '/ego_vehicle_status')
        self.declare_parameter('topic.object_status', '/object_status')
        # 신호 상태(S15P21A205-100) — 교차로 제어기 목록을 <mgeo_dir>/<map_name> 에서 읽는다. 순찰 경로를 만드는
        # 노드(판단 · 제어 · 기록기)와 같은 맵을 준다. mgeo_dir 를 비우면 EAGLEEYE_MGEO_DIR → 조상 폴더(route.MGEO).
        self.declare_parameter('map_name', 'R_KR_PG_K-City')
        self.declare_parameter('mgeo_dir', '')
        self.declare_parameter('traffic_light.enabled', True)
        self.declare_parameter('traffic_light.hz', 10.0)
        self.declare_parameter('traffic_light.timeout_sec', 0.1)
        # 센서 브리지 연결(S15P21A205-197) — 사람이 MORAI 화면에서 센서를 Disconnect → Connect 하던
        # 일을 gRPC 로 대신한다. 지금 주소를 읽어 **다를 때만** 건다(sensor_link 모듈 설명).
        self.declare_parameter('sensor_link.enabled', True)
        # 브리지가 도는 기계의 주소. 비우면 시뮬레이터에 닿는 우리 쪽 주소를 스스로 찾는다.
        self.declare_parameter('sensor_link.bridge_ip', '')
        self.declare_parameter('sensor_link.bridge_port', '9090')
        # 센서 설정 파일 이름(MoraiLauncher SaveFile/Sensor/<버전>/<이름>.json).
        # **비우면 발행 재개(LoadSensorFile)를 걸지 못한다** — 주소만 고치고 센서는 안 살아난다
        # (2026-09-16 실측: 연결 31 소켓인데 수신 0, 파일 재적용 뒤 즉시 수신). 이름을 모르는 채
        # 부르면 시뮬레이터가 센서를 지우므로 빈 값이면 건너뛴다. 차종을 바꾸면 여기도 바꾼다 —
        # sim_setup.py 의 규칙과 같다(`SensorInfo_<차량>`).
        self.declare_parameter('sensor_link.sensor_file', DEFAULT_SENSOR_FILE)
        self.declare_parameter('sensor_link.check_sec', 5.0)
        # 이 시간(초) 넘게 센서 프레임이 없으면 안 오는 것으로 본다.
        self.declare_parameter('sensor_link.stale_sec', 3.0)
        # 센서가 오는지 볼 토픽. 표준 타입이라 MORAI 메시지 의존이 늘지 않는다(IMU 20 Hz).
        self.declare_parameter('sensor_link.topic', '/eagleeye/imu')

        self.transport = self.get_parameter('control.transport').value
        if self.transport not in ('grpc', 'ros2'):
            # 오타면 /ctrl_cmd 만 나가고 차는 안 움직인다. 증상이 'ros2' 와
            # 똑같아서 설정을 의심하기까지 오래 걸린다.
            self.get_logger().warn(
                f"control.transport '{self.transport}' 는 모르는 값이다 "
                "('grpc' | 'ros2') — gRPC 로 보내지 않는다")
        self.stale_sec = float(self.get_parameter('control.stale_sec').value)
        self.max_steering_rad = math.radians(
            float(self.get_parameter('vehicle.max_steering_deg').value))

        self.cmd_at = None                  # 마지막 /control/cmd 도착 시각(monotonic)
        self.cmd_count = 0
        self.bad_count = 0                  # 유한하지 않아 제동으로 바꾼 명령 수
        self.braking = True                 # 끊김 제동 중인가. 바뀔 때만 한 줄 남긴다
        self.gt_count = {'ego': 0, 'objects': 0}
        self._report_prev = None
        # ── 방향지시등 ──
        self.turn_signal = None             # 시뮬레이터에 마지막으로 보낸 번호
        self.signal_failed = 0              # gRPC 송신 실패 누적 — 상태 줄이 창마다 찍는다
        # (전환 시각, 이전, 이후). 명령 콜백이 쌓고 상태 줄 스레드가 찍는다 — deque 는 스레드 안전하다.
        self.signal_events = collections.deque(maxlen=50)
        # ── 신호 상태 ──
        self.tl_poller = None               # 조회 스레드(TrafficLightPoller). 꺼 두었거나 제어기가 없으면 None
        self._tl_round = None               # 마지막으로 낸 스냅숏 번호
        self._tl_by_id_logged = False       # id 로 읽는 신호 목록을 한 번 남겼나

        # 콜백 그룹 — 명령 · 감시 · 참값 중계는 한 그룹이라 차례로 돌고, 상태 줄만 따로 돈다
        # (모듈 주석 끝 문단). 상태 줄은 수만 읽는다.
        self._io_group = MutuallyExclusiveCallbackGroup()
        self._report_group = MutuallyExclusiveCallbackGroup()

        # ── 센서 브리지 연결 (S15P21A205-197) ──
        endpoint = self.get_parameter('grpc.endpoint').value
        self.sensor_link_on = bool(self.get_parameter('sensor_link.enabled').value)
        self.sensor_stale_sec = float(self.get_parameter('sensor_link.stale_sec').value)
        self.sensor_at = None               # 마지막 센서 프레임 도착 시각(monotonic)
        self._link_prev = None              # 직전 판정 — 같은 말을 창마다 찍지 않는다
        self.bridge_ip = (str(self.get_parameter('sensor_link.bridge_ip').value).strip()
                          or sensor_link.local_ip_for(endpoint))
        self.bridge_port = str(self.get_parameter('sensor_link.bridge_port').value).strip()

        # ── gRPC: 제어권 인수 · 기어 D · 시뮬 시작 · 차량 제원 ──
        self.boot = SimBootstrap(
            vehicle_id=self.get_parameter('vehicle_id').value,
            endpoint=endpoint,
            sensor_file=str(self.get_parameter('sensor_link.sensor_file').value).strip(),
            logger=self.get_logger())
        self.pump = None
        self.boot.prepare()
        try:
            self._read_vehicle_spec()
            if self.transport == 'grpc':
                # 콜백은 set() 으로 최신 명령만 바꾸고 송신은 펌프가 한다. 첫 명령은 제동이다.
                self.pump = CommandPump(
                    send=lambda thr, brk, steer: self.boot.drive(
                        throttle=thr, brake=brk, steer_rad=steer,
                        timeout=PUMP_SEND_TIMEOUT_SEC, quiet=True),
                    hz=float(self.get_parameter('control.grpc_hz').value),
                    stale_sec=self.stale_sec)
                self.pump.start()

            self.ctrl_pub = self.create_publisher(
                convert.CtrlCmd, self.get_parameter('topic.ctrl_cmd').value, QOS_MORAI)
            self.lamps_pub = self.create_publisher(
                convert.Lamps, self.get_parameter('topic.lamps').value, QOS_MORAI)
            self.gt_ego_pub = self.create_publisher(
                Odometry, TOPIC_GT_EGO, qos_profile_sensor_data)
            self.gt_objects_pub = self.create_publisher(
                TrackedObjectArray, TOPIC_GT_OBJECTS, qos_profile_sensor_data)
            self.traffic_pub = self.create_publisher(
                TrafficLightArray, TOPIC_GT_TRAFFIC_LIGHTS, qos_profile_sensor_data)

            g = self._io_group
            self.create_subscription(
                ControlCmd, TOPIC_CONTROL_CMD, self.on_control_cmd, QOS_CONTROL_CMD,
                callback_group=g)
            self.create_subscription(
                convert.EgoVehicleStatus, self.get_parameter('topic.ego_status').value,
                self.on_ego_status, QOS_MORAI, callback_group=g)
            self.create_subscription(
                convert.ObjectStatusList, self.get_parameter('topic.object_status').value,
                self.on_object_status, QOS_MORAI, callback_group=g)

            self.create_timer(1.0 / WATCH_HZ, self.on_watch_tick, callback_group=g)
            self._start_traffic_lights()
            if self.tl_poller is not None:
                self.create_timer(1.0 / TRAFFIC_LIGHT_PUBLISH_HZ, self.on_traffic_light_tick,
                                  callback_group=g)
            if self.sensor_link_on:
                # 센서가 실제로 오는지는 브리지가 재발행하는 토픽으로 본다. 조치는 gRPC 다.
                # 명령 · 참값과 다른 그룹에 둔다 — 여기서 도는 gRPC 호출이 /control/cmd 를 막으면 안 된다.
                self.create_subscription(
                    Imu, str(self.get_parameter('sensor_link.topic').value),
                    self.on_sensor_frame, qos_profile_sensor_data,
                    callback_group=self._report_group)
                self.create_timer(float(self.get_parameter('sensor_link.check_sec').value),
                                  self.on_sensor_link_tick, callback_group=self._report_group)
            self.create_timer(REPORT_SEC, self.on_report_tick, callback_group=self._report_group)
            self.create_timer(EVENT_LOG_SEC, self.on_event_tick, callback_group=self._report_group)
        except Exception:
            # prepare() 가 이미 제어권을 넘겨받고 기어를 D 에 두었다. 여기서
            # 그냥 올려 보내면 조종자 없는 차가 D 에 물린 채 남아 다음 실행이
            # '굴러가는 차' 에서 시작한다. 반납부터 하고 예외를 올린다.
            if self.tl_poller is not None:
                self.tl_poller.stop()
            if self.pump is not None:
                self.pump.stop()
            self.boot.release()
            raise

    def _read_vehicle_spec(self):
        """시뮬레이터 차량 제원을 읽어 조향 정규화 분모로 쓰고 로그에 남긴다.

        제어 노드는 제원을 파라미터(vehicle.*)로 받는다 — MORAI 에 묻지 않기 때문이다.
        차종을 바꾸면 여기 찍힌 값과 제어 노드 파라미터를 맞춘다.
        """
        spec = self.boot.observe() or {}
        if 'wheelbase' not in spec:
            self.get_logger().warn(
                '차량 제원을 못 읽었다 — 조향 정규화에 vehicle.max_steering_deg '
                f'{math.degrees(self.max_steering_rad):.2f}° 를 쓴다')
            return
        self.max_steering_rad = math.radians(float(spec['max_steering']))
        self.get_logger().info(
            f"차량 제원(GetVehicleSpec) — 축거 {spec['wheelbase']:.3f} m · "
            f"전장 {spec['length']:.3f} m · 최대조향 {spec['max_steering']:.2f}° "
            '— 제어 노드 vehicle.* 파라미터와 같아야 한다')

    # ── 센서 브리지 연결 (S15P21A205-197) ───────────────────
    def on_sensor_frame(self, msg):        # noqa: ARG002 — 도착 시각만 본다
        """센서가 오고 있다는 표시. 내용은 보지 않는다 — 인지 노드 몫이다."""
        self.sensor_at = time.monotonic()

    def on_sensor_link_tick(self):
        """센서가 브리지로 오는지 보고, 필요하면 gRPC 로 다시 건다.

        **차가 달리는 중에는 주소를 다시 걸지 않는다.** `SetVehicleNetwork` 는 제어 입력
        경로까지 다시 세워서 달리던 차의 스로틀이 먹지 않는다(`sim_bootstrap.connect_network`).
        제동 중이거나 아직 명령을 받은 적이 없을 때만 건다.
        """
        fresh = (self.sensor_at is not None
                 and (time.monotonic() - self.sensor_at) < self.sensor_stale_sec)
        standing = self.braking or self.cmd_at is None
        decision = self.boot.ensure_sensor_link(
            self.bridge_ip, self.bridge_port, sensor_fresh=fresh, allow_relink=standing)

        # 같은 판정을 창마다 되풀이하지 않는다. 바뀔 때만 한 줄 남긴다.
        key = (decision.action, decision.reason, decision.control_stuck)
        if key == self._link_prev:
            return
        self._link_prev = key
        if decision.action == sensor_link.RELINK and not standing:
            self.get_logger().warn(
                f'센서 주소가 다른데 차가 달리는 중이라 두었다 — {decision.reason}')
        elif decision.action != sensor_link.NONE:
            self.get_logger().info(f'센서 연결 — {decision.reason}')
        if decision.control_stuck:
            # gRPC 로는 안 바뀌는 자리다(docs/서버2대-시뮬제어-분리.md §1.11).
            self.get_logger().warn(
                '제어 채널 %s 이 %s:%s 를 안 본다 — MORAI 화면에서 고쳐야 한다(gRPC 로는 안 바뀐다)'
                % (' · '.join(str(p) for p in decision.control_stuck),
                   self.bridge_ip, self.bridge_port))

    # ── 제어 명령 ───────────────────────────────────────────
    def on_control_cmd(self, msg):
        """최신 명령으로 바꾼다. gRPC 는 펌프가 실어 보내고, /ctrl_cmd 는 여기서 바로 낸다."""
        cmd = convert.sanitize_command(msg.throttle, msg.brake, msg.steering,
                                       self.max_steering_rad)
        if cmd is None:
            # NaN 을 그대로 자르면 전 스로틀이 된다(convert.sanitize_command). 상태 줄이 센다.
            self.bad_count += 1
            cmd = BRAKE
        self.cmd_at = time.monotonic()
        self.cmd_count += 1
        if self.pump is not None:
            self.pump.set(*cmd)
        self._publish_ctrl(cmd)
        self._apply_turn_signal(convert.sanitize_turn_signal(msg.turn_signal))

    def _publish_ctrl(self, cmd):
        """/ctrl_cmd 로 낸다. transport ros2 면 이것이 실제 명령이고, grpc 면 관측·기록용이다."""
        msg = convert.make_ctrl_cmd(*cmd, self.max_steering_rad)
        msg.header.stamp = self.get_clock().now().to_msg()
        self.ctrl_pub.publish(msg)

    def _apply_turn_signal(self, signal):
        """방향지시등이 바뀌었을 때만 보낸다 — gRPC SetVehicleTailLight · ROS 2 /lamps.

        gRPC 가 실패하면 보낸 것으로 치지 않는다. 다음 /control/cmd 에서 다시 보낸다.
        """
        if signal == self.turn_signal:
            return
        if self.transport == 'grpc' and not self.boot.turn_signal(
                signal, timeout=SIGNAL_SEND_TIMEOUT_SEC, quiet=True):
            self.signal_failed += 1
            return
        self._publish_lamps(signal)
        self.signal_events.append((self.get_clock().now().nanoseconds * 1e-9,
                                   self.turn_signal, signal))
        self.turn_signal = signal

    def _publish_lamps(self, signal):
        lamps = convert.make_lamps(signal)
        lamps.header.stamp = self.get_clock().now().to_msg()
        self.lamps_pub.publish(lamps)

    def on_watch_tick(self):
        """/control/cmd 가 끊겼으면 /ctrl_cmd 로 제동을 낸다. 끊기고 이어질 때 한 줄씩 남긴다."""
        stale = self.cmd_at is None or time.monotonic() - self.cmd_at > self.stale_sec
        if stale and not self.braking:
            self.get_logger().warn(
                f'제어 명령 끊김 {self.stale_sec:.1f} s — 제동한다 (control_node 가 죽었거나 멈췄다)')
        elif not stale and self.braking:
            self.get_logger().info('제어 명령 수신 — 명령을 따른다')
        self.braking = stale
        if stale:
            self._publish_ctrl(BRAKE)

    # ── 참값 ────────────────────────────────────────────────
    def on_ego_status(self, msg):
        odom = ground_truth.ego_odometry(msg)
        self._stamp_if_missing(odom.header)
        self.gt_ego_pub.publish(odom)
        self.gt_count['ego'] += 1

    def on_object_status(self, msg):
        tracks = ground_truth.object_tracks(msg)
        self._stamp_if_missing(tracks.header)
        self.gt_objects_pub.publish(tracks)
        self.gt_count['objects'] += 1

    def _stamp_if_missing(self, header):
        """MORAI 가 시각을 비워 보냈으면 받은 시각을 싣는다. 0 이면 받는 쪽이 나이를 잴 수 없다."""
        if header.stamp.sec == 0 and header.stamp.nanosec == 0:
            header.stamp = self.get_clock().now().to_msg()

    # ── 신호 상태 ───────────────────────────────────────────
    def _start_traffic_lights(self):
        """교차로 제어기 목록을 MGeo 에서 읽고 신호 상태 조회 스레드를 띄운다.

        꺼 두었거나 신호 파일이 없으면 띄우지 않는다. 그러면 신호 상태가 나가지 않아 제어 노드가 신호 교차로마다
        정지선 앞에 선다 — 신호를 모르는 채 교차로를 지나가지 않는다.
        """
        if not self.get_parameter('traffic_light.enabled').value:
            self.get_logger().warn(
                f'traffic_light.enabled false — {TOPIC_GT_TRAFFIC_LIGHTS} 를 내지 않는다. '
                '제어 노드는 신호 교차로마다 선다')
            return
        map_name = self.get_parameter('map_name').value
        folder = os.path.join(self.get_parameter('mgeo_dir').value or route.MGEO, map_name)
        ids = traffic_light.intersection_ids(folder)
        lights = traffic_light.car_light_ids(folder)
        if not ids and not lights:
            self.get_logger().warn(
                f'신호 파일 없음 — {folder} 에 intersection_controller_set.json · traffic_light_set.json 이 없다. '
                '신호 상태를 내지 않는다')
            return
        hz = float(self.get_parameter('traffic_light.hz').value)
        timeout = float(self.get_parameter('traffic_light.timeout_sec').value)
        self.tl_poller = TrafficLightPoller(
            read=lambda iid: self.boot.intersection_lights(iid, timeout=timeout),
            intersections=ids, hz=hz,
            read_light=lambda lid: self.boot.traffic_light(lid, timeout=timeout), lights=lights)
        self.tl_poller.start()
        self.get_logger().info(
            f'신호 상태 조회 — {map_name} 교차로 제어기 {len(ids)}곳 · 차량 신호 {len(lights)}개'
            f'(제어기 응답에 없으면 id 로) · {hz:g} Hz → {TOPIC_GT_TRAFFIC_LIGHTS}')

    def on_traffic_light_tick(self):
        """조회 스레드가 새로 읽은 신호 상태가 있으면 낸다. 헤더 시각은 한 바퀴 읽기를 마친 시각이다."""
        snap = self.tl_poller.snapshot()
        if snap is None or snap.round == self._tl_round:
            return
        age = max(0.0, time.monotonic() - snap.at)
        stamp = (self.get_clock().now() - Duration(nanoseconds=int(age * 1e9))).to_msg()
        self.traffic_pub.publish(ground_truth.traffic_lights(snap.lights, stamp))
        self._tl_round = snap.round

    # ── 상태 ────────────────────────────────────────────────
    def on_event_tick(self):
        """방향지시등 전환을 한 줄씩 찍는다. 전환 시각(ROS 시계)을 같이 싣는다 — 찍는 시각은 늦다."""
        while self.signal_events:
            at, before, after = self.signal_events.popleft()
            self.get_logger().info(
                f'방향지시등 {_signal_name(before)} → {_signal_name(after)} (전환 시각 {at:.2f})')

    def on_report_tick(self):
        """지난 보고 이후 받은 제어 명령 주기 · gRPC 송신 주기 · 실패 · 감시 제동 수.

        조향이 덜 먹는 것 같으면 송신 주기부터 본다 — 80 Hz 가 안 나오면 실효 조향이
        준다(command_pump.py 실측표).
        """
        now = time.monotonic()
        p = self.pump
        tl = self.tl_poller
        cur = (now, self.cmd_count, self.bad_count,
               p.sent if p else 0, p.failed if p else 0, p.stale if p else 0,
               self.signal_failed, tl.rounds if tl else 0, tl.failed if tl else 0)
        prev, self._report_prev = self._report_prev, cur
        if prev is None or now <= prev[0]:
            return
        dt = now - prev[0]
        txt = f'[{self.transport}] 제어 명령 {(cur[1] - prev[1]) / dt:4.1f} Hz'
        if cur[2] > prev[2]:
            txt += f' (유한하지 않은 값 {cur[2] - prev[2]} → 제동)'
        if p is not None:
            txt += f' · gRPC 송신 {(cur[3] - prev[3]) / dt:3.0f} Hz'
            if cur[4] > prev[4]:
                txt += f' 실패 {cur[4] - prev[4]}'
            if cur[5] > prev[5]:
                txt += f' 감시제동 {cur[5] - prev[5]}'
        if self.turn_signal not in (None, convert.TURN_SIGNAL_OFF):
            txt += f' · 방향지시등 {_signal_name(self.turn_signal)}'
        if cur[6] > prev[6]:
            txt += f' · 방향지시등 송신 실패 {cur[6] - prev[6]}'
        if tl is not None:
            snap = tl.snapshot()
            direct = f' · id {len(snap.by_id)}' if snap and snap.by_id else ''
            txt += (f' · 신호 조회 {(cur[7] - prev[7]) / dt:4.1f} Hz'
                    f'(신호 {len(snap.lights) if snap else 0}{direct} · 한 바퀴 {tl.last_round_ms:.0f} ms)')
            if cur[8] > prev[8]:
                txt += f' 실패 {cur[8] - prev[8]}'
            if tl.given_up:
                txt += f' · 시뮬에 없는 신호 {len(tl.given_up)}'
            if snap is not None and not self._tl_by_id_logged:
                # 맵 판본이 달라 제어기 응답에서 빠진 신호가 무엇인지 한 번 남긴다(traffic_light_poller 주석).
                self._tl_by_id_logged = True
                if snap.by_id:
                    self.get_logger().info(
                        f'교차로 제어기 응답에 없는 차량 신호 {len(snap.by_id)}개는 id 로 읽는다 — {" · ".join(snap.by_id)}')
        if self.braking:
            txt += (' · 제동 중 — 제어 명령을 아직 못 받았다(control.sh)' if self.cmd_at is None
                    else ' · 제동 중 — 제어 명령 끊김')
        relayed = ' · '.join(f'{k} {v}' for k, v in self.gt_count.items() if v)
        if relayed:
            txt += f' · 참값 중계 누적 {relayed}'
        self.get_logger().info(txt)

    # ── 정리 ────────────────────────────────────────────────
    def shutdown(self):
        """신호 조회 정지 → 제동 → 펌프가 제동을 실어 보낼 시간 → 펌프 정지 → 방향지시등 끔 → 기어 P · KEYBOARD 반납.

        펌프를 먼저 세우면 제동이 한 번도 안 나간 채 기어 P 가 걸린다. Ctrl+C 종료에서는
        rclpy 가 이미 내려가 있어 /ctrl_cmd 는 못 보내는데, 그렇다고 gRPC 제동까지 건너뛰면 안 된다.
        방향지시등을 켜 둔 채 반납하면 다음 실행까지 깜빡인다.
        """
        if self.tl_poller is not None:
            self.tl_poller.stop()
        if self.pump is not None:
            self.pump.set(*BRAKE)
        if rclpy.ok():
            try:
                self._publish_ctrl(BRAKE)
            except Exception as exc:  # noqa: BLE001 — 종료 경로에서 더 던지지 않는다
                self.get_logger().warn(f'제동 명령 발행 실패: {exc}')
        if self.pump is not None:
            time.sleep(SHUTDOWN_BRAKE_SEC)
            self.pump.stop()
        if self.turn_signal not in (None, convert.TURN_SIGNAL_OFF):
            self.boot.turn_signal(convert.TURN_SIGNAL_OFF, timeout=SIGNAL_SEND_TIMEOUT_SEC)
            if rclpy.ok():
                try:
                    self._publish_lamps(convert.TURN_SIGNAL_OFF)
                except Exception:  # noqa: BLE001 — 종료 경로에서 더 던지지 않는다
                    pass
        self.boot.release()


def main(args=None):
    # 브리지 5 · 계기판 6 · 제어 7 · 인지 8 · 기록기 9 · 판단 10 · MORAI 경계 12.
    # 겹치면 나중에 뜨는 쪽이 죽는다.
    dds_env.claim_participant_index(dds_env.INDEX_MORAI_IO)
    rclpy.init(args=args)
    # 스레드 둘 — 명령 · 감시 그룹 하나 · 상태 줄 하나(모듈 주석 끝 문단).
    executor = MultiThreadedExecutor(num_threads=2)
    # 노드 생성도 try 안에 둔다. 밖에 두면 __init__ 이 던졌을 때 finally 가 아예
    # 돌지 않아 rclpy 가 정리되지 않은 채 프로세스가 끝난다. (제어권 반납은
    # MoraiIoNode.__init__ 이 자기 예외 경로에서 직접 한다.)
    node = None
    try:
        node = MoraiIoNode()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001
        # Ctrl+C 에서 rclpy 는 컨텍스트부터 내린다. 그 사이에 돈 타이머의 publish 가
        # "publisher's context is invalid" 로 던진다(판단 노드 2026-09-13 실측). 종료
        # 중이면 삼키고, 아니면 진짜 오류이므로 올린다.
        if rclpy.ok():
            raise
    finally:
        executor.shutdown()
        if node is not None:
            node.shutdown()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
