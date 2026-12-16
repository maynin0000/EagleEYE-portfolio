"""시뮬레이터 준비·정리와 gRPC 주행 명령.

기본 설정(control.transport: grpc)에서는 주행 명령도 여기(drive)로 나간다 —
morai_io_node 가 command_pump 로 반복 송신한다. ROS 2 `/ctrl_cmd` 는 관측용으로 함께 나간다.

  기동  ① 제어 모드 → AUTO_MODE(3).  KEYBOARD(1) 이면 외부 명령을 무시한다
        ② 기어      → D(4).          P(1) 이면 스로틀이 먹어도 차가 안 움직인다
        ③ 시뮬 Start·Resume.         정지 상태면 물리가 진행되지 않는다
        ④ 차량 제원 조회 (조향 정규화 분모 · 제어 노드 vehicle.* 파라미터와 대조)

  신호  교차로 제어기마다 신호 상태 조회(intersection_lights) — morai_io_node 조회 스레드가 부른다. 제어기 응답에 없는 신호는 id 로(traffic_light)

  종료  기어 P + 제어 모드 KEYBOARD 반납. 안 하면 다음 실행 때 차가 굴러간 채
        시작하거나 UI 조작이 먹지 않는다.

실측(2026-09-09) — ①②③ 중 하나라도 빠지면 `EgoVehicleStatus.accel` 은 1.0 으로
보고되는데 위치는 소수점 둘째 자리까지 그대로다. 원인을 찾기 어려운 증상이다.
"""

import os
import sys
import time

from . import sensor_link

# 생성된 protobuf 모듈이 `from morai.actor import ...` 절대 import 를 쓴다.
_VENDOR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'vendor')
if _VENDOR not in sys.path:
    sys.path.insert(0, _VENDOR)

# 시뮬레이터가 다른 기계에 있으면 EAGLEEYE_MORAI_GRPC 로 준다(S15P21A205-168).
# 주소를 안 넘기는 부르는 쪽(배치 도구 · 기록기)도 환경변수 하나로 원격을 가리킨다.
DEFAULT_ENDPOINT = os.environ.get('EAGLEEYE_MORAI_GRPC') or '127.0.0.1:7789'
# 센서가 붙을 곳 = 센서 브리지가 도는 기계. 두 기계로 가르면 127.0.0.1 이 아니다.
DEFAULT_BRIDGE = os.environ.get('EAGLEEYE_BRIDGE') or '127.0.0.1:9090'

GEAR_P = 1
GEAR_D = 4
MODE_KEYBOARD = 1
MODE_AUTO = 3

# Infrastructure/GetTrafficLightInfo 조회 방식 — 1 링크 id · 2 신호 id.
GET_TL_INFO_BY_TL_ID = 2


class SimBootstrap:
    """gRPC 연결을 들고 있는다. 실패해도 예외를 올리지 않는다."""

    def __init__(self, vehicle_id='Ego', endpoint=DEFAULT_ENDPOINT,
                 timeout=3.0, logger=None, sensor_file=''):
        # 센서 설정 파일 이름(MoraiLauncher SaveFile/Sensor/<버전>/<이름>.json). 비우면 다시 걸지 않는다.
        self.sensor_file = sensor_file
        self.vehicle_id = vehicle_id
        self.endpoint = endpoint
        self.timeout = timeout
        self.logger = logger
        self.channel = None
        self.actor = None
        self.sim = None
        self.infra = None
        self.target = None
        self.ok = False

    def _say(self, msg, warn=False):
        """로그 한 줄. **info 와 warn 을 같은 줄에서 부르면 안 된다.**

        rclpy 로거는 호출 위치(파일:줄:함수)로 상태를 캐시해서, 같은 자리가
        심각도를 바꾸면 `ValueError: Logger severity cannot be changed between
        calls.` 를 던진다. gRPC 호출이 한 번 실패해 경고를 찍는 순간 그 예외가
        올라와 제어 노드가 통째로 죽었다(2026-09-13, release 중). 그 사이 제어
        명령이 끊겨 차가 기어 D 크리핑으로 13 m 굴러갔다.

        rosbridge_server._say 에서 같은 버그를 먼저 잡았는데(센서 스레드 사망)
        여기에 같은 한 줄이 남아 있었다. 분기를 호출 위치로 나눈다.
        """
        if not self.logger:
            print(msg)
        elif warn:
            self.logger.warn(msg)
        else:
            self.logger.info(msg)

    def connect(self):
        try:
            import grpc
            from morai.actor import actor_pb2_grpc
            from morai.common import enum_pb2, object_identifier_pb2, object_info_pb2
            from morai.infrastructure import infrastructure_pb2_grpc
            from morai.simulation import simulation_pb2_grpc
        except ImportError as exc:
            self._say(f'gRPC 모듈 없음 ({exc}) — SIM UI 에서 직접 맞출 것', warn=True)
            return False

        try:
            self.channel = grpc.insecure_channel(self.endpoint)
            self.actor = actor_pb2_grpc.ActorStub(self.channel)
            self.sim = simulation_pb2_grpc.SimulationStub(self.channel)
            self.infra = infrastructure_pb2_grpc.InfrastructureStub(self.channel)
            self.target = object_info_pb2.ObjectInfo(
                id=object_identifier_pb2.ObjectIdentifier(value=self.vehicle_id),
                object_type=enum_pb2.ObjectType.OBJECT_TYPE_VEHICLE)
            self.ok = True
            return True
        except Exception as exc:  # noqa: BLE001
            self._say(f'gRPC 연결 실패 ({type(exc).__name__}) — SIM UI 에서 직접 맞출 것',
                      warn=True)
            return False

    def _start_param(self, empty_pb2):
        """진행을 거는 Start 에 실을 값 — **자차 이름표를 지킨다**.

        빈 값으로 Start 를 부르면 시뮬이 자차 이름표를 기본값 'Ego' 로 되돌린다
        (2026-09-25 실측 — sim_setup.py --ego-label police 로 띄운 뒤 이 노드가 뜨자
        화면의 이름이 Ego 로 돌아갔다). `EAGLEEYE_EGO_LABEL` 이 있으면 실어 보낸다.
        id 는 'Ego' 그대로다 — 우리 노드 · 도구가 전부 그 id 로 자차를 찾는다.
        """
        label = os.environ.get('EAGLEEYE_EGO_LABEL', '').strip()
        if not label:
            return empty_pb2.Empty()
        from morai.simulation import start_param_pb2

        param = start_param_pb2.StartParam()
        param.ego_setting.ego_id = self.vehicle_id
        param.ego_setting.label = label
        # **지금 자리를 같이 싣는다.** 이름표를 실은 Start 는 자차를 다시 만드는데, 자리를 안 주면
        # 맵 기본 시작점(KIAPI 원점 부근 · 진행 방향 반대)에 세워 경로가 안 만들어진다
        # (2026-09-25 실측 — `(-7.3, 7.3) heading 53° 근처에 진행 방향이 맞는 링크가 없다`).
        try:
            got = self.actor.GetActorState(self.target, timeout=self.timeout)
            param.ego_transform.CopyFrom(got.transform)
        except Exception as exc:  # noqa: BLE001
            self._say(f'자차 자리를 못 읽어 기본 시작점으로 둔다 ({type(exc).__name__})', warn=True)
        return param

    def prepare(self):
        """제어권을 넘겨받고 시뮬을 진행 상태로 만든다. 성공 여부를 돌려준다."""
        if not self.ok and not self.connect():
            return False
        try:
            from google.protobuf import empty_pb2
            from morai.actor import actor_set_pb2

            # **AUTO 를 한 번 거쳐서 건다.** 이미 AUTO 인 채로 먹통이 된 차는 AUTO 를 다시
            # 걸어도 풀리지 않는다 — gRPC 는 전부 성공을 돌려주고 스로틀 1.0 이 들어가는데
            # 이동이 0 이다(2026-09-18 K-City 실측: 같은 시각 NPC 는 잘 달렸다). KEYBOARD 로
            # 내렸다가 다시 AUTO 로 올리면 그 자리에서 풀린다(6 초에 44 m). 그동안 사람이
            # MORAI 화면에서 제어 모드를 돌려야 했던 것이 이것이다.
            for mode in (MODE_KEYBOARD, MODE_AUTO):
                self.actor.SetVehicleControlMode(
                    actor_set_pb2.VehicleControlModeParam(actor_info=self.target, mode=mode),
                    timeout=self.timeout)
                time.sleep(0.3)
            self.actor.SetVehicleGear(
                actor_set_pb2.VehicleGear(actor_info=self.target, gear=GEAR_D),
                timeout=self.timeout)
            time.sleep(0.3)
            # **AI 를 끈다.** 켜져 있으면 시뮬레이터가 스스로 몰아서 우리 명령이 통째로 무시된다 —
            # gRPC 는 전부 성공을 돌려주고 차만 안 움직인다(2026-09-16 실측: AUTO · 기어 D · 80 Hz
            # 송신 실패 0 인데 이동 0.00 m, SetAI(False) 한 번에 4 초 13.8 m). 맵 · 차량을 바꿔
            # 자차가 새로 뜨면 AI 가 기본으로 켜져 있다.
            for call, value in ((self.actor.SetAI, False), (self.actor.SetPhysics, True),
                                (self.actor.SetPause, False)):
                try:
                    call(actor_set_pb2.EnableActor(actor_info=self.target, enable=value),
                         timeout=self.timeout)
                except Exception as exc:  # noqa: BLE001
                    self._say(f'자차 상태 설정 실패 ({type(exc).__name__})', warn=True)
            self.sim.Start(self._start_param(empty_pb2), timeout=self.timeout)
            self.sim.Resume(empty_pb2.Empty(), timeout=self.timeout)

            self._say(f"SIM 준비 완료 — '{self.vehicle_id}' AUTO(3) · 기어 D(4) · AI 끔 · 시뮬 진행")
            return True
        except Exception as exc:  # noqa: BLE001
            self._say(f'SIM 준비 실패 ({type(exc).__name__}: {str(exc)[:100]})', warn=True)
            return False

    def connect_network(self, bridge_ip=None, bridge_port=None):
        """센서 브리지를 다시 붙인다 — MORAI 의 Disconnect → Connect (S15P21A205-169).

        **센서가 안 들어올 때만 부른다.** 이 호출은 차량의 제어 입력 경로까지 다시 세워서,
        붙어 있는데도 부르면 스로틀이 먹지 않는다 — 2026-09-16 실측: 전속 10 초에 부르지
        않으면 88 km/h, 부르면 6.6 km/h 에서 더 오르지 않았다. prepare() 에서는 부르지 않는다.

        MORAI 센서 브리지는 끊기면 스스로 재접속하지 않는다. 차량을 옮기거나 노드를 다시
        띄울 때마다 끊기므로, 사람이 시뮬 화면에서 누르는 대신 여기서 건다.

        지금 설정을 읽어 그대로 돌려보내되 **ip_settings 를 채워야 한다** — 비우면
        'Set NetworkIPConfig failed' 로 거절된다(2026-09-16 실측).
        """
        # 주소를 안 주면 DEFAULT_BRIDGE(환경변수 EAGLEEYE_BRIDGE). 두 기계로 가르면
        # 127.0.0.1 이 아니다(S15P21A205-177). 주소를 아는 쪽(morai_io_node 의 sensor_link)은
        # 찾아낸 값을 그대로 넘긴다.
        default_ip, _, default_port = DEFAULT_BRIDGE.partition(':')
        bridge_ip = bridge_ip or default_ip
        bridge_port = str(bridge_port or default_port or '9090')
        try:
            from morai.actor import actor_enum_pb2, actor_network_pb2, actor_set_pb2

            setting = self.actor.GetVehicleNetworkSetting(self.target, timeout=self.timeout)
            kinds = actor_enum_pb2.NetworkItemType
            items = [actor_network_pb2.NetworkItem(type=kinds.NETWORK_ITEM_TYPE_HOST_IP, value=bridge_ip),
                     actor_network_pb2.NetworkItem(type=kinds.NETWORK_ITEM_TYPE_BRIDGE_IP, value=bridge_ip),
                     actor_network_pb2.NetworkItem(type=kinds.NETWORK_ITEM_TYPE_HOST_PORT, value=bridge_port),
                     actor_network_pb2.NetworkItem(type=kinds.NETWORK_ITEM_TYPE_BRIDGE_PORT, value=bridge_port)]
            done = 0
            for connect in (actor_enum_pb2.NetworkConnetType.NETWORK_CONNECT_TYPE_EGO,
                            actor_enum_pb2.NetworkConnetType.NETWORK_CONNECT_TYPE_PUBSUB,
                            actor_enum_pb2.NetworkConnetType.NETWORK_CONNECT_TYPE_SIM):
                self.actor.SetVehicleNetwork(actor_set_pb2.NetworkConfig(
                    actor_info=self.target, enabled=True, comm_type=setting.comm_type, frame_rate=30,
                    protocol_settings=setting,
                    ip_settings=[actor_network_pb2.NetworkIpSetting(connect_type=connect, items=items)]),
                    timeout=self.timeout)
                done += 1
            # **연결만으로는 센서가 발행되지 않는다.** 붙인 뒤 센서 설정 파일을 다시 걸어야
            # 발행이 살아난다(2026-09-16 실측 — 연결 31 소켓인데 수신 0, LoadSensorFile 뒤 즉시 수신).
            self.load_sensor_file()
            self._say(f'센서 브리지 재접속 요청 {done}건 — {bridge_ip}:{bridge_port}'
                      f"{' · 센서 파일 ' + self.sensor_file if self.sensor_file else ''}")
            return True
        except Exception as exc:  # noqa: BLE001
            self._say(f'센서 브리지 재접속 실패 ({type(exc).__name__}: {str(exc)[:80]}) — '
                      'MORAI 에서 Disconnect → Connect 를 눌러야 할 수 있다', warn=True)
            return False

    def load_sensor_file(self):
        """센서 설정 파일을 다시 걸어 **발행만** 되살린다 (S15P21A205-197).

        `connect_network()` 와 달리 제어 입력 경로를 건드리지 않는다. 주소는 맞는데
        센서가 안 올 때 이것만 걸면 주행 중에도 안전하다.

        `sensor_file` 이 비어 있으면 아무것도 하지 않는다 — 이름을 모르는 채 부르면
        시뮬레이터가 센서를 지운다(2026-09-16 실측: 없는 이름에 SUCCESS 를 돌려주고
        센서 0개가 됐다).
        """
        if not self.sensor_file:
            return False
        try:
            from google.protobuf import wrappers_pb2
            from morai.sensor import sensor_pb2_grpc

            sensor = sensor_pb2_grpc.SensorStub(self.channel)
            sensor.LoadSensorFile(wrappers_pb2.StringValue(value=self.sensor_file),
                                  timeout=max(self.timeout, 30.0))
            return True
        except Exception as exc:  # noqa: BLE001
            self._say(f'센서 파일 적용 실패 ({type(exc).__name__}: {str(exc)[:80]})', warn=True)
            return False

    def network_rows(self):
        """지금 차량 네트워크 설정을 `sensor_link.NetRow` 목록으로 읽는다. 읽기만 한다.

        못 읽으면 빈 목록이다 — 판정 쪽에서 "아무것도 하지 않는다" 로 받는다.
        """
        if not self.ok:
            return []
        try:
            from morai.actor import actor_enum_pb2

            setting = self.actor.GetVehicleNetworkSetting(self.target, timeout=self.timeout)
            return sensor_link.rows_from_setting(setting, actor_enum_pb2.NetworkItemType)
        except Exception as exc:  # noqa: BLE001
            self._say(f'네트워크 설정 조회 실패 ({type(exc).__name__}: {str(exc)[:80]})', warn=True)
            return []

    def ensure_sensor_link(self, bridge_ip, bridge_port='9090', sensor_fresh=True,
                           allow_relink=True):
        """센서가 브리지로 오게 만든다 — 사람이 Disconnect → Connect 하던 일 (S15P21A205-197).

        지금 주소를 읽어 **필요한 것만** 건다. 판정 규칙과 근거는 `sensor_link` 모듈에 있다.
        돌려주는 것은 그 판정(`Decision`)이라, 부르는 쪽이 로그 · 상태 표시를 맡는다.

        `allow_relink` 가 False 면 주소를 고쳐야 하는 상황에서도 `SetVehicleNetwork` 를
        부르지 않는다 — **차가 달리는 중에는 부르면 안 되기 때문이다**(제어 입력 경로가
        다시 서면서 스로틀이 먹지 않는다). 그때는 판정만 돌려주고 사람에게 맡긴다.
        """
        decision = sensor_link.decide(self.network_rows(), bridge_ip, bridge_port, sensor_fresh)
        if decision.action == sensor_link.RELINK:
            if not allow_relink:
                return decision
            self.connect_network(bridge_ip=bridge_ip, bridge_port=str(bridge_port))
        elif decision.action == sensor_link.RELOAD:
            self.load_sensor_file()
        return decision

    def observe(self):
        """현재 링크 ID·위치·축거를 돌려준다. 실패하면 None."""
        if not self.ok:
            return None
        try:
            from morai.actor import actor_get_pb2

            r = self.actor.GetAllActorsState(
                actor_get_pb2.GetAllActorsFilter(vehicle=True), timeout=self.timeout)
            state = next((s for s in r.states
                          if s.actor_info.id.value == self.vehicle_id), None)
            if state is None:
                self._say(f"'{self.vehicle_id}' 를 찾을 수 없다", warn=True)
                return None

            vst = state.vehicle_state
            info = {
                'x': state.transform.location.x,
                'y': state.transform.location.y,
                'yaw_deg': state.transform.rotation.z,
                'link_id': (vst.current_link_info.id.value
                            if vst.HasField('current_link_info') else ''),
                }
            try:
                spec = self.actor.GetVehicleSpec(self.target, timeout=self.timeout)
                info['wheelbase'] = spec.wheel_base
                info['length'] = spec.length
                info['max_steering'] = spec.max_steering_angle
            except Exception:  # noqa: BLE001 — 스펙은 없으면 기본값을 쓴다
                pass
            return info
        except Exception as exc:  # noqa: BLE001
            self._say(f'상태 조회 실패 ({type(exc).__name__})', warn=True)
            return None

    def drive(self, throttle=0.0, brake=0.0, steer_rad=0.0, timeout=0.3, quiet=False):
        """gRPC 제어 경로 — ControlVehicle.

        **steer 는 조향각 rad 이고 좌측이 + 다.** ROS 2 `front_steer`(-1~1 정규화,
        부호 반대)와 규약이 다르다. tools/morai-grpc-tester 가 같은 차량(GV70 ·
        축거 2.845 m · 최대조향 35.58°)을 몰 때 쓰는 값이다(simlib.pure_pursuit ·
        scenarios/README.md 「주행 제어」). 예전에는 ROS 2 규약 값을 그대로 넘겨
        부호가 뒤집힌 정규화값이 나갔다(2026-09-13 발견).

        자르지 않는다. 최대조향각 클램프는 driver.execute 가 한다.

        **한 번 보낸 명령은 잠깐만 반영된다.** morai_io_node 는 command_pump.CommandPump
        로 80 Hz 반복 호출한다(주기별 실측표는 그 모듈). quiet 는 그때 쓴다 — 실패마다
        경고를 찍으면 로그가 넘치므로 펌프가 실패 수를 센다.

        **제어 모드가 AUTO_MODE(3) 일 때만 먹는다.** 2026-09-13 K-City 직선에서
        같은 자리 · 3초씩 20 Hz 로 보내 잰 값이다. KEYBOARD 는 명령 없음과 구분되지 않는다.

            명령            AUTO_MODE              KEYBOARD
            없음(기어 D)     1.4 m · 2.2 km/h       1.6 m · 2.4 km/h
            throttle 1.0    7.3 m · 16.0 km/h      2.4 m · 3.3 km/h
            brake 1.0       12 km/h → 0            4.4 km/h 로 계속 굴러감
            steer +0.6      heading +2.5°(좌)      +0.0°

        tools/morai-grpc-tester 문서는 AUTO_MODE 에서 무시된다고 적었다. 그쪽은
        스크립트가 스폰한 차량이고, 이 Ego 는 차량 네트워크가 ROS 로 등록돼 있다
        (GetVehicleNetworkSetting) — 조건이 다르다.
        """
        if not self.ok:
            return False
        try:
            from morai.actor import actor_control_pb2, actor_enum_pb2

            self.actor.ControlVehicle(actor_control_pb2.VehicleCtrlCmd(
                actor_info=self.target,
                long_cmd_type=actor_enum_pb2.LongCmdType.LONG_CMD_TYPE_THROTTLE,
                throttle=float(max(0.0, min(1.0, throttle))),
                brake=float(max(0.0, min(1.0, brake))),
                steer=float(steer_rad)),
                # 기동·종료용 self.timeout(3 초)을 쓰면 안 된다. 이 호출은 주기적으로
                # 계속 불린다. 시뮬 gRPC 가 부하로 느려지면 호출 하나가 3 초를 통째로
                # 막는다(2026-09-13 실측 — 10 Hz 틱 안에서 부를 때 상태 줄 간격이
                # 1 s → 3 s 로 벌어진 뒤 타임아웃). 한 번을 놓치는 편이 낫다.
                timeout=timeout)
            return True
        except Exception as exc:  # noqa: BLE001
            if not quiet:
                self._say(f'제어 송신 실패 ({type(exc).__name__})', warn=True)
            return False

    def turn_signal(self, signal, timeout=0.3, quiet=False):
        """방향지시등 — gRPC SetVehicleTailLight.

        signal 은 VehicleTurnSignal 번호다 — 0 소등 · 1 좌 · 2 우 · 3 비상(ALL). eagleeye_msgs
        ControlCmd.turn_signal 과 번호가 같아 그대로 넘긴다. morai_io_node 가 값이 바뀔 때 부른다.

        timeout 을 짧게 둔다. 부르는 쪽이 ROS 콜백이라 시뮬이 응답하지 않으면 그만큼 명령 수신이 막힌다.
        quiet 는 그 콜백에서 쓴다 — 실패는 노드가 세어 상태 줄에 싣는다.
        """
        if not self.ok:
            return False
        try:
            from morai.actor import actor_set_pb2

            self.actor.SetVehicleTailLight(
                actor_set_pb2.VehicleTailLight(actor_info=self.target, signal=int(signal)),
                timeout=timeout)
            return True
        except Exception as exc:  # noqa: BLE001
            if not quiet:
                self._say(f'방향지시등 송신 실패 ({type(exc).__name__})', warn=True)
            return False

    def intersection_lights(self, intersection_id, timeout=0.2):
        """교차로 제어기 하나의 신호 상태 — Infrastructure/GetIntersectionTLInfo → [(신호 id, 색 비트)]. 실패면 None.

        제어기 id 는 MGeo intersection_controller_set.json 의 idx(IntTL1 …), 신호 id 는 traffic_light_set.json 의
        idx 와 같다(2026-09-14 실측 — K-City IntTL1 → 신호 3개 · 7.7 ms). 색은 TrafficLightColor 비트 그대로다.
        읽기만 한다(Set* 호출 없음).

        timeout 을 짧게 둔다. 조회 스레드가 제어기를 차례로 부르므로 하나가 막히면 한 바퀴가 통째로 늦다.
        실패는 부르는 쪽(TrafficLightPoller)이 센다.
        """
        if not self.ok:
            return None
        try:
            from morai.common import object_identifier_pb2

            r = self.infra.GetIntersectionTLInfo(
                object_identifier_pb2.ObjectIdentifier(value=str(intersection_id)), timeout=timeout)
            return [(light.id.value, int(light.color)) for light in r.traffic_lights]
        except Exception:  # noqa: BLE001 — 실패는 조회기가 센다
            return None

    def traffic_light(self, light_id, timeout=0.2):
        """신호 하나의 상태 — Infrastructure/GetTrafficLightInfo(신호 id) → 색 비트. 실패하거나 모르는 신호면 None.

        교차로 제어기 응답에 없는 차량 신호를 읽는다(TrafficLightPoller). 신호 id 는 MGeo traffic_light_set.json 의
        idx 와 같다 — 로컬 MGeo 의 IntTL8 에 묶인 C119BS010040 · 046 · 047 이 id 로는 답했다(2026-09-15 실측).
        돌려받은 id 가 다르면 모르는 신호로 본다. 읽기만 한다.
        """
        if not self.ok:
            return None
        try:
            from morai.infrastructure import traffic_light_pb2

            r = self.infra.GetTrafficLightInfo(
                traffic_light_pb2.GetTrafficLightInfoParam(type=GET_TL_INFO_BY_TL_ID, value=str(light_id)),
                timeout=timeout)
            return int(r.color) if r.id.value == str(light_id) else None
        except Exception:  # noqa: BLE001 — 실패는 조회기가 센다
            return None

    def place(self, x, y, z, yaw_deg):
        """차량을 지정 위치로 옮긴다 (Actor/SetTransform).

        주행을 시작하려면 차가 경로 위에 있어야 한다. 경로 밖에서 띄우면
        기동 즉시 판단 노드가 이탈 ABORT 를 건다(임계 6 m). 사람이 SIM UI 에서 맞추는
        대신 여기서 옮긴다.

        z 를 이전 위치 값 그대로 두면 지형과 안 맞아 차가 떨어지거나 파묻힌다.
        부르는 쪽이 MGeo 링크 고도에서 구해 넘긴다.

        **옮긴 뒤 기어 P 로 세워 둔다.** 옮기기 전 기어가 P 였는데도 옮긴 뒤
        차가 굴러갔다 — 제어 노드가 붙기까지 83 m 를 가 경로에서 4.2 m 벗어났고,
        복귀 조향 중 턱에 걸려 섰다(2026-09-13). 기어 D 는 morai_io_node 가 뜰 때
        prepare() 로 건다 — 옮기는 것은 그 노드를 띄우기 전이다.
        """
        if not self.ok and not self.connect():
            return False
        try:
            from morai.actor import actor_set_pb2
            from morai.common import type_pb2
        except ImportError as exc:
            self._say(f'gRPC 모듈 없음 ({exc})', warn=True)
            return False

        try:
            req = actor_set_pb2.SetTransformParam(
                actor_info=self.target,
                transform=type_pb2.Transform(
                    location=type_pb2.Vector3(x=float(x), y=float(y), z=float(z)),
                    rotation=type_pb2.Vector3(x=0.0, y=0.0, z=float(yaw_deg))))
            self.actor.SetTransform(req, timeout=self.timeout)
            self.actor.SetVehicleGear(
                actor_set_pb2.VehicleGear(actor_info=self.target, gear=GEAR_P),
                timeout=self.timeout)
            self._say(f'차량 배치 ({x:.2f}, {y:.2f}, {z:.2f}) heading {yaw_deg:.1f}° · 기어 P')
            return True
        except Exception as exc:  # noqa: BLE001
            self._say(f'차량 배치 실패 ({type(exc).__name__}: {exc})', warn=True)
            return False

    def ground_truth(self, timeout=0.2):
        """시뮬레이터 참값 pose → (x, y, yaw_rad, speed_mps). 실패하면 None.

        검증용이다. 제어 입력에 쓰지 않는다(완료 조건 — 참값 미사용).

        ROS 2 `/ego_vehicle_status` 는 Simulator Network 를 ROS2 로 연결해야
        나온다. gRPC 로 제어하는 동안에는 그 채널이 닫혀 있어(2026-09-13 실측
        발행자 0) 기록기가 참값을 여기서 직접 읽는다. GetActorState 한 번이
        실측 1.2 ms 라 20 Hz 표본에 충분하다.

        timeout 을 짧게 둔다. 부르는 쪽이 ROS 타이머 콜백이라, 시뮬이 응답하지
        않으면 기본값(3 초)만큼 실행기가 통째로 멈춘다.

        속력은 `velocity` 의 크기만 쓴다. **단위는 km/h 다** — m/s 가 아니다.
        tools/morai-grpc-tester 가 주행 기록의 총이동거리 ÷ 총시간으로 잰
        값이다(14건 비율 3.59~3.61, scenarios/README.md 「속도 단위」).
        """
        if not self.ok and not self.connect():
            return None
        try:
            import math

            r = self.actor.GetActorState(self.target, timeout=timeout)
            loc = r.transform.location
            v = r.velocity
            return (loc.x, loc.y, math.radians(r.transform.rotation.z),
                    math.hypot(v.x, v.y) / 3.6)
        except Exception:  # noqa: BLE001 — 표본 하나 빠지는 것으로 끝낸다
            return None

    def release(self):
        """제어권 반납. 기어 P 로 두어 차가 굴러가지 않게 한다."""
        if not self.ok:
            return
        try:
            from morai.actor import actor_set_pb2

            self.actor.SetVehicleGear(
                actor_set_pb2.VehicleGear(actor_info=self.target, gear=GEAR_P),
                timeout=self.timeout)
            self.actor.SetVehicleControlMode(
                actor_set_pb2.VehicleControlModeParam(
                    actor_info=self.target, mode=MODE_KEYBOARD),
                timeout=self.timeout)
            self._say('제어권 반납 — 기어 P · KEYBOARD')
        except Exception as exc:  # noqa: BLE001
            self._say(f'제어권 반납 실패 ({type(exc).__name__})', warn=True)
        finally:
            try:
                self.channel.close()
            except Exception:  # noqa: BLE001
                pass
