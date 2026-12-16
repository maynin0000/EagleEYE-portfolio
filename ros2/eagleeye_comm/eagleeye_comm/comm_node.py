# -*- coding: utf-8 -*-
"""관제 연동 노드 — 백엔드와의 연결을 여기 가둔다. ROS 2 진입점 (S15P21A205-199).

  구독  /decision/state     eagleeye_msgs/PatrolState   ← eagleeye_decision  10 Hz
        /perception/pose    nav_msgs/Odometry           ← eagleeye_perception 20 Hz
  발행  /comm/command       std_msgs/String (JSON)      → eagleeye_decision  이벤트성
  밖으로 Socket.IO /ws/vehicle — heartbeat · telemetry · status_changed · target.risk_updated
  밖에서 command.request → /comm/command

**`morai_io` 가 MORAI 를 가두듯 이 노드가 백엔드를 가둔다**(명세 05 `eagleeye_comm` · 09 §3.9).
Socket.IO · HTTP · 토큰 · SQLite 를 아는 곳은 이 패키지뿐이고, 판단 노드는 `/comm/command` 의
JSON 만 안다. 계약이 바뀌면 여기만 고친다.

**관제가 죽어도 주행은 계속된다.** 연결 실패 · 끊김 · `python-socketio` 없음 중 무엇이든
노드는 뜨고, 보낼 것을 버리며, 주행 노드에는 아무것도 하지 않는다. 반대로 이 노드가 없으면
관제 화면만 비고 순찰은 돈다 — 판단 노드는 `/comm/command` 가 없어도 자동 순찰한다.

**우리가 정해서 채운 값**(상태 매핑 · `risk_level` 경계 · 좌표계)은 `payload.py` 모듈 설명과
패키지 README 에 표로 있다. 백엔드가 같은 자리를 다르게 채우기 시작하면 거기부터 본다.

카메라 ID 토픽이 오면 영상·센서 위치가 매칭된 여러 차량의 속도와 위험도를 전달한다.
관제 전용 모드는 명시적으로 켜며, 기존 자율주행 명령·사건 보고 경로를 유지한다.

`demo_monitor.enabled` 면 `/scenario/demo_monitor`(시나리오 노드의 관제 표시 모의 AI)로 주변 차량 정보를 채우고,
판단 REPORT 사건을 모의 AI 확정 단계까지 들고 있다가 올린다(`demo_monitor.py`). 주행 노드에는 닿지 않는다.
"""

import os
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String

from eagleeye_common import dds_env, odometry, suspect_fix
from eagleeye_msgs.msg import PatrolState, SuspectEvent

from . import anomaly_event, command_result, demo_monitor, payload
from .channel import VehicleChannel
from .command_log import CommandLog
from .rest import BackendRest
from .monitoring_patrol import MonitoringPatrol
from .camera_targets import parse_camera_targets
from .risk_matching import associate_camera_states, parse_camera_frame, parse_risk_scores
from .risk_matching import direct_camera_states
from .last_target_values import LastTargetValues

TOPIC_STATE = '/decision/state'
TOPIC_POSE = '/perception/pose'
TOPIC_CAMERA_TARGETS = '/perception/camera_targets'
TOPIC_RISK_SCORES = '/decision/risk_scores'
TOPIC_COMMAND = '/comm/command'
# 판단 노드가 내는 관제 사건(SuspectEvent). REPORT 만 REST 로 올린다 — 관제 API 는 확정 사건만 받는다.
TOPIC_EVENT = '/decision/event'

# 판단 노드 /decision/state 발행 프로파일과 같게(RELIABLE · TRANSIENT_LOCAL · 10) — 늦게 떠도
# 마지막 상태를 바로 받는다.
QOS_STATE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
# 판단 노드가 /comm/command 를 받는 프로파일. 이벤트성이라 쌓아 두고 늦게 뜬 쪽에도 준다.
QOS_COMMAND = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
# 시나리오 노드의 모의 AI 발행 프로파일(RELIABLE · VOLATILE · 10 — 추적 힌트와 같다). 지난 주행의 프레임을 받지 않는다.
QOS_DEMO = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)

# 상태 줄 간격(초).
REPORT_SEC = 5.0

# 이 시간(초) 넘게 판단 상태가 없으면 순찰 전(IDLE)로 본다 — 판단 노드가 죽었거나 아직 안 떴다.
STATE_STALE_SEC = 3.0
CAMERA_STALE_SEC = 2.0


class CommNode(Node):

    def __init__(self):
        super().__init__('comm_node')

        self.declare_parameter('vehicle_code', 'PV_001')
        self.declare_parameter('backend.url', 'http://127.0.0.1:3000')
        # **토큰을 yaml 에 적지 않는다.** 환경변수 EAGLEEYE_INTERNAL_TOKEN 이 먼저다 —
        # 내부 토큰이 리포에 커밋되면 관제 명령을 아무나 넣을 수 있다.
        self.declare_parameter('backend.token', '')
        self.declare_parameter('backend.enabled', True)
        self.declare_parameter('patrol.monitoring_only', False)
        self.declare_parameter('patrol.state_path', os.path.expanduser('~/.local/state/eagleeye/monitoring-patrol.sqlite3'))
        self.declare_parameter('heartbeat.sec', 2.0)      # 목 구현과 같은 주기
        self.declare_parameter('telemetry.hz', 5.0)       # 명세 14 §9.1
        self.declare_parameter('command_log.path',
                               os.path.expanduser('~/.local/state/eagleeye/commands.sqlite3'))
        # **MORAI 가 살아 있을 때만 heartbeat 를 보낸다** (백엔드 요구 §3). 노드가 떠 있다는
        # 이유만으로 보내면 시뮬레이터가 꺼져 있어도 관제에 ONLINE 으로 보인다.
        # 우리 구조에서는 `/ground_truth/ego` 가 안 나오므로(MORAI ROS 2 자차 상태 미수신)
        # **인지 pose 수신**을 살아 있음의 근거로 쓴다 — 센서가 흐른다는 뜻이다.
        self.declare_parameter('morai_status_timeout_sec', 3.0)
        # **관제 표시 모의 AI**(demo_monitor.py) — 켜면 주변 차량 정보를 시나리오 노드의 참값 프레임으로 채우고, 판단 REPORT
        # 사건을 모의 AI 확정 단계까지 들고 있다가 올린다. 시연에서 카메라 ID · TCN 점수가 안 설 때만 켠다.
        self.declare_parameter('demo_monitor.enabled', False)

        self.vehicle_code = str(self.get_parameter('vehicle_code').value)
        token = (os.environ.get('EAGLEEYE_INTERNAL_TOKEN')
                 or str(self.get_parameter('backend.token').value)).strip()
        url = str(self.get_parameter('backend.url').value).strip()

        self.state = None                   # 마지막 PatrolState (없으면 IDLE)
        self.state_at = None
        self.pose = None
        self.camera_targets = []
        self.camera_targets_at = None
        self.camera_boxes = []
        self.camera_raw = '{}'
        self.last_target_values = LastTargetValues()
        self.risk_scores = []
        self.risk_scores_at = None
        self.command_at = None              # 마지막으로 명령을 받은 시각 — 전이 이유 판정에 쓴다
        self.sent_status = None             # 마지막으로 백엔드에 알린 operating_status
        self.forwarded = 0
        self.skipped = 0                    # 멱등으로 걸러낸 재전송 수
        self.pose_at = None                 # 마지막 인지 pose 도착 시각 — MORAI 살아 있음의 근거
        self.morai_up = False               # 지금 살아 있다고 본 상태인가(전이 때만 로그)
        self.morai_timeout = float(self.get_parameter('morai_status_timeout_sec').value)
        self.watch = command_result.CommandWatch()
        # 트랙별 1 s 위험도 이력 — 사건 evidence.timeline 은 길이 · 인덱스 · 마지막 값이 다 맞아야
        # 백엔드가 받는다(anomaly_event 모듈 설명). 판단은 순간 위험도만 내므로 여기서 모은다.
        self.scores = {}                    # 트랙 번호 → ScoreBuffer
        self.event_sent = set()             # 이미 올린 event_id — 같은 사건을 두 번 올리지 않는다
        self.observe_at = {}                # 트랙 번호 → 관찰을 시작한 ISO 시각
        self.open_event = anomaly_event.OpenEvent()     # 등록한 사건 — 대상을 놓으면 event_id 로 닫는다

        self._io_group = MutuallyExclusiveCallbackGroup()
        self._report_group = MutuallyExclusiveCallbackGroup()
        self._result_group = MutuallyExclusiveCallbackGroup()
        self.monitoring_patrol = None
        if bool(self.get_parameter('patrol.monitoring_only').value):
            self.monitoring_patrol = MonitoringPatrol(
                str(self.get_parameter('patrol.state_path').value), url, token)
            self.get_logger().info('관제 모니터링 모드 — 시작·종료 버튼으로 세션 관리 (차량 제어 없음)')

        # yaml · 런치 인자로 온 `~` 는 CommandLog 가 푼다(거기 주석 참고).
        self.log = CommandLog(str(self.get_parameter('command_log.path').value),
                              logger=self.get_logger())
        # **재기동 전에 결과를 못 남긴 명령은 다시 지켜본다**(2026-09-23). 그 전에는 로그만 찍고 버려서
        # 백엔드에 PENDING 으로 영영 남았다 — 관제 화면에서 그 명령이 끝나지 않은 것으로 보인다.
        # 노드가 죽은 사이 상태가 이미 바뀌었을 수 있으므로, 첫 /decision/state 를 보고 기대 상태면
        # 그 자리에서 COMPLETED 가 나간다(CommandWatch.on_status). 아니면 제한 시간 뒤 FAILED 다.
        self._resume = self.log.pending()
        if self._resume:
            self.get_logger().info(
                f'결과를 못 남긴 명령 {len(self._resume)}건 — 다시 지켜본다: ' +
                ' · '.join(f'{p.command_type}({p.command_id[:8]})' for p in self._resume[:3]))

        self.command_pub = self.create_publisher(String, TOPIC_COMMAND, QOS_COMMAND)
        self.create_subscription(PatrolState, TOPIC_STATE, self.on_state, QOS_STATE,
                                 callback_group=self._io_group)
        # 관제 사건 — 판단의 REPORT 한 건을 REST 로 올린다. 그것이 관제 화면의 사건 카드가 된다.
        self.create_subscription(SuspectEvent, TOPIC_EVENT, self.on_event, QOS_STATE,
                                 callback_group=self._io_group)
        self.create_subscription(Odometry, TOPIC_POSE, self.on_pose, qos_profile_sensor_data,
                                 callback_group=self._io_group)

        self.create_subscription(String, TOPIC_CAMERA_TARGETS, self.on_camera_targets,
                                 qos_profile_sensor_data, callback_group=self._io_group)
        self.create_subscription(String, TOPIC_RISK_SCORES, self.on_risk_scores,
                                 qos_profile_sensor_data, callback_group=self._io_group)
        self.demo = None
        if bool(self.get_parameter('demo_monitor.enabled').value):
            self.demo = demo_monitor.DemoLink(suspect_fix.TRUTH_ID)
            self.create_subscription(String, demo_monitor.TOPIC, self.on_demo_monitor, QOS_DEMO,
                                     callback_group=self._io_group)
            self.get_logger().warn(
                '관제 표시 모의 AI 켜짐 — 주변 차량 정보는 시나리오 참값 프레임으로, 이상 사건은 모의 AI 확정 때 올린다 '
                f'({demo_monitor.TOPIC})')

        self.channel = None
        if bool(self.get_parameter('backend.enabled').value):
            if not token:
                # 토큰 없이 붙으면 백엔드가 handshake 에서 끊는다. 증상이 '연결 실패' 뿐이라
                # 먼저 말해 준다.
                self.get_logger().warn(
                    '내부 토큰이 비었다 — EAGLEEYE_INTERNAL_TOKEN 환경변수를 주거나 '
                    'backend.token 파라미터로 넘길 것')
            self.channel = VehicleChannel(url, token, on_command=self.on_backend_command,
                                          logger=self.get_logger())
            self.channel.start()
            # 명령 결과는 Socket.IO 가 아니라 REST 로 보낸다 — 잃으면 안 되는 값이다(명세 14 §8).
            self.rest = BackendRest(url, token, logger=self.get_logger())
            if not self.rest.available:
                self.get_logger().warn(
                    '[Gateway] requests 가 없어 명령 결과를 보고하지 못한다 (pip3 install requests)')
        else:
            self.rest = None
            self.get_logger().info('[Gateway] backend.enabled=false — 관제로 아무것도 보내지 않는다')

        self.create_timer(float(self.get_parameter('heartbeat.sec').value), self.on_heartbeat,
                          callback_group=self._report_group)
        self.create_timer(1.0 / max(0.1, float(self.get_parameter('telemetry.hz').value)),
                          self.on_telemetry, callback_group=self._report_group)
        self.create_timer(REPORT_SEC, self.on_report, callback_group=self._report_group)
        if self.monitoring_patrol is not None and self.channel is not None:
            self.create_timer(0.5, self.on_command_result, callback_group=self._result_group)
        self.get_logger().info(
            f"[Gateway] vehicle_code={self.vehicle_code} · {url}"
            f"{' (socketio 없음)' if self.channel is not None and not self.channel.available else ''}")

    # ── ROS 입력 ────────────────────────────────────────────
    def on_state(self, msg):
        """판단 상태. 바뀐 순간에만 status_changed 를 낸다 — telemetry 는 따로 계속 나간다."""
        if self.monitoring_patrol is not None:
            return
        self._resume_watch()
        before = None if self.state is None else int(self.state.state)
        self.state = msg
        self.state_at = time.monotonic()
        after = int(msg.state)
        status = payload.operating_status(after, msg.hold_reason)
        # **명령 확인은 상태가 그대로여도 한다.** 이미 기대 상태면 그 자리에서 성공이다
        # (예: 순찰 중에 START_PATROL) — `command_result` 가 그렇게 적어 두었는데 여기서
        # status_changed 와 한 묶음이라 아래 return 에 걸려 영영 확인되지 않았다.
        # 2026-09-21 실측 — 이미 PATROLLING 인데 START_PATROL 을 받아 30 s 뒤
        # STATE_NOT_CONFIRMED 로 실패 보고했다.
        self._note_score(msg)
        for done in self.watch.on_status(status, time.monotonic()):
            self._report(done)
        if status != self.sent_status and self._connected():
            # **끊겨 있으면 보낸 것으로 치지 않는다** — 그 전에는 버리고도 sent_status 를 바꿔, TARGET_LOST 같은
            # 전이가 끝내 백엔드에 가지 않았다. 다음 상태(10 Hz)에서 다시 보낸다.
            since = None if self.command_at is None else (time.monotonic() - self.command_at)
            reason = payload.change_reason(before, after, since, msg.hold_reason)
            self._send(payload.status_changed(self.vehicle_code, after, self._label(msg.target_id), reason,
                                              hold_reason=msg.hold_reason))
            self.sent_status = status
            self.get_logger().info(f'[Gateway] 상태 {status} ({reason})')
        # 닫기 대기는 상태가 그대로여도 내보낸다 — 대상을 놓은 순간 끊겨 있었거나, 관찰 · 보고 중에 놓아
        # 상태가 PATROLLING 그대로인 경우다(anomaly_event.OpenEvent).
        self._flush_closes()

    def on_camera_targets(self, msg):
        try:
            entries = parse_camera_targets(msg.data)
        except (ValueError, TypeError) as error:
            self.get_logger().warn(f'카메라 차량 ID 메시지 무시: {error}')
            return
        self.camera_targets = entries
        self.camera_raw = msg.data
        try:
            self.camera_boxes = parse_camera_frame(msg.data)
        except (ValueError, TypeError):
            self.camera_boxes = []
        self.camera_targets_at = time.monotonic()


    def on_risk_scores(self, msg):
        try:
            self.risk_scores = parse_risk_scores(msg.data)
        except (ValueError, TypeError):
            self.get_logger().warn('위험도 메시지 형식 오류')
            return
        self.risk_scores_at = time.monotonic()

    def on_demo_monitor(self, msg):
        """관제 표시 모의 AI 프레임(5 Hz). 확정 단계면 들고 있던 사건을 올린다."""
        try:
            self.demo.receive(msg.data, time.monotonic())
        except demo_monitor.FrameError as error:
            self.get_logger().warn(f'모의 AI 프레임 무시: {error}', throttle_duration_sec=10.0)
            return
        self._post_demo_event()

    def _label(self, target_id):
        """판단 대상 번호 → 관제로 보낼 대상. 모의 AI 가 켜져 있으면 참값 대상을 SUSPECT 의 TRACK 번호로 바꾼다."""
        return target_id if self.demo is None else self.demo.label_for(target_id)

    def _post_demo_event(self):
        """모의 AI 가 확정했으면 사건을 올린다 — 판단 REPORT 의 event_id 로. 실패하면 RETRY_SEC 뒤 다음 프레임에서 다시."""
        due = self.demo.due(time.monotonic())
        if due is None:
            return
        if self.rest is None or not self.rest.available:
            self.get_logger().warn('모의 AI 확정 — 사건을 올릴 REST 가 없다. 관제 화면에 안 뜬다',
                                   throttle_duration_sec=30.0)
            return
        body = self.demo.body(self.vehicle_code, due)
        okay = self.rest.post(anomaly_event.PATH, body)
        event_id = due['event_id']
        detail = f" — 대상 {body['track_id']} · 점수 {body['confirmed_score']:.1f} · 근거 {'·'.join(due['codes'])}"
        if okay:
            self.demo.mark_posted(due)
            self.event_sent.add(event_id)
            self.open_event.registered(event_id, due['track_id'])
            self.get_logger().info(
                f"[Gateway] 모의 AI 확정 — 사건 등록 {event_id[:8]}{detail}"
                f"{'' if due['from_report'] else ' (판단 REPORT 없이 — 새 사건 번호)'}")
        elif 'NO_ACTIVE_SESSION' in (self.rest.last_error or ''):
            self.get_logger().warn(
                f'[Gateway] 모의 AI 확정 사건 {event_id[:8]} 를 못 올렸다{detail} — **관제에서 순찰을 시작해야** 등록된다. '
                f'{demo_monitor.RETRY_SEC:.0f} s 뒤 다시', throttle_duration_sec=30.0)
        else:
            self.get_logger().warn(f'[Gateway] 모의 AI 확정 사건 등록 실패 {event_id[:8]}{detail} — {self.rest.last_error}')

    # ── 백엔드 입력 ─────────────────────────────────────────

    def on_command_result(self):
        result = self.monitoring_patrol.flush_one()
        if result is None:
            return
        if result['delivered']:
            self.get_logger().info(f"관제 세션 {result['kind']} 결과 {result['result']} 보고 완료")
            if result['changed']:
                self._send(payload.status_changed(self.vehicle_code, self._state_code(), 0, 'COMMAND'))
        else:
            action = '거절됨' if result['terminal'] else '재시도 예정'
            self.get_logger().warn(f"관제 명령 결과 HTTP {result['http_status']} — {action} {result['detail']}")


    def _state_code(self):
        if self.monitoring_patrol is not None:
            return payload.STATE_PATROL if self.monitoring_patrol.session_id else None
        state = self._fresh_state()
        return None if state is None else int(state.state)


    def on_pose(self, msg):
        self.pose = odometry.planar_pose(msg)
        self.pose_at = time.monotonic()

    # ── 백엔드 입력 ─────────────────────────────────────────
    def _note_score(self, msg):
        """대상 위험도를 1 s 단위로 쌓는다 — 사건 evidence.timeline 이 된다.

        대상이 없으면(track_id 0) 쌓지 않는다. 관찰을 처음 본 시각도 적어 둔다
        (백엔드 summary.observation_started_at).
        """
        number = int(msg.target_id)
        if number <= 0:
            return
        buf = self.scores.get(number)
        if buf is None:
            buf = self.scores[number] = anomaly_event.ScoreBuffer()
            self.observe_at[number] = payload.now_iso()
            if len(self.scores) > 16:       # 오래된 것부터 버린다 — 한 번에 쫓는 차는 한 대다
                for old in list(self.scores)[:-8]:
                    self.scores.pop(old, None)
                    self.observe_at.pop(old, None)
        buf.add(time.monotonic(), float(msg.risk_score))

    def on_event(self, msg):
        """관제 사건 — **REPORT 한 건만** REST 로 올린다. 관제 API 는 확정 사건만 받는다.

        UPDATE(1 s 마다) · HANDOVER 는 올리지 않는다 — 백엔드에 그 자리가 없다. ABORT 는 등록한 사건을 닫는 데
        쓴다(`_flush_closes`). 같은 event_id 가 다시 와도 한 번만 올린다(판단이 같은 대상을 다시 보고하면 같은
        번호를 쓴다).
        """
        if self.demo is not None and self._hold_demo_event(msg):
            return
        if int(msg.event_type) == SuspectEvent.EVENT_ABORT:
            if self.open_event.released(str(msg.event_id or ''), int(msg.track_id)):
                self._flush_closes()
            return
        if int(msg.event_type) != SuspectEvent.EVENT_REPORT:
            return
        event_id = str(msg.event_id or '')
        if not event_id or event_id in self.event_sent:
            return
        if self.rest is None or not self.rest.available:
            self.get_logger().warn(f'사건 {event_id[:8]} 를 올릴 REST 가 없다 — 관제 화면에 안 뜬다')
            return
        number = int(msg.track_id)
        buf = self.scores.get(number) or anomaly_event.ScoreBuffer()
        body = anomaly_event.body(
            self.vehicle_code, event_id, number, float(msg.risk_score), buf,
            codes=list(msg.evidence_codes), started_at=self.observe_at.get(number))
        if body is None:
            return                          # 대상 번호가 없다 — 올릴 사건이 아니다
        okay = self.rest.post(anomaly_event.PATH, body)
        if okay:
            # **성공한 것만 기억한다**(2026-09-23). 실패한 사건까지 넣어 두면 다음 REPORT 때 다시
            # 올릴 기회가 없다 — 관제에서 순찰을 늦게 시작하면 그 주행의 사건이 영영 안 뜬다.
            self.event_sent.add(event_id)
            if len(self.event_sent) > 64:
                self.event_sent = set(list(self.event_sent)[-32:])
            self.open_event.registered(event_id, number)
        detail = f" — 대상 {body['track_id']} · 위험도 {body['confirmed_score']:.1f}"
        if okay:
            self.get_logger().info(
                f"[Gateway] 사건 등록 {event_id[:8]}{detail} · 근거 {'·'.join(msg.evidence_codes) or '-'}")
        elif 'NO_ACTIVE_SESSION' in (self.rest.last_error or ''):
            # 우리 잘못이 아니다 — 백엔드는 사건을 진행 중인 순찰 세션에 단다.
            self.get_logger().warn(
                f'[Gateway] 사건 {event_id[:8]} 를 못 올렸다{detail} — '
                '**관제에서 순찰을 시작해야** 사건이 등록된다. 다음 보고 때 다시 시도한다',
                throttle_duration_sec=30.0)
        else:
            self.get_logger().warn(
                f'[Gateway] 사건 등록 실패 {event_id[:8]}{detail} — {self.rest.last_error}')

    def _hold_demo_event(self, msg):
        """모의 AI 가 켜졌을 때 판단 사건을 가로챈다. 여기서 끝났으면 True — 아니면 평소 길(on_event)로 간다.

        REPORT 는 올리지 않고 들고 있는다 — 판단은 시연 힌트(1차 구간 끝, 의심)에 REPORT 를 내지만 관제 알림은 확정(2차
        구간 끝)에 떠야 한다. 확정 전에 대상을 놓으면(ABORT) 들고 있던 것을 버린다. 올린 사건의 ABORT 는 평소처럼 닫는다.
        """
        event_id = str(msg.event_id or '')
        kind = int(msg.event_type)
        if kind == SuspectEvent.EVENT_ABORT:
            if self.demo.drop_report(event_id):
                self.get_logger().info(f'[Gateway] 사건 {event_id[:8]} — 모의 AI 확정 전에 대상을 놓았다. 관제에 올린 것이 없다')
                return True
            return False
        if kind != SuspectEvent.EVENT_REPORT:
            return False
        if not event_id or event_id in self.event_sent:
            return True
        number = int(msg.track_id)
        if self.demo.hold_report(event_id, number, list(msg.evidence_codes), self.observe_at.get(number)):
            self.get_logger().info(
                f'[Gateway] 사건 {event_id[:8]} 보류 — 모의 AI 가 확정하면 올린다 (대상 {self._label(number)})')
        self._post_demo_event()
        return True

    def _connected(self):
        """백엔드로 보낼 수 있는가. 관제 연동을 끈 노드(channel 없음)는 보낸 것으로 친다 — 보낼 곳이 없다."""
        return self.channel is None or self.channel.connected

    def _flush_closes(self):
        """닫기 대기(판단이 놓은 사건)를 내보낸다 — 연결돼 있고 추적 중이 아닐 때만. 보낸 것은 대기에서 뺀다.

        지금 상태 그대로 reason TARGET_LOST 에 event_id 를 실어 보낸다. 백엔드는 그 번호가 열려 있으면 닫고, 아니면
        아무 일도 하지 않는다. **등록을 모르는 번호**(comm 재기동 · 등록 응답 시간 초과)면 트랙 번호로 한 번 더 보낸다 —
        같은 차의 옛 사건이 남아 있으면 그것이 닫혀 다음 등록이 DUPLICATE_OPEN_EVENT 로 막히지 않는다.
        토픽 사이 도착 순서는 보장되지 않아서(ABORT 사건이 상태보다 먼저 올 수 있다) 추적으로 보이면 기다린다.
        """
        if self.state is None or not self.open_event.pending or not self._connected():
            return
        state, hold = int(self.state.state), self.state.hold_reason
        status = payload.operating_status(state, hold)
        for event_id, track, known in self.open_event.due(status):
            track = self._label(track)
            self._send(payload.status_changed(self.vehicle_code, state, track, payload.REASON_TARGET_LOST,
                                              event_id=event_id, hold_reason=hold))
            if not known and track:
                self._send(payload.status_changed(self.vehicle_code, state, track, payload.REASON_TARGET_LOST,
                                                  hold_reason=hold))
            self.open_event.done(event_id)
            self.get_logger().info(
                f"[Gateway] 사건 {event_id[:8]} 닫음 요청 — 대상을 놓았다 (상태 {status}"
                f"{'' if known else ' · 등록을 모르는 번호라 트랙 번호로도'})")

    def _resume_watch(self):
        """재기동 전에 결과를 못 남긴 명령을 다시 지켜보기 시작한다 — 첫 상태가 올 때 한 번만.

        기동하자마자 걸면 아직 `/decision/state` 가 없어 제한 시간만 흘러간다. 첫 상태가 온 뒤에
        걸어야 그 상태로 바로 판정된다(이미 기대 상태면 그 자리에서 COMPLETED).
        """
        if not self._resume:
            return
        now = time.monotonic()
        for seen in self._resume:
            rejected = self.watch.start(seen.command_id, seen.command_type, now)
            if rejected is not None:
                self._report(rejected)
        self.get_logger().info(f'못 남긴 명령 {len(self._resume)}건을 다시 지켜본다')
        self._resume = []

    def on_backend_command(self, raw):
        """관제 명령 → `/comm/command`. **같은 번호는 한 번만 넘긴다.**

        백엔드는 재연결 때마다 PENDING 명령을 다시 보낸다(명세 14 §9.4). 그대로 흘리면
        복귀한 차가 또 복귀하거나, 이미 끝난 순찰을 다시 시작한다.
        """
        data = raw.get('data') if isinstance(raw.get('data'), dict) else {}
        if data.get('vehicle_code') and data['vehicle_code'] != self.vehicle_code:
            return                                      # 다른 차 명령이다
        if self.monitoring_patrol is not None:
            try:
                fresh = self.monitoring_patrol.receive(data, sent_at=raw.get('sent_at'))
            except (ValueError, TypeError, AttributeError):
                self.get_logger().warn('관제 세션 명령 형식 오류 — command_id/session_id 확인 필요')
                return
            self.forwarded += int(fresh)
            self.skipped += int(not fresh)
            self.get_logger().info(f"관제 세션 명령 {data.get('command_type')} — 결과 보고 대기")
            return
        command_id = str(data.get('command_id') or '')
        kind = str(data.get('command_type') or '')
        if not self.log.accept(command_id, kind):
            self.skipped += 1
            self.get_logger().info(f'{kind} 재전송 — 이미 받은 명령이라 넘기지 않는다')
            return
        self.command_at = now = time.monotonic()
        self.forwarded += 1
        self.get_logger().info(f'[Gateway] 명령 수신 command_id={command_id[:8]} type={kind}')
        rejected = self.watch.start(command_id, kind, now)
        if rejected is not None:
            self._report(rejected)          # 모르는 명령 — 지켜볼 상태가 없다
            return
        # 판단 노드 command.py 는 봉투째도, data 만도 읽는다. 봉투째 보내 원문을 남긴다.
        message = String()
        message.data = _dumps(raw)
        self.command_pub.publish(message)
        self.get_logger().info(f'관제 명령 {kind} → {TOPIC_COMMAND}')

    # ── 주기 송신 ───────────────────────────────────────────
    def on_heartbeat(self):
        """**MORAI 가 살아 있을 때만 보낸다** (백엔드 요구 §3).

        heartbeat 가 곧 관제 화면의 ONLINE 이다. 노드가 떠 있다는 이유로 보내면 시뮬레이터가
        꺼져 있어도 차가 온라인으로 보이고, 관제는 명령을 보낼 수 있다고 믿는다.
        """
        if self.monitoring_patrol is None and not self._morai_alive():
            return
        self._send(payload.heartbeat(self.vehicle_code))

    def on_telemetry(self):
        if self.monitoring_patrol is None:
            for late in self.watch.on_tick(time.monotonic()):
                self._report(late)
            if not self._morai_alive():
                return
        state = self._fresh_state()
        target_id = 0 if self.monitoring_patrol is not None or state is None else state.target_id
        speed = None if self.pose is None else self.pose.v
        x = None if self.pose is None else self.pose.x
        y = None if self.pose is None else self.pose.y
        yaw = None if self.pose is None else self.pose.yaw
        self._send(payload.telemetry(self.vehicle_code, self._state_code(),
                                     self._label(target_id), speed, x, y, yaw,
                                     hold_reason='' if state is None else state.hold_reason))
        demo_entries = None if self.demo is None else self.demo.entries(time.monotonic())
        if demo_entries is not None:
            # 관제 표시 모의 AI — 프레임이 살아 있는 동안은 카메라 매칭 대신 이것을 보낸다(demo_monitor.py).
            self._send(payload.targets(self.vehicle_code, demo_entries))
        elif self.camera_targets_at is not None or self.monitoring_patrol is not None:
            fresh = (self.camera_targets_at is not None and
                     time.monotonic() - self.camera_targets_at <= CAMERA_STALE_SEC)
            entries = [dict(entry) for entry in self.camera_targets] if fresh else []
            matched = {}
            if (entries and self.pose_at is not None and time.monotonic() - self.pose_at <= 1.0
                    and self.risk_scores_at is not None and
                    time.monotonic() - self.risk_scores_at <= 1.0):
                matched = direct_camera_states(self.camera_raw, self.risk_scores)
                if matched is None:
                    matched = associate_camera_states(self.camera_boxes, self.risk_scores, self.pose)
                for entry in entries:
                    measurement = matched.get(entry['track_id'])
                    if measurement is None:
                        continue
                    entry['speed_kph'] = measurement['speed_kph']
                    score = measurement['risk_score']
                    if score is not None:
                        entry['risk_score'] = score
                        entry['risk_level'] = payload.risk_level(score)
                        entry['behavior'] = ('AI 이상주행 점수' if measurement.get('score_source') == 'AI'
                                             else '룰 기반 위험도 (AI 점수 미수신)')
                    else:
                        entry['behavior'] = ('AI 점수 수신 끊김' if measurement.get('score_status') == 'AI_STALE'
                                             else 'AI 점수 미수신 / 센서 분석 대기')
            self.last_target_values.apply(entries, self.camera_raw, matched)
            self._send(payload.targets(self.vehicle_code, entries))
        elif state is not None:
            entry = payload.target_entry(state.target_id, state.risk_score)
            if entry is not None:
                self._send(payload.targets(self.vehicle_code, [entry]))

    def on_report(self):
        channel = self.channel
        if channel is None:
            return
        state = self._fresh_state()
        status = payload.operating_status(self._state_code(),
                                          '' if state is None else state.hold_reason)
        # 끊겨 있으면 다시 붙인다(channel.ensure 설명). 상태 줄과 같은 5 초 주기면 충분하다.
        channel.ensure()
        link = '연결' if channel.connected else '끊김'
        morai = 'MORAI 수신' if self.morai_up else '**MORAI 없음**'
        rest = '' if self.rest is None else f' · REST {self.rest.sent}/{self.rest.failed} 실패'
        again = f' · 재연결 {channel.reconnects}' if channel.reconnects else ''
        waiting = f' · 명령 대기 {len(self.watch)}' if len(self.watch) else ''
        self.get_logger().info(
            f'[Gateway {link} · {morai}] 보냄 {channel.sent} · 버림 {channel.dropped} · '
            f'명령 {self.forwarded}(재전송 {self.skipped}){waiting} · 상태 {status}{rest}{again}'
            + (f' · 마지막 오류 {channel.last_error}' if channel.last_error else ''))

    # ── 안쪽 ────────────────────────────────────────────────
    def _morai_alive(self):
        """MORAI 가 값을 주고 있나. 전이될 때만 로그를 남긴다.

        인지 pose 를 근거로 쓴다 — 센서가 흐른다는 뜻이고, `/ground_truth/ego` 는 이 환경에서
        0 Hz 다(MORAI ROS 2 자차 상태 미수신). 인지 노드가 죽어도 OFFLINE 이 되는데, 그것도
        관제 입장에서는 차를 믿을 수 없는 상태라 맞다.
        """
        alive = (self.pose_at is not None
                 and (time.monotonic() - self.pose_at) < self.morai_timeout)
        if alive != self.morai_up:
            self.morai_up = alive
            if alive:
                self.get_logger().info('[Gateway] MORAI Ego 상태 수신 시작 — heartbeat 시작')
            else:
                # **관제에도 알린다**(2026-09-23). 그 전에는 heartbeat 만 멈춰서, 화면에는 마지막 위치가
                # 그대로 떠 있고 왜 안 움직이는지 알 수 없었다 — 오늘 'GPS 가 안 뜬다' 가 그것이었다.
                self.get_logger().warn(
                    '[Gateway] MORAI 상태 수신 중단 — heartbeat 중지. '
                    'MORAI Sensor Settings 에서 센서를 Disconnect → Connect 할 것')
                self._send(payload.sensor_down(self.vehicle_code))
                self.sent_status = payload.ERROR
        return alive

    def _report(self, result):
        """명령 결과를 REST 로 보고하고 기록에 남긴다. 실패해도 다시 시도하지 않는다(rest.py)."""
        self.log.finish(result.command_id, result.result, result.reason)
        mark = '완료' if result.result == command_result.COMPLETED else '실패'
        tail = '' if result.reason is None else f' ({result.reason})'
        self.get_logger().info(
            f'[Gateway] 명령 {mark} command_id={result.command_id[:8]}{tail}')
        if self.rest is None:
            return
        self.rest.post(command_result.result_path(result.command_id),
                       command_result.result_body(result))

    def _fresh_state(self):
        """판단 상태가 아직 살아 있으면 그것, 끊겼으면 None(→ IDLE)."""
        if self.state is None or self.state_at is None:
            return None
        if (time.monotonic() - self.state_at) > STATE_STALE_SEC:
            return None
        return self.state

    def _send(self, message):
        if self.channel is not None:
            self.channel.send(message)

    def destroy_node(self):
        if self.channel is not None:
            self.channel.stop()
        if self.monitoring_patrol is not None:
            self.monitoring_patrol.close()
        self.log.close()
        super().destroy_node()


def _dumps(value):
    import json
    return json.dumps(value, ensure_ascii=False)


def main(args=None):
    dds_env.claim_participant_index(dds_env.INDEX_COMM)
    rclpy.init(args=args)
    node = CommNode()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
