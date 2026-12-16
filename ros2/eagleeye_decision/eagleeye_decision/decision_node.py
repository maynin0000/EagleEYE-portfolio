"""순찰차 판단 노드 — ROS 2 진입점.

  구독   /perception/pose                nav_msgs/Odometry                 ← eagleeye_perception
         /perception/tracks              eagleeye_msgs/TrackedObjectArray  ← eagleeye_perception
         /ai/anomaly                     eagleeye_msgs/AnomalyScore        ← AI 파트 — 없으면 룰 베이스로 폴백
         /comm/command                   std_msgs/String (JSON)            ← comm · 관리 패널 — command.request data
         /scenario/track_hint            std_msgs/String (JSON)            ← 시나리오 — 시연 추적 힌트(demo_hint.enabled 일 때만)
         /scenario/suspect_fix           std_msgs/String (JSON)            ← 시나리오 — 추적 중 SUSPECT 참값 위치(같은 조건)
  발행   /decision/state                 eagleeye_msgs/PatrolState         → control · comm   10 Hz
         /decision/target                eagleeye_msgs/FollowTarget        → control          10 Hz
         /decision/event                 eagleeye_msgs/SuspectEvent        → comm             REPORT · 보고한 대상을 놓을 때
         /control/lane_change_request    std_msgs/String                   → control          대상 차로 변경을 따라갈 때만
         /decision/track_hint_result     std_msgs/String (JSON)            → 시나리오         시연 힌트를 처리할 때마다

명세 §3.7-(1) 일곱 상태를 낸다(patrol_fsm.py). 주변 트랙 위험도(risk.py · S15P21A205-101)로 대상을 고르고, 따라갈 수 있는
트랙의 위험도가 25 를 넘으면 OBSERVE 로 FOLLOW 를 낸다(S15P21A205-102). REPORT 뒤 추적 · 인계와 관제 명령(기각 · 인계 · 순찰
정지 · 시작)은 /comm/command 로 받는다(S15P21A205-103) — 추적 시작 트리거는 tracking.* 파라미터다.

**경로 이탈 · 과속 · geofence ABORT 와 그 뒤 경로 복귀(RETURN)를 여기서 판정한다.** 예전에는 제어 노드가 쥐고 있었다.
제어는 "어떻게 따라가나" 만, 판단은 "계속 가도 되나" 를 맡는다(명세 §3.3). 대상을 따라가는 동안의 SAFE-02 · 05 · 06 도
여기서 본다 — 제어 노드는 갭을 맞추고 대상이 안 보이면 제동할 뿐이다.
판단 노드가 죽어도 차는 선다 — 제어 노드는 /decision/target 이 끊기면 제동한다.

**경로는 제어 노드와 같은 함수로 따로 만든다**(eagleeye_common.route.plan_route).
토픽으로 받지 않는 이유는 둘이다. 계약(ICD)에 없는 토픽이 늘고, 감시할 대상(제어)이
준 값으로 감시하게 된다. 같은 맵·같은 시작 링크면 같은 점이 나온다. 시작 링크를
위치로 고를 때는 차가 서 있을 때 골라야 같은데, 제어 노드는 PATROL 을 받기 전에는
출발하지 않으므로 판단 노드가 경로를 세우기 전에 차가 움직일 일이 없다.

**참값(MORAI)은 보지 않는다.** 판단은 인지한 값으로만 한다. 인지 pose 가 끊기면
HOLD 를 내 차를 세운다. 위험도도 인지 트랙과 MGeo 차로(eagleeye_common.lane_index)로만 잰다.
"""

import collections
import dataclasses
import json
import math
import os
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String

from eagleeye_common import dds_env, suspect_fix
from eagleeye_common.geo import MapGeo
from eagleeye_common.lane_index import LaneIndex
from eagleeye_common.odometry import planar_pose
from eagleeye_common.route import (DEFAULT_SPACING, MGEO, LinkMap, RouteError, build_chain,
                                   describe_route, nearest_offset, pick_start_link, plan_route, seam_problem)
from eagleeye_msgs.msg import (TrackFeature, TrackFeatureArray, AnomalyScore, FollowTarget, PatrolState, SuspectEvent,
                               TrackedObject, TrackedObjectArray)

from . import command as commands
from . import demo_hint
from . import event as events
from .chase import ChaseRules, on_route, plan_back, plan_chase, real_link
from . import panel_route
from .course_table import CourseTable
from .course_table import default_path as course_default_path
from .lane_feature import of_track
from .fusion import AiFusion, evidence_kinds
from .monitoring import monitoring_score, target_measurement
from .patrol_fsm import (FOLLOWING, Limits, Mode, ObserveRules, Observation, PatrolFsm, ReturnRules, State,
                         Suspect, TrackingRules)
from .risk import RiskConfig, RiskScorer, RiskWeights, Sample
from .target import (AHEAD_MIN_SPEED_MPS, SOURCE_AHEAD, SOURCE_RULE, TargetConfig, TargetKeeper,
                     TrackLinker, TrackState, choose, follow_view)

# 토픽명은 노드 간 계약이다(ICD §(3)). 제어 노드와 글자 그대로 같아야 한다.
TOPIC_POSE = '/perception/pose'
TOPIC_TRACKS = '/perception/tracks'
TOPIC_STATE = '/decision/state'
TOPIC_RISK_SCORES = '/decision/risk_scores'
TOPIC_TARGET = '/decision/target'
# 대상 차로 변경을 따라갈 때 제어 노드에 내는 차선 변경 요청(S15P21A205-129 의 토픽 · 제어 구독 QoS 와 같다).
# ICD 반영은 S15P21A205-97.
TOPIC_LANE_CHANGE_REQUEST = '/control/lane_change_request'
# 지금 따라갈 경로(S15P21A205-163). 좌표가 아니라 **MGeo 링크 번호 목록**을 보낸다 — 받는 쪽이
# 같은 목록으로 정지선 · 방향지시등 · 차선 변경 구간까지 똑같이 다시 만들 수 있어야 한다.
# 늦게 뜬 제어 노드도 지금 경로를 알아야 하므로 TRANSIENT_LOCAL 이다. ICD 반영은 S15P21A205-97.
# 이상주행 AI 입력 — 트랙별 차선 기준 관측값 (S15P21A205-205).
TOPIC_TRACK_FEATURES = '/decision/track_features'
TOPIC_ROUTE = '/decision/route'
# AI 이상 점수(명세 12 §4.1)와 관제 사건(ICD §(3)).
TOPIC_AI_ANOMALY = '/ai/anomaly'
TOPIC_EVENT = '/decision/event'
# 관제 · 관리 패널 명령(ICD §(3) · 이벤트성). 지난 명령이 늦게 뜬 판단 노드에 배달되면 안 되므로 VOLATILE 이다.
TOPIC_COMMAND = '/comm/command'
QOS_COMMAND = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)

# ICD §(4). 상태는 이벤트/상태 프로파일 — 늦게 뜬 구독자도 마지막 상태를 받는다.
QOS_STATE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
# 목표는 제어 지령 프로파일 — 지난 지령이 늦게 뜬 제어 노드에 배달되면 안 된다.
QOS_TARGET = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.VOLATILE)
QOS_LANE_CHANGE_REQUEST = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                     durability=DurabilityPolicy.VOLATILE)
# AI 점수는 ICD §(4) 에 프로파일이 없다. BEST_EFFORT · VOLATILE 구독은 어느 발행 QoS 와도 맞는다 — depth 10 은 트랙마다
# 따로 오는 점수(동시 대상 최대 5대)를 한꺼번에 잃지 않게. 지난 점수를 늦게 받으면 새것으로 보므로 TRANSIENT_LOCAL 은 쓰지 않는다.
QOS_ROUTE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
QOS_AI_ANOMALY = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.VOLATILE)
# 관리 패널 순찰 경로(panel_route) — 두 가지로 받는다. 계약은 RELIABLE · TRANSIENT_LOCAL(늦게 떠도 마지막 경로들을
# 받는다)이고, 발행 쪽이 기본 QoS 여도 놓치지 않게 BEST_EFFORT · VOLATILE 로 한 번 더 받는다(어떤 발행과도 맞는다).
# 같은 글은 한 번만 처리한다.
QOS_PANEL_ROUTE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
QOS_PANEL_ROUTE_ANY = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                                 durability=DurabilityPolicy.VOLATILE)

# 경로 생성 재시도 간격(초). link_set.json 을 통째로 읽어(K-City 0.6 초) 틱마다 못 부른다.
ROUTE_RETRY_SEC = 2.0
# 복귀 중 자차 링크를 이만큼 못 구하면 순찰 코스를 자세로 다시 깐다. 짧게 두면 잠깐 색인
# 밖으로 나간 것만으로 코스를 새로 만들고, 길게 두면 길 끝에 선 채 그만큼 버려진다.
BACK_REPLAN_SEC = 5.0
# 관제가 고른 순찰 경로로 갈아탈 때 — 자차 링크를 못 구하면 이만큼 뒤 다시 본다(초).
COURSE_RETRY_SEC = 1.0
# 그때 새 코스까지 낼 길의 링크 수 상한. 추적 뒤 복귀(40)보다 넓다 — 상암에서 다른 코스까지 57~61 링크였다
# (2026-09-26 실측). BFS 한 번이라 넓혀도 비싸지 않다.
COURSE_SWITCH_MAX_LINKS = 150
# 관리 패널 경로 — 틱에서 처리하기 전 받아 둘 수 · 중복을 거를 글 수.
PANEL_INBOX = 20
PANEL_SEEN = 64
# 상태 줄 간격(초). 제어 노드와 같은 1 초라 두 로그를 줄 단위로 맞대 볼 수 있다.
REPORT_SEC = 1.0

# 이만큼 넘게 안 보인 트랙 번호는 처음 본 시각을 잊는다(초). 제어 노드와 같은 값이다.
TRACK_FORGET_SEC = 5.0

# 마지막 트랙 메시지가 이만큼 늙으면 어느 트랙도 따라갈 수 없는 것으로 본다(초) — 인지 트랙 수명과 같다.
TRACKS_FRESH_SEC = 0.5
# 앞차 모드(시연)에서 대상을 이만큼 넘게 따라갈 수 없으면 움직이는 가장 가까운 앞차로 다시 고른다(_ahead_repick).
AHEAD_REPICK_SEC = 1.0
# 다시 고를 때 대상이 있어야 할 자리(마지막 자리 + 속도 × 못 본 시간)에서 이 안의 차만 본다 (m).
REPICK_RADIUS_M = 15.0


class DecisionNode(Node):

    def __init__(self):
        super().__init__('decision_node')

        self.declare_parameter('rate_hz', 10.0)
        self.declare_parameter('risk_only', False)
        self.declare_parameter('map_name', 'R_KR_PG_K-City')
        self.declare_parameter('mgeo_dir', '')
        # 순찰 경로 시작 링크. 비우면 첫 pose 에서 고른다 — 제어 노드와 같은 값을 준다.
        self.declare_parameter('start_link', '')
        # 관제 순찰 경로(route_code) → 순찰 코스 표(course_table). 비우면 설정 폴더의 courses_<map_name>.yaml.
        self.declare_parameter('courses.file', '')
        # 기동 때 탈 코스 — 표의 route_code. 비우면 관제가 순찰 시작으로 고를 때까지 첫 pose 에서 만든 코스를 돈다.
        self.declare_parameter('route_code', '')
        # 인지 pose 가 이 시간(초) 넘게 없으면 HOLD.
        self.declare_parameter('pose_timeout_sec', 1.0)
        self.declare_parameter('abort.path_offset_m', 6.0)
        self.declare_parameter('abort.speed_mps', 30.0)
        # SAFE-04 — 순찰 경로에서 이만큼 넘게 벗어나면 ABORT (명세 ±500 m)
        self.declare_parameter('abort.geofence_m', 500.0)
        # ABORT 뒤 경로 복귀(RETURN) — 기본값은 patrol_fsm.ReturnRules 와 같다.
        for f in dataclasses.fields(ReturnRules):
            self.declare_parameter(f'return.{f.name}', f.default)
        # OBSERVE · REPORT 전이와 추종 안전 규칙(S15P21A205-102) — 기본값은 patrol_fsm.ObserveRules 와 같다.
        for f in dataclasses.fields(ObserveRules):
            self.declare_parameter(f'observe.{f.name}', f.default)
        # REPORT 뒤 추적 · 인계 · SAFE-07(S15P21A205-103) — 기본값은 patrol_fsm.TrackingRules 와 같다.
        for f in dataclasses.fields(TrackingRules):
            self.declare_parameter(f'tracking.{f.name}', f.default)
        # TRACKING 동안 관제 사건 UPDATE 간격(초).
        self.declare_parameter('event.update_sec', 1.0)
        # 대상이 코스를 벗어났을 때 경로 다시 깔기(S15P21A205-163) — 기본값은 ChaseRules 와 같다.
        for f in dataclasses.fields(ChaseRules):
            self.declare_parameter(f'chase.{f.name}', f.default)
        # 추종 대상 — 경로 앞 추종 범위 · 번호 다시 잇기(target.TargetConfig).
        for f in dataclasses.fields(TargetConfig):
            self.declare_parameter(f'target.{f.name}', f.default)
        # AI 점수 결합(fusion.AiFusion). α 1.0 이면 룰 베이스만 — AI 모델을 검증한 뒤 낮춘다(명세 §3.7-(3)).
        self.declare_parameter('ai.alpha', 1.0)
        self.declare_parameter('ai.fresh_sec', 1.0)
        # 주변 트랙 위험도(S15P21A205-101) — 기본값은 risk.RiskConfig · RiskWeights 와 같다. 번호가 처음 보인 뒤
        # velocity_known_sec 이 지나야 속도를 믿는다 — 추적기는 첫 짝부터 속도를 채우고 저역통과로 몇 프레임에 걸쳐 맞춘다.
        self.declare_parameter('risk.velocity_known_sec', 1.0)
        for f in dataclasses.fields(RiskConfig):
            self.declare_parameter(f'risk.{f.name}', f.default)
        for f in dataclasses.fields(RiskWeights):
            self.declare_parameter(f'risk.weight.{f.name}', f.default)
        # 대상을 무엇으로 고르나 (S15P21A205-204).
        #   rule   위험도 룰 베이스 — 운영 기본값
        #   ahead  **시험용** — 앞차를 대상으로 삼는다. AI(의심 판별)가 없는 동안 추적 배관
        #          (대상 선정 → OBSERVE → FOLLOW → TRACKING → 소실 복귀)을 돌려 보기 위한 자리다.
        # ahead 는 정상 주행하는 차를 쫓으므로 시연 · 데이터 수집에 쓰지 않는다.
        self.declare_parameter('suspect.source', SOURCE_RULE)
        # ahead 에서 고른 트랙에 줄 위험도 바닥값. 25(OBSERVE)는 넘고 65(REPORT)는 안 넘는 값이라
        # 기본은 OBSERVE 까지만 간다. TRACKING 까지 보려면 70 을 준다.
        self.declare_parameter('suspect.ahead_risk', 30.0)
        # ahead 에서 "움직이는 차" 로 볼 최소 경로 방향 속도 (m/s). 위험도 룰의 min_speed_mps 와
        # 같은 값이어야 한다 — 다르면 같은 트랙을 한쪽은 차로, 한쪽은 구조물로 본다.
        self.declare_parameter('suspect.ahead_min_speed_mps', AHEAD_MIN_SPEED_MPS)
        # 앞차 모드 후보의 최소 번호 나이. 길가 잡음 번호는 수명 중앙값 0.25 s 로 이보다 훨씬 짧다
        # (2026-09-22 KIAPI 프로브 — 117 개 중 99 개가 1 s 미만).
        self.declare_parameter('suspect.ahead_min_age_sec', 2.0)
        # 이상주행 AI 입력 — 트랙별 차선 기준 관측값을 낸다 (S15P21A205-205).
        # AI 계약의 피처 생성 주기가 5 Hz 다. 인지 트랙은 20 Hz 지만 더 자주 내면 그쪽에서 버린다.
        self.declare_parameter('lane_feature.enabled', True)
        self.declare_parameter('lane_feature.hz', 5.0)
        # 시연 추적 힌트 — 시나리오가 이상주행 구간 끝에 SUSPECT 참값 위치를 보내면 그 자리의 인지 트랙으로 REPORT 에
        # 바로 들어간다(demo_hint.py). 참값을 보는 길이라 기본은 꺼 둔다 — 켜지 않으면 구독도 만들지 않는다.
        for f in dataclasses.fields(demo_hint.HintRules):
            self.declare_parameter(f'demo_hint.{f.name}', f.default)

        self.suspect_source = str(self.get_parameter('suspect.source').value).strip().lower()
        if self.suspect_source not in (SOURCE_RULE, SOURCE_AHEAD):
            self.get_logger().warn(
                f"suspect.source '{self.suspect_source}' 는 모르는 값이다 "
                f"('{SOURCE_RULE}' | '{SOURCE_AHEAD}') — {SOURCE_RULE} 로 본다")
            self.suspect_source = SOURCE_RULE
        self.ahead_risk = float(self.get_parameter('suspect.ahead_risk').value)
        self.ahead_min_speed = float(self.get_parameter('suspect.ahead_min_speed_mps').value)
        self._ahead_lost_since = None       # 앞차 모드 — 대상을 따라갈 수 없게 된 시각(_ahead_repick)
        self.ahead_min_age = float(self.get_parameter('suspect.ahead_min_age_sec').value)

        rate = float(self.get_parameter('rate_hz').value)
        if rate <= 0.0:
            # 0 이면 create_timer 에서 ZeroDivisionError 로 노드가 통째로 죽는다.
            self.get_logger().warn(f'rate_hz 가 {rate} 다 — 10 Hz 로 둔다')
            rate = 10.0
        self.map_name = self.get_parameter('map_name').value
        self.mgeo_dir = self.get_parameter('mgeo_dir').value or None
        self.start_link = self.get_parameter('start_link').value
        self.courses = self._load_courses()
        self.course_code = ''               # 지금 순찰 코스가 표의 어느 경로인가('' 이면 첫 pose 에서 만든 코스)
        self._course_request = str(self.get_parameter('route_code').value or '').strip().upper()
        self._course_retry_at = 0.0
        self.pose_timeout = float(self.get_parameter('pose_timeout_sec').value)
        self.fsm = PatrolFsm(
            Limits(
                path_offset_m=float(self.get_parameter('abort.path_offset_m').value),
                speed_mps=float(self.get_parameter('abort.speed_mps').value),
                geofence_m=float(self.get_parameter('abort.geofence_m').value)),
            self._params('return', ReturnRules), self._params('observe', ObserveRules),
            self._params('tracking', TrackingRules))
        self.event_update_sec = float(self.get_parameter('event.update_sec').value)
        self.chase = self._params('chase', ChaseRules)
        self.target_cfg = self._params('target', TargetConfig)
        self.keeper = TargetKeeper(self.target_cfg)
        self.linker = TrackLinker(self.target_cfg)   # 대상이 되기 전에도 번호가 바뀐 트랙의 위험도 이력을 잇는다
        self.fusion = AiFusion(float(self.get_parameter('ai.alpha').value),
                               float(self.get_parameter('ai.fresh_sec').value))
        self.velocity_known_sec = float(self.get_parameter('risk.velocity_known_sec').value)
        self.risk_cfg = self._params('risk', RiskConfig)
        self.risk_weights = self._params('risk.weight', RiskWeights)

        self.pose = None                    # 마지막 인지 pose (PlanarPose)
        self.pose_at = None                 # 그 도착 시각(monotonic)
        self.points = None                  # 지금 따라갈 경로. 서기 전에는 None
        self.closed = False
        self.route_error = None             # 다시 해도 소용없는 경로 실패
        self._route_retry_at = 0.0
        self.hint = 0
        # 추적 경로(S15P21A205-163) — 대상이 순찰 코스를 벗어나면 대상이 있는 링크까지 길을 다시 깐다.
        self.link_map = None                # LinkMap — 링크 사이 길 찾기. 경로를 세울 때 같은 맵으로 읽는다
        self.patrol_chain = None            # 순찰 코스 링크 목록. 추적이 끝나면 여기로 돌아온다
        self.patrol_closed = False          # 그 코스가 순환인가 — 추적 · 복귀 경로는 늘 열린 길이다
        self.chain = None                   # 지금 따라가는 링크 목록
        self.route_kind = 'patrol'          # 'patrol' · 'chase' · 'back'
        self._chase_at = 0.0                # 마지막으로 추적 경로를 만들어 본 시각
        self._chase_link = ''               # 그때 본 대상 링크 — 그대로면 다시 만들지 않는다
        self._chase_cand = ''               # 경로 밖에서 새로 본 대상 링크 — confirm_sec 이어지면 길을 낸다
        self._chase_cand_at = 0.0           # 그 링크를 처음 본 시각
        self._back_lost_at = 0.0            # 복귀 중 자차 링크를 못 구하기 시작한 시각 (0 이면 잘 구하는 중)
        self._back_retry_at = 0.0           # 순찰 코스로 가는 길이 없었다 — 이 시각까지 다시 찾지 않는다
        self.offset = None
        self.decision = None                # 직전 틱의 판단
        self._report_at = 0.0
        self.lanes = None                   # 차로 색인(LaneIndex) — 경로를 세울 때 같은 맵으로 만든다
        self.scorer = RiskScorer(self.risk_cfg, self.risk_weights)
        self.suspect = None                 # 이번 틱 Suspect — 대상 또는 따라갈 수 있는 트랙 가운데 위험도가 가장 높은 것
        self.track_seen = {}                # 번호 → [처음 본 시각, 마지막 본 시각]
        self.track_last = {}                # 번호 → 마지막 위치. 인지가 같은 목록을 다시 내면 표본으로 넣지 않는다
        self.track_states = {}              # 번호 → TrackState — 마지막 트랙 메시지
        self.track_class = {}               # 번호 → 인지 분류 — 앞차 모드가 사람을 빼는 데 쓴다
        self.tracks_at = None               # 그 도착 시각
        self.tracks_stamp = None            # 그 메시지의 header.stamp (센서 시각)
        self.tracks_in = 0                  # 지난 상태 줄 뒤로 받은 트랙 메시지 수
        self.lane_done = 0                  # 대상의 차로 변경을 몇 번째까지 따라갔나(관찰 시작 기준)
        self.geo = None                     # 맵 원점(MapGeo) — 관제 사건 위경도. 경로를 세울 때 같은 맵으로 읽는다
        self.event_id = None                # 보고한 사건 번호 — 그 대상을 놓으면 ABORT 로 닫는다
        self.event_target = 0               # 그 사건의 대상 번호(번호 다시 잇기를 따라간다)
        self._event_sent_at = 0.0           # 마지막으로 사건을 낸 시각 — TRACKING UPDATE 간격
        self.command_log = commands.CommandLog()
        self.command = ''                   # 다음 틱에 상태 머신에 넘길 관제 명령 종류
        self.hint_rules = self._params('demo_hint', demo_hint.HintRules)
        self._hint = None                   # 처리를 기다리는 시연 힌트 — {'hint', 'at', 'age', 'reason'}
        # 지금 대상이 시연 힌트로 잡은 차인가. 그런 대상은 위험도가 0 이어도 추종 범위를 잰다(_view) — 룰이 아직 아무것도
        # 못 셌어도 쫓아야 하는 차다. 대상을 놓으면(fsm.target 0) 내린다(_keep_target).
        self._hint_forced = False
        self.pub_hint_result = None
        # 추적 중 SUSPECT 참값 위치(eagleeye_common.suspect_fix) — 힌트로 잡은 대상이 정말 SUSPECT 인지 틱마다 본다(_suspect_guard).
        self.fix = suspect_fix.FixHolder()
        self._fix_miss = False              # 이번 틱 SUSPECT 자리에 트랙이 없다 — 대상을 못 본 것으로 둔다(_view)
        self._fix_text = ''                 # 상태 줄에 붙일 확인 결과
        # 참값 대상(suspect_fix.TRUTH_ID)일 때 SUSPECT 자리의 인지 트랙 — 위험도 · AI 점수를 여기서 빌린다(_truth_view). 없으면 0.
        self._truth_pair = 0

        self.create_subscription(
            Odometry, TOPIC_POSE, self.on_pose, qos_profile_sensor_data)
        self.create_subscription(
            TrackedObjectArray, TOPIC_TRACKS, self.on_tracks, qos_profile_sensor_data)
        self.create_subscription(AnomalyScore, TOPIC_AI_ANOMALY, self.on_anomaly, QOS_AI_ANOMALY)
        self.create_subscription(String, TOPIC_COMMAND, self.on_command, QOS_COMMAND)
        # 관리 패널이 짠 순찰 경로 — 받아 두고 틱에서 코스 표에 올린다(_panel_step · panel_route 모듈이 계약).
        self._panel_seen = collections.OrderedDict()    # 이미 받은 글 → None (두 구독 · 재전송 중복을 거른다)
        self._panel_inbox = collections.deque(maxlen=PANEL_INBOX)
        self.create_subscription(String, panel_route.TOPIC, self.on_panel_route, QOS_PANEL_ROUTE)
        self.create_subscription(String, panel_route.TOPIC, self.on_panel_route, QOS_PANEL_ROUTE_ANY)
        self.pub_event = self.create_publisher(SuspectEvent, TOPIC_EVENT, QOS_STATE)
        self.pub_state = self.create_publisher(PatrolState, TOPIC_STATE, QOS_STATE)
        self.pub_risk_scores = self.create_publisher(String, TOPIC_RISK_SCORES, qos_profile_sensor_data)
        self.pub_target = self.create_publisher(FollowTarget, TOPIC_TARGET, QOS_TARGET)
        self.pub_lane = self.create_publisher(String, TOPIC_LANE_CHANGE_REQUEST, QOS_LANE_CHANGE_REQUEST)
        self.pub_route = self.create_publisher(String, TOPIC_ROUTE, QOS_ROUTE)
        if self.hint_rules.enabled:
            self.fsm.hint_only = bool(self.hint_rules.exclusive)
            self.create_subscription(String, demo_hint.TOPIC, self.on_track_hint, QOS_COMMAND)
            self.create_subscription(String, suspect_fix.TOPIC, self.on_suspect_fix, QOS_COMMAND)
            self.pub_hint_result = self.create_publisher(String, demo_hint.TOPIC_RESULT, QOS_COMMAND)
        self.risk_only = bool(self.get_parameter('risk_only').value)
        if self.risk_only:
            self._build_lanes()
        else:
            self.create_timer(1.0 / rate, self.on_tick)
        # 이상주행 AI 입력 (S15P21A205-205). 끄면 토픽 자체를 만들지 않는다.
        self.pub_feature = None
        if bool(self.get_parameter('lane_feature.enabled').value):
            self.pub_feature = self.create_publisher(
                TrackFeatureArray, TOPIC_TRACK_FEATURES, qos_profile_sensor_data)
            hz = max(0.1, float(self.get_parameter('lane_feature.hz').value))
            self.create_timer(1.0 / hz, self.on_feature_tick)

        lim, rules, rc, oc, tc = self.fsm.limits, self.fsm.rules, self.risk_cfg, self.fsm.observe, self.target_cfg
        self.get_logger().info(
            f'판단 노드 시작 — {rate:.0f} Hz · 맵 {self.map_name} · '
            f"시작 링크 {self.start_link or '첫 pose 에서 고름'} · "
            f"코스 표 {', '.join(self.courses.codes()) or '없음'} · 관리 패널 경로 {panel_route.TOPIC}"
            f"{f' (기동 {self._course_request})' if self._course_request else ''} · "
            f'ABORT 이탈 {lim.path_offset_m:.2f} m · 과속 {lim.speed_mps:.2f} m/s · '
            f'geofence {lim.geofence_m:g} m · 복귀 — 선 뒤 {rules.abort_hold_sec:g} s · '
            f'합류 {rules.merge_offset_m:.2f} m · {rules.merge_heading_deg:.0f}° · {rules.merge_hold_sec:.1f} s')
        self.get_logger().info(
            f'위험도 — 반감기 {rc.half_life_sec:g} s · 창 {rc.window_sec:g} s · 속도 믿음 {self.velocity_known_sec:g} s · '
            f'움직임 {rc.min_speed_mps:g} m/s · 차로 안쪽 {rc.acquire_sec:g} s 뒤부터 센다')
        self.get_logger().info(
            f'관찰 — 시작 {oc.observe_risk:g} · 보고 {oc.report_risk:g} · {oc.report_after_sec:g} s · 근거 {oc.report_codes}종 · '
            f'끝 {oc.release_after_sec:g} s · 대상 앞 0~{tc.range_m:g} m · 경로 {tc.max_offset_m:g} m 안 · '
            f'SAFE-02 {oc.safe_gap_m:g} m · {oc.safe_thw_sec:g} s · SAFE-05 {oc.lost_sec:g} s · '
            f'SAFE-06 {oc.max_lane_changes}회 · AI α {self.fusion.alpha:g}')
        if self.suspect_source == SOURCE_AHEAD:
            # 눈에 띄어야 한다 — 이 모드는 정상 차를 쫓으므로 시연 · 데이터 수집에 섞이면 안 된다.
            self.get_logger().warn(
                f'대상 선정이 **앞차 모드**다 (suspect.source=ahead · 위험도 바닥값 {self.ahead_risk:g} · '
                f'최소 속도 {self.ahead_min_speed:g} m/s) — 시험용이다. 위험도를 보지 않고 갭이 가장 작은 '
                '**움직이는** 앞차를 쫓는다')
        if self.hint_rules.enabled:
            hr = self.hint_rules
            self.get_logger().warn(
                f'시연 추적 힌트가 켜져 있다 (demo_hint.enabled · {demo_hint.TOPIC}) — 시나리오가 보낸 **참값 위치**로 '
                f'대상을 지목해 관찰 문턱 없이 REPORT 로 들어간다. 시연 전용이다 · 짝 {hr.match_m:g} m · '
                f'재시도 {hr.hold_sec:g} s · '
                + (f'**참값 대상** — SUSPECT 참값을 대상 #{suspect_fix.TRUTH_ID} 로 쫓는다 '
                   f'(뒷범퍼 {hr.truth_rear_m:g} m) · ' if hr.truth_target else '인지 트랙을 지목한다 · ')
                + ('**힌트만 추적을 연다** — 룰 위험도로 관찰에 들어가지 않는다' if hr.exclusive
                   else '룰 위험도 관찰도 그대로 연다'))

    def _params(self, prefix, cls):
        """prefix.필드 파라미터 → 데이터클래스. 필드 타입으로 바꾼다(정수 · 실수)."""
        return cls(**{f.name: f.type(self.get_parameter(f'{prefix}.{f.name}').value) for f in dataclasses.fields(cls)})

    # ── 입력 ────────────────────────────────────────────────
    def on_pose(self, msg):
        self.pose = planar_pose(msg)
        # 헤더 시각이 아니라 도착 시각으로 잰다. header.stamp 는 GPS 시각이라 이 노드의
        # 시계와 원점이 같다는 보장이 없다.
        self.pose_at = time.monotonic()

    def _fresh_pose(self, now):
        if self.pose_at is None or now - self.pose_at > self.pose_timeout:
            return None
        return self.pose

    def on_tracks(self, msg):
        """트랙마다 표본을 만들어 위험도에 넣고, 대상 번호가 바뀌었으면 다시 잇는다. 센 사건은 그 자리에서 로그로 남긴다.

        속도는 번호 나이로 믿는다(제어 노드 _lane_tracks 와 같은 규칙) — 메시지에 짝지어졌는지가 없다. 인지 노드는 센서
        프레임보다 자주(publish.rate_hz 20 Hz) 발행해 같은 트랙을 같은 위치로 다시 내므로, 위치가 그대로면 표본으로 넣지 않는다.
        """
        now = time.monotonic()
        self.tracks_in += 1
        samples, states, classes, speeds = {}, {}, {}, {}
        state_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        for o in msg.objects:
            if not o.id:
                continue                    # 번호 없는 검출 — 시간 연관이 없다
            seen = self.track_seen.setdefault(o.id, [now, now])
            seen[1] = now
            x, y = o.position.x, o.position.y
            states[o.id] = TrackState(x, y, o.velocity.x, o.velocity.y)
            speeds[o.id] = target_measurement(o, state_stamp)
            classes[o.id] = int(o.classification)
            if self.track_last.get(o.id) == (x, y):
                continue
            self.track_last[o.id] = (x, y)
            speed = math.hypot(o.velocity.x, o.velocity.y)
            heading = math.atan2(o.velocity.y, o.velocity.x)
            known = now - seen[0] >= self.velocity_known_sec
            lanes = []
            if self.lanes is not None and known and speed >= self.risk_cfg.min_speed_mps:
                lanes = self.lanes.candidates(x, y, heading, max_lateral_m=self.risk_cfg.lane_search_m)
            samples[o.id] = Sample(now, x, y, speed, heading, lanes, known)
        self.track_states, self.track_class, self.tracks_at = states, classes, now
        self.tracks_stamp = msg.header.stamp
        # **번호가 바뀐 트랙의 위험도 이력을 잇는다 — 대상이 되기 전에도**(2026-09-23). 위험도 · 차로 획득은
        # 번호별이라, 인지가 같은 차를 새 번호로 내면 점수가 0 부터였다(target.TrackLinker 주석). scorer.update 보다
        # 먼저 옮겨야 새 번호의 첫 표본이 옛 이력 위에 얹힌다. 속도 믿음 나이(track_seen)도 함께 승계한다.
        for old, new in self.linker.update(now, states, allow=self._followable):
            self.scorer.inherit(new, old)
            seen_old = self.track_seen.get(old)
            if seen_old is not None and new in self.track_seen:
                self.track_seen[new][0] = min(self.track_seen[new][0], seen_old[0])
            self.get_logger().info(f'번호 잇기 #{old} → #{new} — 위험도 이력 승계')
        found = self.scorer.update(now, samples)
        for number in [n for n, (_, last) in self.track_seen.items() if now - last > TRACK_FORGET_SEC]:
            del self.track_seen[number]
            self.track_last.pop(number, None)
        for number, events in found.items():
            risk = self.scorer.risk(number, now)
            for code, why in events:
                self.get_logger().info(
                    f'위험 사건 #{number} {code} +{self.risk_weights.of(code):g} — {why} · 위험도 {risk:.1f}')
        # **경로 위(추종 범위) 트랙만 후보로 넘긴다** (S15P21A205-204). 길가 구조물 · 옆 차로
        # 차와 다시 잇는 것을 막는다 — 번호가 바뀐 대상을 잘못 이으면 엉뚱한 것을 쫓는다.
        switched = self.keeper.update(now, states, allow=self._followable)
        if switched:
            old, new = switched
            self.scorer.inherit(new, old)
            self.fsm.retarget(new)
            self.get_logger().info(
                f'대상 번호 #{old} → #{new} — 인지가 같은 차를 새 번호로 냈다(예측 자리 {self.target_cfg.reattach_m:g} m 안)')

        entries = []
        for number, state in states.items():
            track = self.scorer.tracks.get(number)
            rule = 0.0 if track is None else track.risk(now)
            entries.append({
                'track_id': int(number), 'x': state.x, 'y': state.y,
                # Map-frame target velocity, never the patrol vehicle's speed.
                'speed_kph': speeds[number],
                **monitoring_score(self.fusion, now, number, rule,
                                   track is not None and track.moving and track.acquired),
            })
        self.pub_risk_scores.publish(String(data=json.dumps({'tracks': entries})))

    def on_anomaly(self, msg):
        """AI 점수 한 건 — 트랙별로 들고 있다가 위험도와 결합한다. 끊김은 도착 시각으로 잰다(AiFusion.check)."""
        self.fusion.receive(time.monotonic(), msg.track_id, msg.score, list(msg.evidence_codes),
                            list(msg.evidence_values), msg.model_version)

    def on_track_hint(self, msg):
        """시연 추적 힌트 한 건 — 읽어서 받아 두고 틱에서 트랙을 고른다(_hint_step). 새 힌트가 오면 앞의 것을 버린다."""
        try:
            hint = demo_hint.parse(msg.data)
        except demo_hint.HintError as exc:
            self.get_logger().warn(f'시연 힌트를 읽을 수 없다 — {exc}: {msg.data[:120]!r}')
            return
        if hint.map_name and hint.map_name != self.map_name:
            self._hint_result(hint, False, reason=f'맵이 다르다 — 힌트 {hint.map_name} · 판단 {self.map_name}')
            return
        age = 0.0 if hint.sent_at is None else time.time() - hint.sent_at
        if abs(age) > self.hint_rules.max_age_sec:
            self._hint_result(hint, False, reason=f'늙은 힌트 — 보낸 지 {age:.1f} s > {self.hint_rules.max_age_sec:g} s')
            return
        if self._hint is not None:
            self._hint_result(self._hint['hint'], False, reason='새 힌트가 와서 버렸다')
        self._hint = {'hint': hint, 'at': time.monotonic(), 'age': max(0.0, age), 'reason': '처리 전'}
        if self.hint_rules.truth_target:
            # 힌트가 첫 참값이다 — 참값 흐름(/scenario/suspect_fix)은 힌트를 보낸 뒤에 시작해 아직 안 왔을 수 있다.
            self.fix.receive(suspect_fix.Fix(hint.x, hint.y, hint.vx, hint.vy, hint.sent_at),
                             time.monotonic(), time.time())
        self.get_logger().info(
            f'시연 힌트 받음 — ({hint.x:.1f}, {hint.y:.1f}) · 속도 ({hint.vx:.1f}, {hint.vy:.1f}) m/s · '
            f'구간 {hint.zone} · 보낸 지 {age:.2f} s · 지금 {self.fsm.state.name}'
            f"{f' #{self.fsm.target}' if self.fsm.target else ''}")

    def on_suspect_fix(self, msg):
        try:
            fix = suspect_fix.parse(msg.data)
        except suspect_fix.FixError as exc:
            self.get_logger().warn(f'{exc}', throttle_duration_sec=5.0)
            return
        self.fix.receive(fix, time.monotonic(), time.time())

    def _suspect_guard(self, now):
        """힌트로 잡은 대상이 SUSPECT 자리에 있는지 본다. 아니면 SUSPECT 자리의 트랙으로 옮기고, 그것도 없으면 못 본 것으로 둔다.

        번호 다시 잇기(TargetKeeper)는 예측 자리 4 m 안의 가장 가까운 트랙을 같은 차로 본다 — SUSPECT 가 인지에서 빠진 사이
        나란히 달리는 차로 옮겨 갔다(2026-09-27 상암). 참값 위치로 그걸 되돌린다. 주행은 여전히 인지 트랙으로 한다.
        """
        self._fix_miss, self._fix_text = False, ''
        target = self.fsm.target
        if target == suspect_fix.TRUTH_ID:
            # 참값 대상은 옮길 트랙이 없다 — SUSPECT 자리의 인지 트랙(위험도 · AI 점수를 빌려 올 짝)만 찾아 둔다.
            self._truth_pair = self._truth_pair_track(now)
            return
        self._truth_pair = 0
        current = self.fix.current(now)
        if not (self._hint_forced and target) or current is None:
            return
        fix, dt = current
        st = self.track_states.get(target)
        fresh = self.tracks_at is not None and now - self.tracks_at <= TRACKS_FRESH_SEC
        if st is not None and suspect_fix.matches(fix, dt, st.x, st.y):
            self._fix_text = f'SUSPECT 와 {suspect_fix.distance(fix, dt, st.x, st.y):.1f} m'
            return
        if not fresh:
            return                          # 트랙이 안 왔다 — 판단할 근거가 없다(소실은 _view 가 센다)
        near = [(suspect_fix.distance(fix, dt, t.x, t.y), n) for n, t in self.track_states.items()
                if n and suspect_fix.matches(fix, dt, t.x, t.y)]
        was = '안 보임' if st is None else f'SUSPECT 와 {suspect_fix.distance(fix, dt, st.x, st.y):.1f} m'
        if not near:
            self._fix_miss = True
            self._fix_text = f'SUSPECT 자리에 트랙 없음 (대상 #{target} {was})'
            return
        d, best = min(near)
        self.scorer.inherit(best, target)
        self.fsm.retarget(best)
        self._fix_text = f'SUSPECT 와 {d:.1f} m'
        self.get_logger().warn(f'SUSPECT 확인 — 대상 #{target} ({was}) → #{best} (SUSPECT 와 {d:.1f} m)')

    # ── 참값 대상 (S15P21A205-238 · demo_hint.truth_target) ─────────
    def _truth_state(self, now):
        """SUSPECT 가 지금 있을 자리 · 속도(TrackState). 참값이 끊겼으면 None."""
        s = self.fix.state(now)
        return None if s is None else TrackState(*s)

    def _truth_pair_track(self, now):
        """SUSPECT 자리의 인지 트랙 번호 — 참값 대상의 위험도 · AI 점수를 이 트랙에서 빌린다. 없으면 0."""
        current = self.fix.current(now)
        if current is None or self.tracks_at is None or now - self.tracks_at > TRACKS_FRESH_SEC:
            return 0
        fix, dt = current
        near = [(suspect_fix.distance(fix, dt, t.x, t.y), n) for n, t in self.track_states.items()
                if n and suspect_fix.matches(fix, dt, t.x, t.y)]
        return min(near)[1] if near else 0

    def _truth_view(self, now, pose):
        """참값 대상의 Suspect — 자리 · 갭은 참값에서, 위험도는 SUSPECT 자리의 인지 트랙(_truth_pair)에서.

        참값이 끊겼거나 추종 범위 밖이면 followable 이 거짓이다 — 상태 머신의 SAFE-05 시계가 평소대로 간다. 갭은 참값이
        뒤축이라 뒷범퍼까지(truth_rear_m)를 뺀다. 차로 변경 수는 0 으로 둔다 — 대상 차로 따라가기는 제어가 대상 옆 거리로
        따로 한다(control_node._chase_lane_tick).
        """
        pair = self._truth_pair
        track = self.scorer.tracks.get(pair) if pair else None
        rule, codes = (0.0, []) if track is None else (track.risk(now), track.codes(now))
        risk, codes, _ = self.fusion.fuse(now, pair, rule, codes) if pair else (rule, codes, 1.0)
        st = self._truth_state(now)
        follow = None
        if st is not None and pose is not None and self.points is not None:
            follow = follow_view(self.points, self.closed, DEFAULT_SPACING, self.hint,
                                 st.x, st.y, st.vx, st.vy, self.target_cfg, relaxed=True)
        return Suspect(track_id=suspect_fix.TRUTH_ID, risk=risk, codes=evidence_kinds(codes),
                       followable=follow is not None,
                       gap_m=None if follow is None else follow.gap - self.hint_rules.truth_rear_m,
                       lane_changes=0, along_speed=0.0 if follow is None else follow.along_speed)

    def _truth_hint_step(self, now, hint, h):
        """참값 대상으로 REPORT 에 들어간다 — SUSPECT 참값이 추종 범위 안이면. 들어갔으면 그 Decision, 아니면 None."""
        st = self._truth_state(now)
        if st is None:
            h['reason'] = 'SUSPECT 참값 끊김'
            return None
        follow = follow_view(self.points, self.closed, DEFAULT_SPACING, self.hint,
                             st.x, st.y, st.vx, st.vy, self.target_cfg, relaxed=True)
        if follow is None:
            h['reason'] = f'SUSPECT 참값 ({st.x:.1f}, {st.y:.1f}) 이 순찰 경로 추종 범위 밖'
            return None
        gap = follow.gap - self.hint_rules.truth_rear_m
        decision, why = self.fsm.force_report(suspect_fix.TRUTH_ID, 0, now, f'참값 · 갭 {gap:.1f} m')
        self._hint = None
        if decision is None:
            self._hint_result(hint, False, suspect_fix.TRUTH_ID, reason=f'상태 머신이 거절 — {why}')
            return None
        self._hint_forced = True
        self._hint_result(hint, True, suspect_fix.TRUTH_ID, reason=f'참값 대상 · 갭 {gap:.1f} m',
                          state=decision.state.name)
        return decision

    def _hint_step(self, now, pose):
        """받아 둔 힌트로 트랙을 고르고 REPORT 로 들어간다. 들어갔으면 그 Decision, 아니면 None.

        못 고르면 hold_sec 동안 틱마다 다시 본다. 끝내 못 고르거나 상태 머신이 거절하면 결과를 내고 버린다.
        """
        h = self._hint
        if h is None:
            return None
        hint, rules = h['hint'], self.hint_rules
        waited = now - h['at']
        if waited > rules.hold_sec:
            self._hint = None
            self._hint_result(hint, False, reason=f"{rules.hold_sec:g} s 안에 못 골랐다 — {h['reason']}")
            return None
        fsm = self.fsm
        if fsm.state in (State.TRACKING, State.HANDOVER) and fsm.target:
            # 이미 쫓고 있다. 같은 차인지는 자리로 본다 — 시나리오는 번호를 모른다.
            self._hint = None
            truth = fsm.target == suspect_fix.TRUTH_ID
            st = self._truth_state(now) if truth else (self.track_states.get(fsm.target) or self.keeper.last)
            px, py = demo_hint.predict(hint, h['age'] + waited)
            d = None if st is None else round(math.hypot(st.x - px, st.y - py), 2)
            same = truth or (d is not None and d <= rules.match_m)     # 참값 대상은 늘 SUSPECT 다
            self._hint_result(hint, same, fsm.target, d,
                              f'이미 {fsm.state.name} 중 #{fsm.target}' + ('' if same else ' — 힌트 자리의 차가 아니다'))
            return None
        if pose is None or self.points is None:
            h['reason'] = '인지 pose · 순찰 경로 없음'
            return None
        if rules.truth_target:
            return self._truth_hint_step(now, hint, h)
        if self.tracks_at is None or now - self.tracks_at > TRACKS_FRESH_SEC:
            h['reason'] = '인지 트랙 끊김'
            return None
        candidates = [demo_hint.Candidate(n, st, follow_view(
                          self.points, self.closed, DEFAULT_SPACING, self.hint, st.x, st.y, st.vx, st.vy,
                          self.target_cfg, relaxed=True) is not None)
                      for n, st in self.track_states.items()]
        pick, why = demo_hint.pick_track(hint, candidates, h['age'] + waited, rules)
        if pick is None:
            h['reason'] = why
            return None
        track = self.scorer.tracks.get(pick.track_id)
        decision, why = fsm.force_report(pick.track_id, 0 if track is None else track.lane_changes, now,
                                         f'{pick.distance_m:.1f} m')
        self._hint = None
        if decision is None:
            self._hint_result(hint, False, pick.track_id, pick.distance_m, f'상태 머신이 거절 — {why}')
            return None
        self._hint_forced = True
        self._hint_result(hint, True, pick.track_id, pick.distance_m, state=decision.state.name)
        return decision

    def _hint_result(self, hint, ok, track_id=0, distance_m=None, reason='', state=''):
        """시연 힌트 처리 결과 — 로그와 /decision/track_hint_result(관리 페이지 추적 카드)."""
        tag = hint.hint_id[:8] or '-'
        if ok:
            self.get_logger().info(f"시연 힌트 {tag} → #{track_id} ({distance_m} m){f' · {reason}' if reason else ''}")
        else:
            self.get_logger().warn(f'시연 힌트 {tag} 실패 — {reason}')
        if self.pub_hint_result is not None:
            self.pub_hint_result.publish(String(data=demo_hint.result_text(
                hint.hint_id, ok, track_id, distance_m, reason, state or self.fsm.state.name)))

    def on_command(self, msg):
        """관제 명령 한 건 — 읽고, 같은 명령 · 다른 사건 · 다른 대상은 거르고, 다음 틱에 상태 머신에 넘긴다."""
        try:
            c = commands.parse(msg.data)
        except commands.CommandError as exc:
            self.get_logger().warn(f'관제 명령을 읽을 수 없다 — {exc}: {msg.data[:120]!r}')
            return
        if not self.command_log.fresh(c):
            self.get_logger().info(f'관제 명령 {c.command_type} 무시 — 이미 받은 command_id {c.command_id}')
            return
        if c.command_type not in commands.KNOWN and c.command_type != self.fsm.tracking.start_command:
            self.get_logger().warn(f'관제 명령 {c.command_type} 무시 — 모르는 command_type')
            return
        why = commands.reject_reason(c, self.event_id, self.fsm.target)
        if why:
            self.get_logger().info(f'관제 명령 {c.command_type} 무시 — {why}')
            return
        self.command = c.command_type
        if c.command_type == 'START_PATROL' and c.route_code:
            # 관제가 고른 순찰 경로 — 다음 틱에 코스 표에서 찾아 바꾼다(_course_step). 콜백에서는 길을 만들지 않는다.
            self._course_request, self._course_retry_at = c.route_code.upper(), 0.0
        self.get_logger().info(
            f"관제 명령 {c.command_type} — 지금 {self.fsm.state.name}{f' #{self.fsm.target}' if self.fsm.target else ''} · "
            f"command_id {c.command_id or '-'}{f' · 경로 {c.route_code}' if c.route_code else ''}")

    # ── 주기 실행 ───────────────────────────────────────────
    def on_tick(self):
        now = time.monotonic()
        pose = self._fresh_pose(now)
        if self.points is None and pose is not None and now >= self._route_retry_at:
            self._route_retry_at = now + ROUTE_RETRY_SEC
            self._plan_route(pose)

        # 경로 전환은 이탈 판정보다 먼저 한다 — 새 경로로 옮긴 뒤 그 경로에 대고 재야
        # 옮기는 순간 거짓 이탈이 나지 않는다(S15P21A205-163).
        self._panel_step()
        self._course_step(now, pose)
        self._route_step(now, pose)

        self.offset = None
        heading_err = None
        if self.points is not None and pose is not None:
            self.hint, self.offset = nearest_offset(
                self.points, pose.x, pose.y, self.hint, closed=self.closed)
            heading_err = self._heading_error(pose)

        # 시연 힌트가 대상을 지목했으면 이번 틱은 그 REPORT 를 낸다 — 상태 머신을 한 번 더 돌리면 auto 추적이 같은 틱에
        # TRACKING 으로 넘겨 REPORT 사건이 빠진다. 관제 명령은 다음 틱에 넘긴다.
        forced = self._hint_step(now, pose)
        if forced is not None and self.event_id is not None and self.event_target != forced.target_id:
            self._publish_event(events.ABORT, pose, now)        # 다른 차의 열린 사건 — 그 차를 놓았다
            self.event_id, self.event_target = None, 0
        self._suspect_guard(now)
        self.suspect = self._suspect(now, pose)
        decision = forced or self.fsm.step(Observation(
            route_ready=self.points is not None,
            offset_m=self.offset,
            speed_mps=None if pose is None else pose.v,
            heading_err_deg=heading_err,
            now=now,
            suspect=self.suspect,
            # **차선 변경 · 추월 중인지를 차로 색인으로 가른다.** 제어는 차선 오프셋을 알리지
            # 않으므로(그런 토픽이 없다) 자차가 같은 방향 차로 위에 있는지로 본다 — 옆 차로면
            # 경로 중심선에서 차로 폭만큼 떨어져 있는 것이 정상이고, 도로 밖으로 나가면 후보가
            # 없어 그대로 ABORT 다(Limits.on_lane_extra_m).
            on_lane=bool(self._ego_link(pose)),
            command=self.command))
        if forced is None:
            self.command = ''
        self._publish(decision)
        # 이유까지 본다 — ABORT 가 '복귀 불가' 로 굳는 것도 상태 · 모드는 그대로라 이유로만 드러난다.
        if self.decision is None or (self.decision.state, self.decision.mode, self.decision.abort_reason,
                                     self.decision.target_id) != (decision.state, decision.mode,
                                                                  decision.abort_reason, decision.target_id):
            self._log_transition(self.decision, decision, pose)
        # 힌트로 들어간 REPORT 는 직전이 REPORT 였어도 보고한다(대상이 바뀌었거나 관찰 문턱을 건너뛰었다).
        self._report_event(None if forced is not None else self.decision, decision, pose, now)
        self.decision = decision
        self._keep_target(now)
        ai = self.fusion.check(now)
        # rclpy 로거는 호출 줄마다 심각도가 굳는다 — 한 줄에서 info · warn 을 바꿔 부르면 ValueError 로 노드가 죽는다(2026-09-15).
        if ai is not None and ai[0] == 'lost':
            self.get_logger().warn(ai[1])
        elif ai is not None:
            self.get_logger().info(ai[1])
        if now - self._report_at >= REPORT_SEC:
            self._report_at = now
            self._report(decision, pose, now)

    def _ahead_repick(self, view, now, pose):
        """앞차 모드 — 대상을 AHEAD_REPICK_SEC 넘게 따라갈 수 없으면 움직이는 가장 가까운 앞차로 다시 고른다.

        번호가 메시지에 남아 있는데 따라갈 수 없는 상태(같은 차의 중복 번호가 처지거나 길가로 튐)면 번호 유지기는
        바꾸지 않고 SAFE-05 시계만 간다 — 같은 앞차를 두고 #134 를 10 s 쥐다 순찰로 빠졌고, 그사이 자차가 앞차 옆까지
        가 버려 다시 못 잡았다(2026-09-26 KIAPI). 앞차 모드는 시연용이라 앞차가 하나다.
        """
        target = self.fsm.target
        if view.followable:
            self._ahead_lost_since = None
            return view
        if self._ahead_lost_since is None:
            self._ahead_lost_since = now
        if now - self._ahead_lost_since < AHEAD_REPICK_SEC:
            return view
        views = [self._view(n, now, pose) for n in set(self.track_states) - {target}]
        last = self.keeper.last
        if last is not None and self.keeper.seen_at is not None:
            # 대상이 **있어야 할 자리**에 가장 가깝고 속력이 비슷한 차를 고른다 — 자차에서 가장 가까운 앞차로 고르면
            # 대상이 옆 차로의 느린 차를 지나치는 사이 그 차를 잡는다(2026-09-26 시연 교통).
            dt = now - self.keeper.seen_at
            px, py = last.x + last.vx * dt, last.y + last.vy * dt
            speed = math.hypot(last.vx, last.vy)
            cfg = self.target_cfg

            def fits(v):
                st = self.track_states.get(v.track_id)
                return (st is not None and v.followable and v.along_speed >= self.ahead_min_speed
                        and math.hypot(st.x - px, st.y - py) <= REPICK_RADIUS_M
                        and abs(math.hypot(st.vx, st.vy) - speed) <= cfg.speed_tol_mps)

            near = [v for v in views if fits(v)]
            picked = min(near, key=lambda v: math.hypot(self.track_states[v.track_id].x - px,
                                                        self.track_states[v.track_id].y - py), default=None)
        else:
            picked = choose(views, self.suspect_source, self.ahead_min_speed)
        if picked is None:
            return view
        self._ahead_lost_since = None
        self.scorer.inherit(picked.track_id, target)
        self.fsm.retarget(picked.track_id)
        self.get_logger().info(f'대상 다시 고름 #{target} → #{picked.track_id} — 앞차 모드 · '
                               f'{AHEAD_REPICK_SEC:g} s 넘게 따라갈 수 없었다')
        return picked

    def _suspect(self, now, pose):
        """이번 틱 Suspect — OBSERVE · REPORT 면 대상, 아니면 따라갈 수 있는 트랙 가운데 고른 하나.

        고르는 규칙은 `suspect.source` 다.

            rule    최종 위험도가 가장 높은 트랙. 위험도가 0 인 트랙은 후보가 아니다
            ahead   **갭이 가장 작은 앞차**. 위험도는 보지 않는다 (S15P21A205-204)

        ahead 에서 위험도를 안 보는 이유 — 정상 주행하는 앞차는 룰 위험도가 0 이라 rule 로는
        영원히 후보에 들어오지 않는다. AI 가 붙기 전까지 추적을 돌려 보려면 다른 기준이 필요하고,
        추종 범위(경로 앞 80 m · 옆 5 m · 진행 방향 45°)는 `follow_view` 가 이미 걸러 준다.
        """
        if self.fsm.target:
            # 잡은 대상은 멈춰도 놓지 않는다 — 추적 대상이 서면 뒤에 서는 것이 맞다. 앞차 모드에서
            # '멈추면 놓는다' 를 넣어 봤다가 앞차가 정차할 때마다 SAFE-05 ABORT → RETURN 을
            # 되풀이했다(2026-09-22 KIAPI 실측 4 회). 정지 물체를 애초에 안 잡는 것은 _view 의
            # 속도 믿음 게이트가 맡는다.
            view = self._view(self.fsm.target, now, pose)
            if self.suspect_source == SOURCE_AHEAD and self.fsm.target != suspect_fix.TRUTH_ID:
                view = self._ahead_repick(view, now, pose)
            return view
        self._ahead_lost_since = None
        numbers = set(self.scorer.tracks) | set(self.fusion.scores)
        if self.suspect_source == SOURCE_AHEAD:
            # 위험도 기록이 없는 트랙(= 아무 사건도 안 낸 정상 차)도 후보다.
            numbers |= set(self.track_states)
        views = [self._view(n, now, pose) for n in numbers]
        picked = choose(views, self.suspect_source, self.ahead_min_speed)
        # **위험도는 올랐는데 대상이 안 잡히는 이유를 남긴다.** 실측에서 룰이 위험도 34~44 를
        # 내는데도 관찰이 안 열린 적이 있는데(2026-09-25), 상태 줄의 `위험 0` 만으로는 추종
        # 범위 밖인지 · 표본이 없는지 · 문턱 아래인지 가릴 수가 없었다.
        if picked is None:
            risky = [v for v in views if v.risk > 0.0]
            if risky:
                top = max(risky, key=lambda v: v.risk)
                # **어느 관문에 걸렸는지 대라.** 「밖」만으로는 앞 거리인지 옆 거리인지 방향인지
                # 가릴 수가 없어 두 번 헛짚었다(2026-09-25).
                st = self.track_states.get(top.track_id)
                where = '위치 모름'
                if st is not None and pose is not None:
                    dx, dy = st.x - pose.x, st.y - pose.y
                    hx, hy = math.cos(pose.yaw), math.sin(pose.yaw)
                    ahead_m = dx * hx + dy * hy
                    side_m = -dx * hy + dy * hx
                    speed = math.hypot(st.vx, st.vy)
                    turn = (math.degrees(math.atan2(st.vy, st.vx) - pose.yaw) + 180.0) % 360.0 - 180.0
                    where = (f'자차 기준 앞 {ahead_m:+.0f} m · 옆 {side_m:+.1f} m · '
                             f'속도 {speed:.1f} m/s · 방향차 {turn:+.0f}°')
                self.get_logger().info(
                    f'대상 못 고름 — 위험도 있는 트랙 {len(risky)}개 · 최고 #{top.track_id} '
                    f'{top.risk:.0f} · 추종범위 {"안" if top.followable else "밖"} · '
                    f'갭 {"-" if top.gap_m is None else f"{top.gap_m:.0f} m"} · {where}',
                    throttle_duration_sec=3.0)
        return picked

    def on_feature_tick(self):
        """트랙별 **차선 기준** 관측값을 낸다 — 이상주행 AI 입력 (S15P21A205-205).

        AI 가 쓰는 7 피처는 전부 차선 기준인데 `/perception/tracks` 는 맵 좌표만 준다.
        그 변환을 여기서 한 번만 한다 — 판단 노드가 이미 같은 값을 위험도에 쓰고 있어서
        (`risk.py`), AI 가 따로 계산하면 같은 트랙을 두 곳이 다르게 본다.

        **인지 트랙이 늙었으면 아무것도 내지 않는다.** 지난 값을 계속 내면 AI 시계열에
        멈춘 차가 생긴다.
        """
        if self.pub_feature is None or self.lanes is None or self.pose is None:
            return
        now = time.monotonic()
        if self.tracks_at is None or now - self.tracks_at > TRACKS_FRESH_SEC:
            return
        msg = TrackFeatureArray()
        msg.header.stamp = (self.tracks_stamp if self.tracks_stamp is not None
                            else self.get_clock().now().to_msg())
        msg.header.frame_id = 'map'
        msg.ego_x, msg.ego_y = float(self.pose.x), float(self.pose.y)
        msg.ego_heading_rad = float(self.pose.yaw)
        msg.ego_speed_mps = float(self.pose.v)
        for number, st in self.track_states.items():
            if not number:
                continue                        # 번호 없는 검출은 시계열을 못 만든다
            heading = math.atan2(st.vy, st.vx) if (st.vx or st.vy) else None
            found = self.lanes.candidates(st.x, st.y, heading,
                                          max_lateral_m=self.risk_cfg.lane_search_m)
            lane = found[0] if found else None
            points = None
            if lane is not None:
                points = self.lanes.curve_points(lane.link, lane.s)
            f = of_track(number, st.x, st.y, st.vx, st.vy, lane,
                         speed_known=self._speed_known(number, now), curve_points=points)
            msg.tracks.append(_feature_msg(f))
        self.pub_feature.publish(msg)

    def _speed_known(self, number, now):
        """번호가 충분히 이어져 속도를 믿을 만한가 — 위험도와 같은 기준."""
        seen = self.track_seen.get(number)
        return seen is not None and (float(now) - seen[0]) >= self.velocity_known_sec

    def _followable(self, number):
        """그 트랙이 지금 순찰 경로 앞 추종 범위 안인가. 재연결 후보를 거르는 데 쓴다."""
        state = self.track_states.get(number)
        if state is None or self.points is None or self.pose is None:
            return False
        return follow_view(self.points, self.closed, DEFAULT_SPACING, self.hint,
                           state.x, state.y, state.vx, state.vy, self.target_cfg) is not None

    def _view(self, number, now, pose):
        """트랙 하나의 Suspect — 최종 위험도(AI 결합) · 근거 종류 · 경로 앞 추종 범위 · 갭 · 차로 변경 수."""
        if number == suspect_fix.TRUTH_ID:
            return self._truth_view(now, pose)
        track = self.scorer.tracks.get(number)
        rule, codes = (0.0, []) if track is None else (track.risk(now), track.codes(now))
        risk, codes, _ = self.fusion.fuse(now, number, rule, codes)
        follow = None
        state = self.track_states.get(number)
        fresh = self.tracks_at is not None and now - self.tracks_at <= TRACKS_FRESH_SEC
        ahead = self.suspect_source == SOURCE_AHEAD
        forced = self._hint_forced and number == self.fsm.target
        if forced and self._fix_miss:
            fresh = False                   # SUSPECT 자리에 없다 — 이 틱은 대상을 못 본 것으로 둔다(_suspect_guard)
        if fresh and state is not None and pose is not None and self.points is not None                 and (risk > 0.0 or ahead or forced):
            # **관찰 문턱을 넘은 트랙에는 옆 거리 · 방향 관문을 넓힌다.** 이상주행일수록 추종
            # 범위에서 빠지던 것이 관찰이 안 열리던 원인이었다(TargetConfig 주석 · 2026-09-25
            # 실측에서 위험도 100 인 트랙이 `추종범위 밖` 으로 후보에서 빠졌다).
            follow = follow_view(self.points, self.closed, DEFAULT_SPACING, self.hint,
                                 state.x, state.y, state.vx, state.vy, self.target_cfg,
                                 relaxed=forced or risk >= self.fsm.observe.observe_risk)
        if ahead and follow is not None:
            # **추종 범위 안일 때만 바닥값을 준다.** 모든 트랙에 주면 길가 구조물까지 위험도를
            # 갖게 되어 상태 기계가 엉뚱한 것을 쫓는다. 룰이 이미 더 높게 봤으면 그쪽이 이긴다.
            risk = max(risk, self.ahead_risk)
        # 앞차 모드는 속도로 후보를 거른다(움직이는 것만). 갓 잡힌 번호의 속도는 잡음이라 —
        # 정지 물체가 한두 프레임 2 m/s 넘게 나온다 — 번호가 velocity_known_sec 이어지기 전에는
        # 0 으로 내서 후보에서 뺀다. 위험도가 같은 기준으로 속도를 믿는 것과 맞춘다.
        along = 0.0 if follow is None else follow.along_speed
        # 앞차 모드 후보 — **사람 아님 · 번호가 ahead_min_age 넘게 이어짐.** 길가 구조물도 자차가
        # 지나가며 보이는 면이 바뀌면 속도가 2 m/s 넘게 튀어 잡히고, 5 s 뒤 놓치며 SAFE-05 ABORT 로
        # 차가 선다(2026-09-22 KIAPI 직선 — 앞차가 135 m 밖인데 (354, -390) · (640, -706) 에서 두 번).
        #   번호 나이     잡음 번호는 수명 중앙값 0.2 s 라 2 s 를 못 넘긴다. 레이더 번호(0.3 s 유지)도 여기서
        #                걸러진다 — 인지 융합이 짝지어진 물체에 LiDAR 번호를 잇고부터는 출처를 볼 필요가 없다.
        #   차량 분류 안 봄  LiDAR 는 24 m 뒤에서 본 앞차의 높이를 못 재 OBSTACLE 로 낸다(프로브 장애물 1142) —
        #                차량만 받으면 진짜 앞차가 빠진다. 사람만 뺀다.
        seen = self.track_seen.get(number)
        age = 0.0 if seen is None else now - seen[0]
        if ahead and (not self._speed_known(number, now)
                      or age < self.ahead_min_age
                      or self.track_class.get(number) == TrackedObject.CLASS_PEDESTRIAN):
            along = 0.0
        return Suspect(track_id=number, risk=risk, codes=evidence_kinds(codes), followable=follow is not None,
                       gap_m=None if follow is None else follow.gap,
                       lane_changes=0 if track is None else track.lane_changes,
                       along_speed=along)

    def _keep_target(self, now):
        """대상 번호 잡기 · 놓기와 **대상 차로 변경 따라가기**.

        **관찰(OBSERVE · REPORT)에서는 1회까지, 추적(TRACKING · HANDOVER)에서는 제한 없이**
        따라간다 — 명세 08 의 SAFE-06 은 관찰·추적을 가리지 않고 1회인데, 그러면 **차로를 두 번
        바꾸며 달아나는 차를 못 쫓는다.** 확정된 의심 차량을 쫓는 것이 추적의 목적이므로 그 구간
        에서는 푼다(2026-09-24 · 명세 이탈 — ICD 97 에 적는다). 관찰 단계는 아직 확정 전이라
        그대로 1회다 — 지나가는 차를 따라 차로를 옮겨 다니면 순찰이 흐트러진다.
        """
        target = self.fsm.target
        if not target:
            self._hint_forced = False
        if target and self.keeper.target != target:
            self.keeper.start(target, self.track_states.get(target), now)
            self.lane_done = 0
        elif not target and self.keeper.target:
            self.keeper.clear()
            self.lane_done = 0
        s = self.suspect
        if not target or s is None or s.track_id != target:
            return
        moved = s.lane_changes - self.fsm.lane_base
        if moved <= self.lane_done:
            # 「대상이 차로를 안 바꿨다」와 「바꿨는데 우리가 못 셌다」를 가른다. 성공 로그만
            # 있으면 0회일 때 단서가 없다(2026-09-24).
            self.get_logger().info(
                f'대상 #{target} 차로 변경 누적 {s.lane_changes} − 기준 {self.fsm.lane_base} '
                f'= {moved} · 따라간 것 {self.lane_done} (더 늘어야 요청한다)',
                throttle_duration_sec=5.0)
            return
        chasing = self.fsm.state in (State.TRACKING, State.HANDOVER)
        if not chasing and moved > 1:
            return                          # 관찰 중에는 1회까지만 따라간다
        track = self.scorer.tracks.get(target)
        side = 'left' if track is not None and track.lane_change_side > 0 else 'right'
        self.pub_lane.publish(String(data=side))
        self.lane_done = moved
        self.get_logger().info(
            f'대상 #{target} 차로 변경 {moved}회째 — 제어에 차선 변경 {side} 요청 '
            f'({"추적 — 제한 없음" if chasing else "관찰 — 1회까지"})')

    def _plan_route(self, pose):
        if self.route_error:
            return                          # 다시 해도 같은 곳에서 막힌다
        relaid = self.course_code           # 관제가 고른 코스를 돌다가 자세로 다시 까는 것이면 그 번호
        yaw_deg = math.degrees(pose.yaw)
        try:
            # 기동 코스(route_code)가 표에 있고 자차가 그 코스 위면 순환 탐색 없이 곧바로 그 코스다 — 상암에서는
            # 탐색이 출발 링크에 따라 수십 s 걸린다(route.FIND_LOOP_MAX_STEPS). 코스 밖이면 지금처럼 만들고
            # _course_step 이 그 코스까지 길을 낸다.
            planned = self._plan_course_here(pose, yaw_deg) or plan_route(
                self.map_name, self.mgeo_dir, start_link=self.start_link, pose=(pose.x, pose.y, yaw_deg))
        except RouteError as exc:
            self.route_error = f'경로 생성 실패: {exc}'
            self.get_logger().error(
                f'{self.route_error} — map_name · start_link 를 확인하고, 맵 파일이 없으면 '
                'mgeo_dir 파라미터나 EAGLEEYE_MGEO_DIR 로 MgeoData 디렉터리를 지정할 것')
            return
        if planned is None:
            self.get_logger().warn(
                f'({pose.x:.1f}, {pose.y:.1f}) heading {yaw_deg:.1f}° 근처에 진행 방향이 '
                '맞는 링크가 없다 — 차량을 도로 위 진행 방향으로 둘 것',
                throttle_duration_sec=5.0)
            return

        self.patrol_chain = list(planned[1]['chain'])
        self.patrol_closed = bool(planned[1]['closed'])
        if relaid and planned[1].get('link_source') != 'route_code':
            # 관제가 고른 코스를 돌다가 자세로 다시 깔았다(복귀 중 자차 링크를 못 구함) — 그 코스로 다시 갈아탄다.
            # 코스 표로 곧바로 깐 경우(_plan_course_here)는 이미 그 코스라 다시 요청하지 않는다.
            self._course_request, self.course_code = relaid, ''
        try:
            self.link_map = LinkMap(self.map_name, self.mgeo_dir or None)
        except (OSError, ValueError) as exc:
            self.link_map = None
            self.get_logger().warn(f'링크 맵을 못 읽었다: {exc} — 대상이 코스를 벗어나도 따라가지 않는다')
        self._adopt_route(planned[0], planned[1], 'patrol', '코스')
        self._build_lanes()
        self._build_geo()

    # ── 경로 전환 (S15P21A205-163) ──────────────────────────
    def _adopt_route(self, points, info, kind, label):
        """이 경로를 따라간다 — 점 · 순환 여부 · chain 을 바꾸고 제어 노드에 알린다.

        hint 를 0 으로 되돌린다. 경로가 통째로 바뀌면 직전 인덱스는 뜻이 없고,
        nearest_offset 은 20 m 를 넘으면 전역 재탐색하므로 처음부터 찾으면 된다.
        """
        self.points, self.closed = points, info['closed']
        self.chain, self.route_kind, self.hint = list(info['chain']), kind, 0
        self.pub_route.publish(String(data=json.dumps(
            {'kind': kind, 'closed': bool(info['closed']), 'chain': self.chain},
            ensure_ascii=False)))
        # 제어 노드도 같은 형식으로 찍는다. 두 줄이 다르면 서로 다른 경로를 보고 있다.
        self.get_logger().info(f'{label} {describe_route(self.points, info)}')
        problem = seam_problem(info)
        if problem:
            self.get_logger().error(f'{problem}. 그 지점에서 경로 이탈 ABORT 가 난다')

    def _ego_link(self, pose):
        """자차가 올라가 있는 링크. 차로 색인이 없거나 도로 밖이면 ''."""
        if self.lanes is None or pose is None:
            return ''
        found = self.lanes.candidates(pose.x, pose.y, pose.yaw)
        return found[0].link if found else ''

    def _target_link(self):
        """대상이 올라가 있는 링크. 위험도가 이미 재 둔 값을 쓴다 — 없으면 ''. 참값 대상이면 참값 자리로 찾는다."""
        if self.fsm.target == suspect_fix.TRUTH_ID:
            st = self._truth_state(time.monotonic())
            if st is None or self.lanes is None:
                return ''
            moving = math.hypot(st.vx, st.vy) >= self.risk_cfg.min_speed_mps
            found = self.lanes.candidates(st.x, st.y, math.atan2(st.vy, st.vx) if moving else None,
                                          max_lateral_m=self.risk_cfg.lane_search_m)
            # 차로 변경 가상 링크(`X-Y`)보다 가장 가까운 본 링크를 먼저 — 가상 링크는 차로 경계에서 잡힌다(chase.real_link).
            real = [c.link for c in found if '-' not in c.link]
            return real[0] if real else (found[0].link if found else '')
        track = self.scorer.tracks.get(self.fsm.target)
        ref = None if track is None else track.ref
        return '' if ref is None else ref.link

    def _route_step(self, now, pose):
        """대상이 순찰 코스를 벗어났으면 경로를 다시 깔고, 추적이 끝나면 코스로 돌아온다.

        **좌표가 아니라 링크 목록으로 바꾼다.** 판단과 제어는 각자 경로를 만들기 때문에
        (route.plan_route) 둘이 다른 경로를 보면 제어는 멀쩡히 따라가는데 판단이 경로
        이탈로 ABORT 한다. 같은 chain 을 같은 build_chain 에 넣어야 글자 그대로 같은
        경로가 된다.
        """
        if self.link_map is None or self.chain is None or pose is None:
            return
        if self.fsm.state in FOLLOWING and self.fsm.target:
            if self.chase.enabled:
                self._chase_step(now, pose)
        elif self.route_kind != 'patrol' or self.chain != self.patrol_chain:
            # 추적을 꺼도 복귀는 돈다. **순찰 코스가 바뀌었는데 아직 옛 코스를 도는 것**도 여기서 새 코스로
            # 간다 — 관찰 · 추적 중에 관제가 고른 코스를 들였는데 추적 경로를 깔지 않아(대상이 코스 위)
            # 경로 종류가 patrol 로 남은 경우다. 전에는 대상을 놓아도 옛 코스를 영영 돌았다(2026-09-26 검토).
            self._back_step(now, pose)

    def _chase_step(self, now, pose):
        """대상 링크가 지금 경로에 없으면 거기까지 길을 내 따라간다(chase.plan_chase).

        **관문마다 흔적을 남긴다.** 전에는 여기서 조용히 반환해서, 추적 경로가 한 번도 안 돌아도
        로그에 아무 단서가 없었다 — 대상 링크를 못 구한 것인지, 이미 경로 위인지, 자차 링크를
        못 찾은 것인지 가릴 수가 없었다(2026-09-24).
        """
        # 차로 변경 가상 링크(`X-Y`)는 본 링크로 본다. 경로의 옆 차로도 경로 위로 본다 — 길을 다시 내면 경로가 옆 차로로
        # 비스듬히 넘어간다(chase.ChaseRules.same_road_lanes). 옆 차로 따라가기는 제어가 한다.
        link = real_link(self.link_map, self._target_link())
        if not link or on_route(self.link_map, self.chain, link, self.chase):
            self._chase_link = self._chase_cand = ''
            where = ('이미 경로 위' if link in self.chain else '경로 옆 차로') if link else '차로 참조 없음'
            self.get_logger().info(
                f'추적 관문 — 대상 #{self.fsm.target} 링크 {link or "못 구함"} · {where}', throttle_duration_sec=5.0)
            return
        # **새 대상 링크는 confirm_sec 이어져야 받는다** — 대상이 차로 경계를 따라가거나 사행하면 가장 가까운 링크가 틱마다
        # 바뀌어 길을 1~4 s 마다 다시 깔았다(chase.ChaseRules.confirm_sec).
        if link != self._chase_cand:
            self._chase_cand, self._chase_cand_at = link, now
        if now - self._chase_cand_at < self.chase.confirm_sec:
            return
        if link == self._chase_link and now - self._chase_at < self.chase.retry_sec:
            return                          # 방금 본 링크다 — 길이 없었거나 이미 깔았다
        ego = self._ego_link(pose)
        if not ego:
            self.get_logger().warn(
                f'자차 링크를 못 찾았다 ({pose.x:.1f}, {pose.y:.1f}) — 추적 경로를 만들지 않는다',
                throttle_duration_sec=5.0)
            return
        # **재시도 슬롯은 길을 실제로 찾아본 뒤에 태운다.** 위에서 반환하는 틱에도 태우면
        # 자차 링크를 잠깐 못 구한 것만으로 같은 대상 링크가 retry_sec 동안 막힌다.
        self._chase_at, self._chase_link = now, link
        chain = plan_chase(self.link_map, self.chain, ego, link, self.chase)
        if chain is None:
            self.get_logger().warn(
                f'대상 #{self.fsm.target} 이 링크 {link} 로 갔지만 {ego} 에서 가는 길이 없다 — 코스를 유지한다',
                throttle_duration_sec=5.0)
            return
        self._switch(chain, 'chase', f'추적 경로 — 대상 #{self.fsm.target} 링크 {link} ·')

    def _back_step(self, now, pose):
        """추적이 끝났다 — 순찰 코스로 돌아간다(chase.plan_back).

        **자차 링크를 못 구하면 자세만으로 순찰 코스를 새로 깐다.** 전에는 여기서 조용히
        반환했다. 추적 · 복귀 경로는 **끝이 있는 길**이라, 그 끝에 선 채로 링크를 못 구하면
        (차로 색인 밖 · 도로 가장자리) 영영 못 빠져나온다 — 제어의 속도 곡선이 길 끝에서
        0 이라 brk 1.00 으로 굳는다. 2026-09-25 KIAPI 실측: `kind: chase · closed: false`
        경로를 문 채 `차로 0` 으로 20 분 넘게 서 있었다. 앞에 아무것도 없었다.

        `_plan_route` 는 차로 색인이 아니라 **자세**로 시작 링크를 고르므로(plan_route 의
        pose 경로) 이 자리에서도 코스를 다시 만들 수 있다.
        """
        ego = self._ego_link(pose)
        if not ego:
            if not self._back_lost_at:
                self._back_lost_at = now    # 잠깐 못 구한 것일 수 있다 — 조금 기다린다
                return
            if now - self._back_lost_at < BACK_REPLAN_SEC:
                return
            self._back_lost_at = 0.0
            self.get_logger().warn(
                f'복귀 중 자차 링크를 못 구한다 ({pose.x:.1f}, {pose.y:.1f}) — '
                f'끝이 있는 {self.route_kind} 경로 위라 그대로 두면 길 끝에서 선다. '
                '순찰 코스를 자세로 다시 깐다')
            self._plan_route(pose)
            return
        self._back_lost_at = 0.0
        if (self.route_kind == 'back' and ego not in self.patrol_chain
                and self.chain and self.chain[-1] in self.patrol_chain):
            # 이미 **지금의** 순찰 코스로 돌아가는 중이다. 복귀 경로 끝이 코스 밖이면(가는 도중 관제가 다른 코스를
            # 골랐다) 그 끝에서 서게 되므로 새 코스로 다시 낸다(2026-09-26 검토).
            return
        if now < self._back_retry_at:
            return                          # 방금 길이 없었다 — 매 틱 BFS 를 되풀이하지 않는다
        # 링크 수 상한은 코스 전환과 같게 넓힌다 — 추적 중에 관제가 고른 코스는 멀 수 있다(상암 57~61 링크).
        found = plan_back(self.link_map, self.chain, self.patrol_chain, ego, max_links=COURSE_SWITCH_MAX_LINKS)
        if found is None:
            self._back_retry_at = now + COURSE_RETRY_SEC
            if self.route_kind != 'back' or self.chain[-1] not in self.patrol_chain:
                self.get_logger().warn(f'{ego} 에서 순찰 코스로 가는 길이 없다 — 지금 경로를 유지한다',
                                       throttle_duration_sec=5.0)
            return
        chain, kind = found
        self._switch(chain, kind, '코스 복귀 —' if kind == 'patrol' else '코스로 돌아가는 경로 —')

    def _course_step(self, now, pose):
        """관제가 고른 순찰 경로(route_code)로 순찰 코스를 바꾼다 — 코스 표(course_table)에 있는 chain 이 새 코스다.

        코스 위에 있으면 곧바로 그 코스로, 밖이면 **코스의 아무 링크까지** 길을 내 올라탄다 — 추적이 끝나고 코스로
        돌아가는 것과 같은 길(plan_back)이다. 길이 코스 복귀보다 멀 수 있어 링크 수 상한만 넓힌다.
        추적 · 복귀 중이면 순찰 코스만 바꿔 둔다 — 끝나면 복귀가 새 코스로 간다.
        **모르는 번호면 지금 코스를 유지한다** — 관제와 표가 어긋났다고 순찰이 멈추면 안 된다.
        """
        code = self._course_request
        if not code or now < self._course_retry_at:
            return
        if code == self.course_code:
            self._course_request = ''
            self.get_logger().info(f'순찰 경로 {code} — 이미 그 코스를 돈다')
            return
        course = self.courses.get(code)
        if course is None:
            self._course_request = ''
            self.get_logger().warn(
                f"순찰 경로 {code} 가 코스 표에 없다({', '.join(self.courses.codes()) or '표 없음'}) — 지금 코스를 유지한다")
            return
        if self.link_map is None or self.chain is None or pose is None:
            return                          # 첫 코스가 서기 전이다 — 다음 틱에 다시 본다
        problem = self.courses.check(self.link_map).get(code)
        if problem:
            self._course_request = ''
            self.get_logger().error(f'순찰 경로 {code} 를 쓸 수 없다 — {problem}. 지금 코스를 유지한다')
            return
        if (self.fsm.state in FOLLOWING and self.fsm.target) or self.route_kind != 'patrol':
            self._adopt_course(course)      # 추적 · 복귀가 끝나면 _back_step 이 새 코스로 간다
            return
        ego = self._ego_link(pose)
        if not ego:
            self._course_retry_at = now + COURSE_RETRY_SEC      # 차로 색인 밖 — 잠깐일 수 있다
            self.get_logger().warn(f'순찰 경로 {code} — 자차 링크를 못 구해 {COURSE_RETRY_SEC:g} s 뒤 다시 본다',
                                   throttle_duration_sec=5.0)
            return
        if list(self.chain) == list(course.chain):
            self._adopt_course(course)      # 이미 그 코스를 돈다(자리에서 만든 코스가 표의 코스와 같다)
            return
        found = plan_back(self.link_map, self.chain, course.chain, ego, max_links=COURSE_SWITCH_MAX_LINKS)
        if found is None:
            self._course_request = ''
            self.get_logger().warn(f'{ego} 에서 순찰 경로 {code} 로 가는 길이 없다 — 지금 코스를 유지한다')
            return
        self._adopt_course(course)
        chain, kind = found
        self._switch(chain, kind, f'순찰 경로 {code} ({course.name}) —' if kind == 'patrol'
                     else f'순찰 경로 {code} 로 가는 길 —')

    def on_panel_route(self, msg):
        """관리 패널이 짠 순찰 경로 — 받아 두기만 한다. 검사 · 코스 표 등록은 틱에서(_panel_step).

        같은 글은 한 번만 받는다 — 두 QoS 로 구독하고, 패널이 같은 경로를 다시 보낼 수 있다.
        """
        text = msg.data or ''
        if not text or text in self._panel_seen:
            return
        self._panel_seen[text] = None
        while len(self._panel_seen) > PANEL_SEEN:
            self._panel_seen.popitem(last=False)
        self._panel_inbox.append(text)

    def _panel_step(self):
        """받아 둔 관리 패널 경로 한 건을 코스 표에 올린다 — 링크 맵이 선 뒤에(첫 코스를 깐 뒤).

        받지 않는 경로는 이유를 로그에 남기고 지금 코스를 유지한다(panel_route 모듈 설명). 지금 도는 코스의 번호가
        새로 오면 새 chain 으로 다시 갈아탄다 — 그 밖의 번호는 관제 순찰 시작이 고를 때 쓴다.
        """
        if not self._panel_inbox or self.link_map is None:
            return
        text = self._panel_inbox.popleft()
        try:
            routes = panel_route.parse(text)
        except ValueError as exc:
            self.get_logger().error(f'관리 패널 경로를 읽을 수 없다 — {exc}: {text[:120]!r}')
            return
        for route in routes:
            try:
                course, notes = panel_route.to_course(route, self.link_map, self.map_name)
            except ValueError as exc:
                self.get_logger().error(f'관리 패널 경로를 받지 않는다 — {exc}. 지금 코스를 유지한다')
                continue
            replaced = self.courses.add(course)
            self.get_logger().info(
                f"관리 패널 경로 {course.code} ({course.name}) — 링크 {len(course.chain)}"
                f"{' · 파일의 같은 번호를 덮음' if replaced else ''}{''.join(' · ' + n for n in notes)}")
            if course.code == self.course_code:
                # 지금 도는 코스가 바뀌었다 — 새 chain 으로 다시 갈아탄다.
                self._course_request, self.course_code, self._course_retry_at = course.code, '', 0.0

    def _plan_course_here(self, pose, yaw_deg):
        """기동 코스(route_code)가 표에 있고 자차가 그 코스 위면 → (points, info). 아니면 None.

        start_link 파라미터를 주었으면 그것이 먼저다 — 손으로 정한 시작을 덮지 않는다.
        """
        course = self.courses.get(self._course_request) if self._course_request and not self.start_link else None
        if course is None:
            return None
        try:
            link = pick_start_link(pose.x, pose.y, yaw_deg, map_name=self.map_name, mgeo_dir=self.mgeo_dir)
        except (OSError, ValueError, KeyError) as exc:
            raise RouteError(f'{self.map_name}: {exc}') from exc
        if link not in course.chain:
            self.get_logger().info(f'기동 코스 {course.code} — 자차 링크 {link or "없음"} 가 코스 밖이다. '
                                   '자리에서 코스를 만든 뒤 그 코스까지 길을 낸다')
            return None
        try:
            points, info = build_chain(course.chain, map_name=self.map_name, closed=True, mgeo_dir=self.mgeo_dir)
        except (OSError, ValueError, KeyError, RuntimeError) as exc:
            raise RouteError(f'{self.map_name}: 코스 {course.code} — {exc}') from exc
        info['link_source'] = 'route_code'
        self.course_code, self._course_request = course.code, ''
        self.get_logger().info(f'기동 코스 {course.code} ({course.name}) — 자차 링크 {link} 가 코스 위다')
        return points, info

    def _adopt_course(self, course):
        """표의 코스를 순찰 코스로 삼는다 — 경로는 바꾸지 않는다(부르는 쪽이 바꾼다)."""
        self.patrol_chain, self.patrol_closed = list(course.chain), True
        self.course_code, self._course_request = course.code, ''
        self.get_logger().info(f'순찰 코스 → {course.code} ({course.name}) · 링크 {len(course.chain)}')

    def _load_courses(self):
        """맵의 순찰 코스 표. 없거나 틀리면 빈 표 — 순찰은 첫 pose 에서 만든 코스로 돈다."""
        path = str(self.get_parameter('courses.file').value or '')
        if not path:
            try:
                from ament_index_python.packages import get_package_share_directory
                config = os.path.join(get_package_share_directory('eagleeye_decision'), 'config')
            except (ImportError, LookupError, ValueError):
                config = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config')
            path = course_default_path(config, self.map_name)
        try:
            table = CourseTable.load(path, self.map_name)
        except (OSError, ValueError) as exc:
            self.get_logger().error(f'순찰 코스 표를 못 읽었다: {exc} — 관제가 고른 경로를 따르지 못한다')
            return CourseTable(self.map_name)
        return table

    def _switch(self, chain, kind, label):
        """chain 으로 경로를 바꾼다. 순환은 순찰 코스뿐이다 — 추적 · 복귀 경로는 끝이 있는 길이다."""
        if list(chain) == self.chain:
            self.route_kind = kind
            return
        loop = kind == 'patrol' and self.patrol_closed
        try:
            points, info = build_chain(chain, map_name=self.map_name, closed=loop,
                                       mgeo_dir=self.mgeo_dir or None, lm=self.link_map)
        except (OSError, ValueError, KeyError, RuntimeError) as exc:
            self.get_logger().error(f'경로를 만들지 못했다: {exc} — 지금 경로를 유지한다')
            return
        self._adopt_route(points, info, kind, label)

    def _build_lanes(self):
        """위험도가 쓸 차로 색인 — 경로와 같은 맵 폴더로 만든다. 실패해도 경로 · ABORT 판정은 그대로 간다."""
        folder = os.path.join(self.mgeo_dir or MGEO, self.map_name)
        try:
            self.lanes = LaneIndex(folder)
        except (OSError, ValueError) as exc:
            self.get_logger().error(f'차로 색인 실패 ({folder}): {exc} — 위험도 사건을 세지 않는다')
            return
        # 색인 전에 만든 트랙은 링크 이어짐을 모른다. 그때는 차로 후보가 없어 센 것도 없으니 새로 시작한다.
        self.scorer = RiskScorer(self.risk_cfg, self.risk_weights, self.lanes.connected)
        text = f'차로 색인 — 링크 {len(self.lanes.links)} · 차선 {len(self.lanes.bounds)}'
        if self.lanes.bounds:
            self.get_logger().info(text)
        else:
            self.get_logger().warn(f'{text} — lane_boundary_set.json 이 없어 차로 안쪽을 모른다. 위험도 사건을 세지 않는다')

    def _build_geo(self):
        """관제 사건 위경도에 쓸 맵 원점 — MGeo global_info.json. 못 읽으면 위경도를 0 으로 낸다."""
        folder = os.path.join(self.mgeo_dir or MGEO, self.map_name)
        try:
            self.geo = MapGeo.from_mgeo(folder)
        except (OSError, ValueError) as exc:
            self.get_logger().warn(f'맵 원점을 못 읽었다 ({folder}): {exc} — 관제 사건 위경도를 0 으로 낸다')
            return
        lat, lon = self.geo.map_to_wgs84(0.0, 0.0)
        self.get_logger().info(f'맵 원점 — UTM {self.geo.zone}N · 위경도 {lat:.6f}, {lon:.6f}')

    def _heading_error(self, pose):
        """자차 yaw 와 가장 가까운 경로점의 진행 방향 차이 (°, −180~180). 복귀 합류 판정에 쓴다."""
        n = len(self.points)
        i = self.hint
        j = (i + 1) % n if self.closed else min(i + 1, n - 1)
        if j == i:
            i = max(i - 1, 0)
        (x0, y0), (x1, y1) = self.points[i], self.points[j]
        path_yaw = math.atan2(y1 - y0, x1 - x0)
        return math.degrees((pose.yaw - path_yaw + math.pi) % (2.0 * math.pi) - math.pi)

    # ── 출력 ────────────────────────────────────────────────
    def _publish(self, decision):
        stamp = self.get_clock().now().to_msg()
        s = self.suspect

        state = PatrolState()
        state.header.stamp = stamp
        state.state = int(decision.state)
        state.abort_reason = decision.abort_reason
        state.hold_reason = decision.hold_reason
        # OBSERVE · REPORT 는 대상, 아니면 따라갈 수 있는 트랙 가운데 위험도가 가장 높은 것(없으면 0).
        state.target_id = int(decision.target_id or (s.track_id if s is not None else 0))
        state.risk_score = float(s.risk if s is not None else 0.0)
        state.observe_elapsed = float(decision.observe_elapsed)
        self.pub_state.publish(state)

        target = FollowTarget()
        target.header.stamp = stamp
        target.mode = int(decision.mode)
        # FOLLOW 에서만 대상 번호를 싣는다. desired_gap · desired_speed 는 0 — 제어 노드 공격성 단계 차두시간 · 최소 갭을 쓴다.
        target.target_id = int(decision.target_id) if decision.mode == Mode.FOLLOW else 0
        self.pub_target.publish(target)

    def _report_event(self, before, after, pose, now):
        """관제 사건 — REPORT 에 들어가면 REPORT, TRACKING 동안 UPDATE, HANDOVER 에 들어가면 HANDOVER. 대상을 놓으면 닫는다.

        안전 ABORT · 추종 포기로 놓으면 같은 번호로 ABORT 를 내고, 기각 · 인계 · 순찰 정지(관제 명령)는 닫기만 한다 — 백엔드가 이미
        닫았다. SAFE-07 로 OBSERVE 에 내려가도 사건은 열어 두고, 같은 대상을 다시 보고하면 같은 번호를 쓴다(백엔드 멱등 등록).
        """
        was = State.PATROL if before is None else before.state
        if after.state == State.REPORT and was != State.REPORT:
            if self.event_id is None or self.event_target != after.target_id:
                self.event_id = events.new_event_id()
            self.event_target = after.target_id
            self._publish_event(events.REPORT, pose, now)
        elif self.event_id is None:
            return
        elif after.state in FOLLOWING:
            self.event_target = after.target_id or self.event_target      # 번호 다시 잇기 — 같은 사건이다
            if after.state == State.HANDOVER and was != State.HANDOVER:
                self._publish_event(events.HANDOVER, pose, now)
            elif after.state == State.TRACKING and now - self._event_sent_at >= self.event_update_sec:
                self._publish_event(events.UPDATE, pose, now)
        else:
            if was != State.HANDOVER and after.cause != 'command':
                self._publish_event(events.ABORT, pose, now)
            self.event_id, self.event_target = None, 0

    def _publish_event(self, kind, pose, now):
        number = self.event_target
        # 참값 대상이면 자리는 참값, 위험도 · 근거는 SUSPECT 자리의 인지 트랙(_truth_pair)에서 가져온다.
        truth = number == suspect_fix.TRUTH_ID
        scored = self._truth_pair if truth else number
        track = self.scorer.tracks.get(scored) if scored else None
        s = self.suspect
        if s is not None and s.track_id == number:
            risk = s.risk
        else:
            risk = 0.0 if track is None else track.risk(now)
        rule = [] if track is None else track.contributions(now)
        target = self._truth_state(now) if truth else (self.track_states.get(number) or self.keeper.last)
        e = events.build(kind, self.event_id, number, risk, target, None if pose is None else (pose.x, pose.y),
                         self.geo, self.fusion.evidence(now, scored, rule) if scored else rule)
        msg = SuspectEvent()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.event_id, msg.event_type, msg.track_id = e.event_id, e.event_type, e.track_id
        msg.risk_score = e.risk_score
        msg.suspect_lat, msg.suspect_lon = e.suspect_lat, e.suspect_lon
        msg.suspect_heading, msg.suspect_speed = e.suspect_heading, e.suspect_speed
        msg.patrol_lat, msg.patrol_lon = e.patrol_lat, e.patrol_lon
        msg.evidence_codes, msg.evidence_values = e.evidence_codes, e.evidence_values
        self.pub_event.publish(msg)
        self._event_sent_at = now
        if kind == events.UPDATE:
            return                                  # 1 s 마다라 로그로 남기지 않는다(WSL 로그 한 줄 92 ms)
        self.get_logger().info(
            f"사건 {events.NAMES[kind]} #{number} — 위험도 {e.risk_score:.1f} · 근거 {'·'.join(e.evidence_codes) or '-'} · "
            f'대상 {e.suspect_lat:.6f}, {e.suspect_lon:.6f} · 사건 {e.event_id[:8]}')

    def _log_transition(self, before, after, pose):
        if after.state == State.ABORT:
            # 명세 §3.7 — ABORT 는 마지막 위치·시각·방향을 남긴다. 관제로 보내는 것은
            # comm 몫이라 여기서는 로그에 남긴다(시각은 로그 머리에 찍힌다).
            where = ('인지 pose 없음' if pose is None else
                     f'위치 ({pose.x:.2f}, {pose.y:.2f}) · heading '
                     f'{math.degrees(pose.yaw):.1f}° · v {pose.v:.2f} m/s')
            last = self.keeper.last
            if after.abort_reason.startswith('SAFE-05') and last is not None:
                where += f' · 대상 마지막 자리 ({last.x:.2f}, {last.y:.2f})'
            self.get_logger().error(f'ABORT — {after.abort_reason} · {where}. 차를 세운다')
            return
        old = '시작' if before is None else _name(before)
        detail = f' — {after.detail}' if after.detail else ''
        self.get_logger().info(f'판단 {old} → {_name(after)}{detail}')

    def _report(self, decision, pose, now):
        if self.points is None:
            route = f"경로 없음 ({self.route_error or '생성 대기'})"
        elif self.offset is None:
            route = '이탈 -'
        else:
            route = f'이탈 {self.offset:4.2f} m'
        speed = 'v -' if pose is None else f'v {pose.v:5.2f} m/s'
        detail = f' · {decision.detail}' if decision.detail else ''
        self.get_logger().info(f'[{_name(decision)}] {route} · {speed} · {self._risk_text(now)}{detail}'
                               f'{self._target_text()}')

    def _target_text(self):
        # ' · 대상 #17 (712.3, -566.1) · SUSPECT 와 1.2 m' — 대상을 따라가는 동안. 기록과 맞대 같은 차였는지 가린다.
        target = self.fsm.target
        if not target:
            return ''
        if target == suspect_fix.TRUTH_ID:
            st = self._truth_state(time.monotonic())
            where = '끊김' if st is None else f'({st.x:.1f}, {st.y:.1f}) · {math.hypot(st.vx, st.vy):.1f} m/s'
            pair = f' · 인지 짝 #{self._truth_pair}' if self._truth_pair else ' · 인지 짝 없음'
            return f' · 대상 SUSPECT 참값 {where}{pair}'
        st = self.track_states.get(target)
        where = '안 보임' if st is None else f'({st.x:.1f}, {st.y:.1f})'
        return f' · 대상 #{target} {where}' + (f' · {self._fix_text}' if self._fix_text else '')

    def _risk_text(self, now):
        """'위험 #12 34 (LANE_TOUCH·LANE_CROSS) · 갭 31 m · 트랙 8 · 움직임 2 · 차로 1'. 트랙이 안 왔으면 '트랙 끊김'."""
        s = self.suspect
        if s is None or s.risk <= 0.0:
            text = '위험 0'
        else:
            track = self.scorer.tracks.get(s.track_id)
            why = '·'.join(track.codes(now)) if track is not None else ''
            gap = '' if s.gap_m is None else f' · 갭 {s.gap_m:.0f} m'
            text = f'위험 #{s.track_id} {s.risk:.0f} ({why}){gap}'
        if not self.tracks_in:
            return f'{text} · 트랙 끊김'
        self.tracks_in = 0
        tracks = self.scorer.tracks.values()
        return (f'{text} · 트랙 {len(tracks)} · 움직임 {sum(t.moving for t in tracks)} · '
                f'차로 {sum(t.acquired for t in tracks)}')


def _name(decision):
    """'PATROL·HOLD (경로 없음)' · 'OBSERVE·FOLLOW #12' 같은 한 줄 이름."""
    text = f'{decision.state.name}·{decision.mode.name}'
    if decision.target_id:
        text += f' #{decision.target_id}'
    reason = decision.abort_reason or decision.hold_reason
    return f'{text} ({reason})' if reason else text


def _feature_msg(f):
    """`lane_feature.LaneFeature` → ROS 메시지. 필드 이름이 1:1 이다."""
    m = TrackFeature()
    m.track_id = int(f.track_id)
    m.lane_id = str(f.lane_id)
    m.lateral_m = float(f.lateral_m)
    m.speed_long_mps = float(f.speed_long_mps)
    m.speed_lat_mps = float(f.speed_lat_mps)
    m.heading_error_rad = float(f.heading_error_rad)
    m.curvature_1pm = float(f.curvature_1pm)
    m.left_half_m = float(f.left_half_m)
    m.right_half_m = float(f.right_half_m)
    m.lane_valid = bool(f.lane_valid)
    m.speed_valid = bool(f.speed_valid)
    m.curvature_valid = bool(f.curvature_valid)
    return m


def main(args=None):
    # 브리지 5 · 계기판 6 · 제어 7 · 인지 8 · 기록기 9 · 판단 10 · MORAI 경계 12.
    # 겹치면 나중에 뜨는 쪽이 죽는다.
    dds_env.claim_participant_index(dds_env.INDEX_DECISION)
    rclpy.init(args=args)
    node = None
    try:
        node = DecisionNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001
        # Ctrl+C 에서 rclpy 는 컨텍스트부터 내린다. 그 사이에 돈 타이머의 publish 가
        # "publisher's context is invalid" 로 던진다(2026-09-13 실측). 종료 중이면
        # 삼키고, 아니면 진짜 오류이므로 올린다.
        if rclpy.ok():
            raise
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
