"""순찰차 제어 노드 — ROS 2 진입점.

  구독  /perception/pose · /perception/tracks       ←  eagleeye_perception
        /decision/target · /decision/state          ←  eagleeye_decision
        /ground_truth/ego · /ground_truth/objects   ←  eagleeye_morai_io  (use_gt 일 때만)
        /ground_truth/traffic_lights                ←  eagleeye_morai_io  신호 정지 (traffic_light.enabled)
        /control/lane_change_request  std_msgs/String  ←  시험 도구     차선 변경 요청 (lane_change.enabled)
  발행  /control/cmd  eagleeye_msgs/ControlCmd      →  eagleeye_morai_io  30 Hz

**이 노드는 MORAI 를 모른다**(명세 03 §2.4-(7) · 요구사항 SIM-21). 스로틀 · 브레이크 ·
조향각(rad, 좌측 +)을 /control/cmd 로 내면 eagleeye_morai_io 의 morai_io_node 가 시뮬레이터
전송 규약을 붙여 보낸다. 제어권 인수(AUTO_MODE · 기어 D)와 반납도 그쪽이 한다 — 이 노드는
고쳐 가며 몇 분에 한 번씩 다시 띄우는데, 그때마다 기어를 풀었다 걸 이유가 없다.

**이 노드는 센서를 직접 보지 않는다.** 측위·LiDAR 클러스터링·레이더 추적은
eagleeye_perception 의 perception_node 로 옮겼다. 한 노드에 같이 두면 제어를
고칠 때마다 인지가 함께 재시작되고, 값이 이상할 때 제어 탓인지 인지 탓인지
가릴 수 없다. 여기 남는 것은 경로계획·제어뿐이다.

**참값은 기본으로 보지 않는다**(use_gt: false — 명세 07 GT 사용 규칙). 켜면 인지가 끊긴
동안 참값으로 주행하고, 인지 pose 와 참값의 차이(측위 오차)를 상태 줄에 찍는다. 인지 없이
제어만 볼 때 켠다.

**경로 이탈·과속 ABORT 는 판단 노드(eagleeye_decision)가 판정한다.** 이 노드는
/decision/target 의 mode 가 PATROL · RETURN 이고 최신일 때만 주행한다(decision_gate.py). RETURN 이면
천천히(return.max_speed_mps) 앞보기 거리를 늘려(return.min_lookahead_m) 경로에 다시 붙는다 — 합류 판정은
판단 노드 몫이다.
제동은 여기서 건다 — 판단 지령이 끊기거나 HOLD 일 때, pose 나 객체 출처가 끊겼을 때
_hold 가 브레이크를 실어 보낸다. 판단 노드가 죽어도 차는 서고, 이 노드가 죽으면
morai_io_node 가 /control/cmd 끊김(0.5 s)으로 제동한다.

**방향지시등도 여기서 정한다**(S15P21A205-94). 경로를 만들 때 교차로 좌·우회전 · 차선 변경 구간을
계산해 두고(eagleeye_common.turn_signal), 명령마다 경로 위 위치로 찾은 방향을 ControlCmd.turn_signal 에
싣는다 — 제동 명령에도 싣는다. 판단 상태가 ABORT 면 비상등이다. 시뮬레이터에 켜는 것은 morai_io_node 몫이다.

**신호 교차로에서는 정지선 앞에 선다**(S15P21A205-100). 경로를 만들 때 MGeo 에서 신호가 물린 링크의 시작점을
정지선으로 구해 두고(route info['stop_lines']), 매 틱 경로 위 위치 · 속도 · 받은 신호 상태로 넘어도 되는지
본다(driving/signal_gate.py). 넘으면 안 되면 앞범퍼가 정지선 앞에 서도록 목표 속도를 묶는다(driver.execute
speed_cap). 신호 상태는 지금 morai_io_node 가 시뮬레이터에서 읽어 /ground_truth/traffic_lights 로 낸다 — 이 노드가
운영 경로에서 구독하는 유일한 참값이다. 카메라 인지가 신호를 내면 traffic_light.topic 만 바꾼다. 끊긴 신호는
넘으면 안 되는 색으로 본다.

**주행 공격성은 파라미터 driving.aggressiveness(1 매우 보수 ~ 5 매우 공격)로 고르고 주행 중에도 바꾼다**
(S15P21A205-128). 추월 · 회피 · 차선 변경 · 추종 기준치 표는 driving/aggressiveness.py 에 있고, 단계가 바뀌면 표를
통째로 바꿔 끼운다. 주행 중 바꿔서 반영되는 파라미터는 이것 하나다 — 나머지는 기동 때 한 번 읽는다.

**차선 변경도 여기서 한다**(S15P21A205-129). 경로를 만들 때 MGeo 옆 차로 · 흰색 점선 구간을 구해 두고(route
info['lane_spans']), 요청(시험용 /control/lane_change_request · 추월 · 회피)이 오면 방향지시등 → 옆 차로 점유 확인(인지
트랙만) → 지역 경로를 코사인 램프로 옆 차로에 민다(driving/lane_change.py · Driver.execute lateral_offset). 판단 ABORT ·
경로 복귀(RETURN) · 인지 트랙이 끊긴 동안은 경로 차로로 바로 되돌린다.

**느린 앞차는 추월한다**(S15P21A205-130). 지금 차로 앞차가 목표 속도(주행기의 ACC 전 속도)보다 공격성 단계 속도차 이상
느린 채 지속 시간이 지나면 차선 변경에 'left' 를 요청하고, 앞지르면 'return' 을 요청한다(driving/overtake.py). 앞 정지선 ·
교차로 · 추적 대상(FollowTarget.target_id, SAFE-03) · 추월 거리 부족이면 시작하지 않는다.

**경로를 막고 선 물체는 피한다**(S15P21A205-131). 경로 차로를 막는 트랙이 서 있으면 차로 안에서 비껴갈 옆 거리를 차선 변경
옆 거리에 더하고, 차로 안에서 안 되면 차선 변경을 요청한다. 둘 다 안 되면 ACC 가 선다(driving/avoidance.py). 신호 정지선
앞 대기 줄과 보행자는 피하지 않는다. 선 물체는 추월이 아니라 회피가 맡는다.

**대상 차량 추종(FOLLOW)도 여기서 한다**(S15P21A205-98). 판단 지령이 FOLLOW 면 target_id 트랙을 경로 좌표로 옮겨 갭을
재고 목표 속도 상한만 바꾼다(driving/follow.py) — **차간은 모드가 정한다**(2026-09-22): 순찰 15 m · THW 1.2 s,
추적 5 m · THW 0.45 s. 추적 동안에는 대상을 벤더 ACC 목록에서 빼고 추종 제어가 홀로 맡는다(_acc_tick). 횡방향은
순찰 경로 그대로이고 추월 · 회피를 새로 시작하지 않는다. 대상이 follow.lost_sec 넘게 안 보이면 **마지막 상한을 그대로 들고 달리며 다시 찾는다(서지도, 튀어 나가지도 않는다)**
(2026-09-22). 5 s 가 지나면 판단이 SAFE-05 로 ABORT 한다. SAFE-02 위반
시간은 상태 줄에 찍고, ABORT 판정은 판단 노드 몫이다.

경로는 **첫 pose 를 받은 자리**에서 만든다(`eagleeye_common.route.plan_route`). 판단 노드와
주행 기록기도 같은 함수로 만드므로, 경로 규칙을 바꿀 때는 그 함수만 고친다.
고정 CSV 를 쓰면 차량 위치·방향이 경로와 어긋나 조향이 처음부터 포화된다.

QoS — /control/cmd 는 ICD §(4) 제어 지령 프로파일(RELIABLE · VOLATILE · depth 1)로 낸다.
인지 · 참값 토픽은 SensorData 로 받는다 — 발행 쪽이 그 프로파일이라 RELIABLE 로 구독하면
아예 매칭이 되지 않는다.

**상태 줄은 제어 틱과 다른 스레드에서 찍는다.** 리포가 /mnt/c(WSL 9P)에 있으면 rclpy 로그
한 줄이 호출 위치를 찾느라 파일을 조회해 92 ms 걸린다(/tmp 에서는 0.28 ms · 2026-09-14 실측).
한 스레드에서 돌리면 1 초마다 제어 틱 2~3 개가 밀려 /control/cmd 가 28.8 Hz 로 떨어졌다.
조회 동안 GIL 이 풀리므로 콜백 그룹을 나눠 두 스레드로 돌린다 — 같은 조건의 시험 노드에서
27.90 → 30.00 Hz, 최대 간격 245 → 40 ms. 방향지시등 전환 로그도 같은 이유로 상태 줄 스레드가 찍는다.
"""

import collections
import dataclasses
import json
import math
import threading
import time

import rclpy
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import IntegerRange, ParameterDescriptor, SetParametersResult
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import String

from eagleeye_msgs.msg import (ControlCmd, FollowTarget, PatrolState, TrackedObject,
                               TrackedObjectArray, TrafficLightArray)

from eagleeye_common import dds_env, suspect_fix, turn_signal
from eagleeye_common.lane_spans import summarize as summarize_lane_spans
from eagleeye_common.odometry import planar_pose
from eagleeye_common.route import (DEFAULT_SPACING, RouteError, build_chain, describe_route,
                                   nearest_offset, plan_route, seam_problem)

from .decision_gate import MODE_FOLLOW, MODE_NAMES, MODE_PATROL, MODE_RETURN, STATE_ABORT, STATE_NAMES, DecisionGate
from .driving import aggressiveness
from .driving.driver import Driver
from .driving.follow import FollowConfig, FollowController
from .driving.lane_change import STATE_NAMES as LANE_STATE_NAMES
from .driving.lane_change import IDLE as LANE_IDLE
from .driving.lane_change import KEEP as LANE_KEEP
from .driving.lane_change import RETURN_SIGNAL as LANE_RETURN_SIGNAL
from .driving.lane_change import SHIFT as LANE_SHIFT
from .driving.lane_change import SIGNAL as LANE_SIGNAL
from .driving.lane_change import LaneChange, LaneChangeConfig
from .driving.chase_lane import ChaseLane
from .driving.chase_lock import TRUTH_LANE_LAT_M, ChaseLock, truth_body_gap, truth_brake, truth_decel_brake
from .driving.lane_occupancy import OccupancyConfig, Track
from .driving.avoidance import STATE_NAMES as AVOID_STATE_NAMES
from .driving.avoidance import IDLE as AVOID_IDLE
from .driving.avoidance import AvoidConfig, Avoidance, find_obstacle
from .driving.overtake import STATE_NAMES as OVERTAKE_STATE_NAMES
from .driving.overtake import IDLE as OVERTAKE_IDLE
from .driving.overtake import Lead, Overtake, OvertakeConfig, find_lead
from .driving.path_frame import PathFrame
from .driving.aeb import Aeb, AebConfig
from .driving.aeb import text as aeb_text
from .driving.crosswalk_gate import CrosswalkConfig, CrosswalkGate
from .driving.crosswalk_gate import summarize as summarize_crosswalks
from .driving.signal_gate import TURN_NAMES, SignalConfig, SignalGate, color_name, summarize
from .vendor.admodule.object_info import ObjectInfo
from .vendor.admodule.vehicle_state import VehicleState

# 인지 결과 토픽. 이름은 노드 간 계약이라 perception_node 와 글자 그대로 같아야
# 한다(토픽 ICD §(3)). 패키지가 갈려 상수를 공유할 자리가 없어 양쪽에 적는다.
TOPIC_POSE = '/perception/pose'
TOPIC_TRACKS = '/perception/tracks'

# 참값 토픽. morai_io_node 가 MORAI 참값을 인지 결과와 같은 타입(SI 단위)으로 바꿔 낸다.
# use_gt 일 때만 구독한다.
TOPIC_GT_EGO = '/ground_truth/ego'
TOPIC_GT_OBJECTS = '/ground_truth/objects'

# 신호 상태(S15P21A205-100) — traffic_light.topic 의 기본값. 지금은 morai_io_node 가 시뮬레이터 신호 상태를 낸다.
# 카메라 인지가 신호를 내게 되면 파라미터로 /perception/traffic_lights 를 준다.
TOPIC_TRAFFIC_LIGHTS = '/ground_truth/traffic_lights'

# 차선 변경 요청(S15P21A205-129) — lane_change.request_topic 의 기본값. 시험 도구가 std_msgs/String 으로 left · right ·
# return · cancel 을 낸다. 추월 · 회피 기동은 노드 안에서 LaneChange 를 바로 부른다. 토픽 ICD 반영은 S15P21A205-97.
TOPIC_LANE_CHANGE_REQUEST = '/control/lane_change_request'
QOS_LANE_CHANGE_REQUEST = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                     durability=DurabilityPolicy.VOLATILE)
# 판단 상태가 이 가운데 하나면 **대상을 쫓는 중**이다 — 추월이 그 대상만은 건드리지 않는다
# (SAFE-03, driving/overtake.py). 여기서 추적을 빼면 자기 대상을 추월하게 되니 빼지 말 것.
OBSERVE_STATES = (PatrolState.STATE_OBSERVE, PatrolState.STATE_REPORT,
                  PatrolState.STATE_TRACKING, PatrolState.STATE_HANDOVER)
# 판단 상태가 이 가운데 하나면 차로 변경 1회 제한(SAFE-06)을 센다 — **관찰 단계뿐이다.**
# 추적(TRACKING · HANDOVER)에서는 세지 않는다. 확정된 의심 차량이 차로를 두 번 바꾸며 달아나면
# 따라가야 하는데, 1회 제한을 걸면 그 자리에서 못 쫓는다(2026-09-24 · 명세 이탈 · ICD 97).
LANE_LIMIT_STATES = (PatrolState.STATE_OBSERVE, PatrolState.STATE_REPORT)
# 판단 상태가 이 가운데 하나면 '추적 중'이다 — 차간 · ACC 기준이 추적 쪽으로 바뀐다(2026-09-22 결정).
CHASE_STATES = (PatrolState.STATE_TRACKING, PatrolState.STATE_HANDOVER)
# 추적 대상이 이만큼 넘게 앞에 있을 때만 차로 점유에서 뺀다 — 나란히 있으면 옆으로 밀고 들어가지 않게 센다.
# 6.0 이었을 때는 추적 차간(4 m + 0.3 s · v ≈ 5.5 m)이 늘 그 안이라 **대상이 제 차로를 막아** 따라 옮기지 못했다
# (2026-09-26 검토 — '앞 8 m 미만이면 무조건 막힘'). 앞범퍼보다 이만큼 앞이면 뒤에 붙어 들어가는 것이다.
CHASE_TARGET_CLEAR_M = 2.0
# 대상을 따라 옮길 때 이 거리(앞범퍼 기준, m)보다 앞의 트랙은 옆 차로 점유로 세지 않는다 — 점유 검사의 '앞' 구역 시작과 같다.
CHASE_FRONT_ZONE_M = 3.0
# 트랙 자리를 지금 시각으로 밀 때 믿는 나이 상한(s). 넘으면 밀지 않는다 — 시계가 어긋났거나 너무 낡았다.
TRACK_AGE_MAX_SEC = 1.5
# AI 카메라 융합(camera_fusion:=true)을 켜면 /perception/tracks 는 **전방 카메라에 잡힌 차뿐**이고 LiDAR · 레이더 트랙은
# 이 토픽으로 밀려난다. 대상은 AI 트랙으로 쫓되 옆 차로 점유 · ACC · AEB 는 둘을 합쳐 본다 — AI 트랙만 보면 옆 · 뒤의 차를
# 못 봐 차선을 바꾸다 옆 차에 끼어든다(2026-09-26 검토). 번호는 출처마다 따로 매겨지므로 LEGACY_ID_OFFSET 을 더해 가른다.
TOPIC_TRACKS_LEGACY = '/perception/tracks_legacy'
LEGACY_ID_OFFSET = 1_000_000
LEGACY_FRESH_SEC = 0.5
# 융합 트랙의 자리는 **차 중심**이다(eagleeye_ai vehicle_center) — 레이더 · LiDAR 는 보이는 뒷면이다. 추종 차간은 뒷면까지라
# 반 차 길이를 뺀다. 안 빼면 차간을 2.5 m 길게 알아 그만큼 더 붙는다.
FUSED_SOURCE = 'camera_lidar_fused'
FUSED_CENTER_TO_REAR_M = 2.5
# 대상 자리에서 이만큼 안의 트랙은 **같은 차의 중복**으로 본다. 인지가 한 차를 LiDAR · 레이더로 따로 내면 번호가
# 다르다 — 번호로만 빼면 중복(radar#233)이 남아 ACC 가 붙지 못하게 하고 차선 변경을 막았다(2026-09-25 KIAPI 실측:
# 대상 #230 을 따라 왼쪽으로 옮기려는데 `막힘 — 앞 radar#233 16 m`).
CHASE_DUP_RADIUS_M = 4.0
# 추월 중 앞차 번호가 사라지면 예측 자리에서 이만큼 안의 경로 차로 트랙을 같은 차로 잇는다 (m).
OVERTAKE_RELINK_M = 12.0
# 옆 차로 점유 수치 가운데 파라미터로 여는 것. front_m · length_m 은 traffic_light.front_m · vehicle.length_m 을 쓴다.
OCCUPANCY_PARAMS = ('band_m', 'side_margin_m', 'rear_range_m', 'unknown_rear_m')
# 이만큼 넘게 안 보인 트랙 번호는 처음 본 시각을 잊는다(초).
TRACK_FORGET_SEC = 5.0

# 제어 명령(ICD §(3)). QoS 는 morai_io_node 의 구독 프로파일과 같게 둔다(ICD §(4) 제어 지령).
# 지난 명령이 늦게 뜬 morai_io_node 에 배달되면 안 되므로 TRANSIENT_LOCAL 을 쓰지 않는다.
TOPIC_CONTROL_CMD = '/control/cmd'
QOS_CONTROL_CMD = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)

# 판단 노드 지령·상태(ICD §(3)). QoS 는 판단 노드의 발행 프로파일과 같게 둔다(ICD §(4)).
# 구독 쪽이 더 엄격하면 매칭이 안 되고, 증상은 '판단 지령 없음' 한 줄뿐이다.
TOPIC_DECISION_TARGET = '/decision/target'
# 판단 노드가 내려보내는 지금 따라갈 경로 — MGeo 링크 번호 목록(S15P21A205-163).
# 좌표가 아니라 링크 목록이라 이쪽에서 정지선 · 방향지시등 · 차선 변경 구간을 똑같이 다시 만든다.
TOPIC_DECISION_ROUTE = '/decision/route'
QOS_DECISION_ROUTE = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
TOPIC_DECISION_STATE = '/decision/state'
QOS_DECISION_TARGET = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.VOLATILE)
QOS_DECISION_STATE = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
# 시연 SUSPECT 참값 위치(eagleeye_common.suspect_fix) — 지난 위치가 늦게 뜬 노드에 배달되면 안 된다.
QOS_SUSPECT_FIX = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)

# 입력이 이 시간 넘게 없으면 끊긴 것으로 본다. 인지가 끊기면 제동하고(use_gt 면 참값으로
# 물러서고), 참값까지 끊기면 제어를 멈춘다. 멈춰 버린 pose 를 계속 믿고 달리는 쪽이
# 어느 경우든 훨씬 위험하다 — 참값 입력에도 같은 창을 적용한다.
PERCEPTION_STALE_SEC = 2.0

# 경로 생성 재시도 간격(초). pick_start_link 는 link_set.json 을 통째로 읽고
# 전 링크를 훑으므로(실측 K-City 0.6 초) 제어 주기마다 부를 수 없다.
ROUTE_RETRY_SEC = 2.0
# 첫 pose 뒤 판단 경로(/decision/route)를 이만큼 기다렸다가 스스로 코스를 만든다(초). 판단이 코스 표(route_code)로
# 곧바로 까는 상암에서, 제어가 같은 자리의 순환 탐색을 수십 s 돌며 차를 세워 두었다(2026-09-26 실측 — 판단은 코스를
# 깔았는데 제어 명령 0 Hz · 감시제동). 판단 없이 제어만 띄우면 이만큼 늦게 출발한다.
DECISION_ROUTE_WAIT_SEC = 10.0

# TrackedObject.classification → admodule ObjectInfo.type.
# 두 값 체계가 다르다. admodule 은 0 사람 · 1,2 차량 · 3 신호등이라,
# classification 을 그대로 넘기면 LiDAR 가 내는 OBSTACLE(3) 이 신호등으로 읽혀
# AdaptiveCruiseControl 이 그 객체를 통째로 건너뛴다 — 장애물이 없는 것이 된다.
# 참값 객체(/ground_truth/objects)도 같은 타입으로 오므로 이 표 하나로 옮긴다.
ADMODULE_TYPE = {
    TrackedObject.CLASS_PEDESTRIAN: 0,
    TrackedObject.CLASS_VEHICLE: 1,
    TrackedObject.CLASS_OBSTACLE: 2,
    # 분류를 못 한 것도 차량과 같은 취급으로 둔다. 사람(0)으로 올리면 ACC 가
    # 추가 감속(-5 m/s)까지 얹는데, 레이더·LiDAR 만으로는 대부분이 UNKNOWN 이라
    # 노이즈 하나마다 급감속하게 된다.
    TrackedObject.CLASS_UNKNOWN: 2,
}
ADMODULE_TYPE_DEFAULT = 2


def _target_xy(tracks, target):
    """추적 대상 트랙의 맵 좌표 — 못 찾으면 None. 같은 차의 중복 트랙을 자리로 가려낼 때 쓴다."""
    for t in tracks:
        if t.id == target:
            return t.x, t.y
    return None


def track_age_sec(obj, msg, now):
    """이 트랙 자리가 몇 초 전 것인가 — 받기까지 걸린 전송 시간 + 발행할 때 이미 지난 측정 나이.

    인지는 예측하지 않고 센서가 잡은 시각의 자리를 그대로 낸다. 자차는 지금 시각으로 외삽하므로 그대로 쓰면
    움직이는 대상이 `속도 × 나이` 만큼 가깝게 보인다 — 레이더(새것) · LiDAR(0.14~0.77 s 늦음) 자리가 한 번호에
    번갈아 붙어 추종 갭이 1 s 사이 4 ↔ 14 m 로 튀었다(2026-09-26 KIAPI 실측, 참값 갭 중앙 13.8 m).
    레거시 인지의 measurement_age_ms 는 메시지에서 가장 새 센서 기준이라, LiDAR 에만 잡힌 트랙은 lidar_age_ms 로 본다.
    두 노드 모두 ROS 시계를 쓴다 — 전송 시간이 음수 · 0.5 s 넘음이면 시계가 다른 것으로 보고 빼지 않는다.
    """
    pub = msg.published_at.sec + msg.published_at.nanosec * 1e-9
    transit = now - pub if pub > 0.0 else 0.0
    if not 0.0 <= transit <= 0.5:
        transit = 0.0
    age_ms = float(obj.measurement_age_ms)
    if obj.source == 'lidar' and msg.lidar_age_ms >= 0.0:
        age_ms = max(age_ms, float(msg.lidar_age_ms))
    age = age_ms * 1e-3 if 0.0 <= age_ms <= TRACK_AGE_MAX_SEC * 1e3 else 0.0
    return transit + age


def _now_xy(obj, age):
    """트랙 자리를 지금 시각으로 민다 — 속도를 믿을 수 있을 때만."""
    if age <= 0.0 or not obj.velocity_valid:
        return obj.position.x, obj.position.y
    return obj.position.x + obj.velocity.x * age, obj.position.y + obj.velocity.y * age


def track_to_object_info(obj, age=0.0, id_offset=0):
    """eagleeye_msgs/TrackedObject → admodule ObjectInfo.

    Driver.execute() 가 ObjectInfo 목록을 기대해서 필요하다. ObjectInfo.velocity
    는 속력 스칼라(m/s)인데 TrackedObject.velocity 는 맵 좌표계 벡터라 크기를 낸다.
    name 에는 출처를 남긴다 — 이상한 객체가 잡혔을 때 어느 센서 경로를 봐야
    하는지 알 수 있어야 한다. age(s)를 주면 자리를 그만큼 지금 쪽으로 민다(track_age_sec).
    id_offset 은 다른 출처의 번호와 겹치지 않게 더한다(LEGACY_ID_OFFSET).
    """
    v = obj.velocity
    x, y = _now_xy(obj, age)
    return ObjectInfo(
        x=x,
        y=y,
        velocity=math.hypot(v.x, v.y),
        object_type=ADMODULE_TYPE.get(obj.classification, ADMODULE_TYPE_DEFAULT),
        name=f'{obj.source or "track"}#{obj.id + id_offset if obj.id else 0}')


def _pedal(value):
    """페달값을 0~1 로 자른다. 유한하지 않으면 그대로 둔다 — morai_io_node 가 제동으로 바꾼다.

    max(0.0, min(1.0, nan)) 은 1.0 이라, 여기서 자르면 NaN 이 전 스로틀이 되어 나간다.
    """
    value = float(value)
    return max(0.0, min(1.0, value)) if math.isfinite(value) else value


def _sum_offsets(first, second):
    """차선 변경 옆 거리 함수와 차로 안 비껴가기 옆 거리 함수를 더한 함수. 앞쪽이 없으면 뒤쪽 그대로."""
    if first is None:
        return second
    return lambda ahead: first(ahead) + second(ahead)


def _signal_text(cmd, v, s):
    """신호 정지 판정 한 줄 — '신호 C119BS010024(직진) 적 — 적색 · 정지선 38.2 m 앞 · v 8.10 m/s · 상한 7.9 m/s'."""
    stop = cmd.stop
    turn = TURN_NAMES.get(stop.turn, stop.turn or '방향 없음')
    cap = '' if cmd.speed_cap_mps is None else f' · 상한 {cmd.speed_cap_mps:.1f} m/s'
    return (f'신호 {stop.light_id}({turn}) {color_name(cmd.color)} — {cmd.reason} · '
            f'정지선 {cmd.distance_m:.1f} m 앞 · v {v:.2f} m/s{cap} (경로 {s:.0f} m)')


class ControlNode(Node):

    def __init__(self):
        super().__init__('control_node')

        self.declare_parameter('control.rate_hz', 30.0)
        self.declare_parameter('map_name', 'R_KR_PG_K-City')
        self.declare_parameter('mgeo_dir', '')
        # 순찰 경로 시작 링크. 비우면 첫 pose 에서 고른다(route.plan_route).
        self.declare_parameter('start_link', '')
        # 순찰 목표 속도 상한. **도로 제한속도를 따르지 않는다** — MGeo 링크 max_speed 는 읽지 않고 우리가 정한
        # 값으로 달린다(2026-09-16 결정, 명세 SAFE-01 에서 벗어남). 맵을 바꿔도 이 값만 바꾸면 된다.
        self.declare_parameter('max_velocity_kmh', 40.0)
        # 속도 프로파일(S15P21A205-160) — 곡선 횡가속도 · 곡선 앞 감속도 · 목표 속도 미리보기 · 곡률 창.
        self.declare_parameter('speed.lateral_accel_mps2', 1.47)
        # 추적 중 속도 프로파일 — 앞차 속도를 따라가게 곡선 횡가속 · 상한을 넓힌다(driving/driver.py). 0 이면 순찰 것 그대로.
        self.declare_parameter('speed.chase_lateral_accel_mps2', 0.0)
        self.declare_parameter('chase_max_velocity_kmh', 0.0)
        # 추적 중 정속 스로틀(목표 m/s 당) — 속도 PID 가 사실상 P 라 생기는 차간 정상 오차를 없앤다(driving/driver.py).
        self.declare_parameter('speed.chase_hold_throttle_per_mps', 0.0)
        self.declare_parameter('speed.decel_limit_mps2', 2.0)
        self.declare_parameter('speed.preview_sec', 1.0)
        self.declare_parameter('speed.curve_window', 25)
        # 속도 추종 PID(driving/pid.py). p_gain 0.075 는 목표와 8 m/s 차이가 나도 스로틀을 0.62 밖에
        # 안 준다 — 직선에서 상한까지 못 올라간다(2026-09-16 K-City 실측: 스로틀 0.9 이상인 틱 4%).
        self.declare_parameter('speed.p_gain', 0.075)
        self.declare_parameter('speed.i_gain', 0.0001)
        self.declare_parameter('speed.d_gain', 0.025)
        # Pure Pursuit 앞보기 — lfd = gain × 속도(최소 · 최대 사이). 0.45 로 낮춰 보았으나
        # 실측이 더 나빠져 0.65 를 쓴다(근거는 control.yaml 주석).
        self.declare_parameter('steer.lookahead_gain', 0.65)
        # 하한 2.0 → 4.0 (S15P21A205-252) — 저속에서 앞보기가 2 m 에 걸려 사행했다(근거는 control.yaml 주석).
        self.declare_parameter('steer.min_lookahead_m', 4.0)
        self.declare_parameter('steer.max_lookahead_m', 30.0)
        # 이보다 느리면 조향을 새로 내지 않고 직전 값을 든다 — 선 채로 감기지 않게. 0 이면 끈다.
        self.declare_parameter('steer.hold_speed_mps', 0.5)
        # 차량 제원 — 순찰차(GV70)의 gRPC GetVehicleSpec 실측값. 이 노드는 시뮬레이터에 묻지
        # 않으므로, 차종을 바꾸면 morai_io_node 가 기동할 때 찍는 '차량 제원' 줄과 맞춘다.
        self.declare_parameter('vehicle.wheelbase_m', 2.845)
        self.declare_parameter('vehicle.max_steering_deg', 35.58)
        self.declare_parameter('vehicle.length_m', 4.667)
        # 참값(/ground_truth/*) 구독 — 명세 07 use_gt. 켜면 인지가 끊긴 동안 참값으로 달린다.
        self.declare_parameter('use_gt', False)
        # /decision/target 이 이 시간(초) 넘게 끊기면 제동한다(decision_gate.py).
        self.declare_parameter('decision.timeout_sec', 1.0)
        # 인지 장애물을 경로 위로 볼 경로 중심선 거리(m) — driver.execute 주석.
        self.declare_parameter('acc.sensor_corridor_m', 1.6)
        # 벤더 ACC 차두시간(초) — 모드로 가른다(_acc_tick). 안전거리는 ego_v·time_gap + 5 m 라
        # **추종 목표(max(15, 1.2·v))보다 커지면 ACC 가 먼저 걸려** 부드러운 갭 제어가 묻힌다(control.yaml 주석).
        self.declare_parameter('acc.time_gap_sec', 0.8)
        self.declare_parameter('acc.chase_time_gap_sec', 0.45)
        # 벤더 ACC 이득 — 목표 속도를 `자차 속도 − (velocity_gain·속도차 + distance_gain·거리오차)` 로 낸다.
        self.declare_parameter('acc.velocity_gain', 0.5)
        self.declare_parameter('acc.distance_gain', 0.3)
        # 인지 pose 파이프라인 지연(초). 도착 뒤 나이에 더해 pose 를 앞으로 당긴다(_predicted_perc_pose).
        self.declare_parameter('localization.latency_sec', 0.05)
        # 경로 복귀(RETURN) 주행 — 목표 속도 상한(m/s) · Pure Pursuit 앞보기 하한(m).
        self.declare_parameter('return.max_speed_mps', 3.0)
        self.declare_parameter('return.min_lookahead_m', 8.0)
        # 긴급제동(S15P21A205-166). 판정 수치는 driving/aeb.AebConfig 필드와 1:1 이다.
        for field in dataclasses.fields(AebConfig):
            self.declare_parameter(f'aeb.{field.name}', field.default)
        # 횡단보도(S15P21A205-165). 판정 수치는 driving/crosswalk_gate.CrosswalkConfig 필드와 1:1 이다.
        for field in dataclasses.fields(CrosswalkConfig):
            self.declare_parameter(f'crosswalk.{field.name}', field.default)
        # 신호 교차로 정지(S15P21A205-100). 판정 수치는 driving/signal_gate.SignalConfig 필드와 1:1 이다.
        self.declare_parameter('traffic_light.enabled', True)
        self.declare_parameter('traffic_light.topic', TOPIC_TRAFFIC_LIGHTS)
        for field in dataclasses.fields(SignalConfig):
            self.declare_parameter(f'traffic_light.{field.name}', field.default)
        # 주행 공격성(S15P21A205-128) — 범위(1~5)와 형은 선언이 거른다. 주행 중 바꾸면 _on_set_parameters 가 받는다.
        self.declare_parameter('driving.aggressiveness', aggressiveness.DEFAULT_LEVEL, ParameterDescriptor(
            description='주행 공격성 1(매우 보수) ~ 5(매우 공격) — 추월 · 회피 · 차선 변경 · 추종 기준치',
            integer_range=[IntegerRange(from_value=aggressiveness.LEVELS[0],
                                        to_value=aggressiveness.LEVELS[-1], step=1)]))
        # **추적 중에는 가장 공격적으로 몬다** (S15P21A205-204). 대상을 놓치지 않는 것이 먼저다 —
        # 1 단계로 쫓으면 대상이 차로를 바꿀 때 옆 차로 앞 50 m · 뒤차 TTC 6 s 를 요구해
        # SAFE-06 의 1 회 기회를 못 쓰고, 추월도 속도차 5 m/s · 8 s 를 기다린다.
        # 추적(TRACKING · HANDOVER) 동안만 이 단계를 쓰고, 벗어나면 원래 단계로 돌아온다 —
        # 관찰 · 보고는 순찰 쪽이다(2026-09-22). 0 이면 이 기능을 끈다.
        # 안전 하한은 모드가 정한다 — SAFE-02 순찰 8 m · 0.8 s, 추적 2 m · 0.2 s · 대상 추월 금지(SAFE-03) · 차로 변경 1회(SAFE-06).
        self.declare_parameter('driving.tracking_level', aggressiveness.LEVELS[-1], ParameterDescriptor(
            description='추적(TRACKING · HANDOVER) 중에 쓸 주행 공격성 — 0 이면 끄고 driving.aggressiveness 를 그대로 쓴다',
            integer_range=[IntegerRange(from_value=0, to_value=aggressiveness.LEVELS[-1], step=1)]))
        # 시연 — 추적 대상을 SUSPECT 참값 위치로 확인한다(eagleeye_common.suspect_fix · driving/chase_lock.py). 판단의
        # demo_hint 와 같이 켠다(런치 인자 demo_hint:=true). 꺼 두면 구독도 만들지 않는다.
        self.declare_parameter('chase_lock.suspect_fix', False)
        # 참값 대상(판단 번호 suspect_fix.TRUTH_ID · S15P21A205-238) — 위를 켰을 때만 쓴다. 참값은 뒤축 자리라 갭에서 뒷범퍼까지를
        # 빼고, **참값 갭 · TTC 가 문턱 아래면 AEB 와 따로 제동한다** — 추적 중 AEB 는 대상 둘레 트랙을 빼므로(_aeb_step)
        # SUSPECT 와의 마지막 방어선이 여기다. 판단 demo_hint.truth_rear_m 과 같은 값을 준다.
        self.declare_parameter('chase_lock.truth_rear_m', suspect_fix.TRUTH_REAR_M)
        self.declare_parameter('chase_lock.truth_min_gap_m', 2.0)       # 판단 SAFE-02 추적 문턱(chase_safe_gap_m)과 같다
        self.declare_parameter('chase_lock.truth_min_ttc_sec', 0.8)
        # 대상 옆 거리가 이 안이면 자차 차로 앞에 붙은 것으로 본다 — 갭이 음수(겹침)여도 제동한다(driving/chase_lock.truth_brake).
        self.declare_parameter('chase_lock.truth_lat_m', TRUTH_LANE_LAT_M)
        # 참값 대상에 붙는 속도 · 감속 제동(S15P21A205-238 · driving/follow.approach_speed · chase_lock.truth_decel_brake).
        # 먼 데서 앞차보다 5 m/s 넘게 빠르게 달려들고 SUSPECT 감속에 늦게 서 범퍼 0.5 m 까지 붙었다(2026-09-27 sc_test6).
        self.declare_parameter('chase_lock.truth_approach_decel_mps2', 2.0)    # 목표 차간에서 앞차 속도로 맞출 감속도
        self.declare_parameter('chase_lock.truth_accel_lead_mps', 2.5)         # 상한 ≤ 자차 속도 + 이만큼 — 풀 스로틀을 막는다
        self.declare_parameter('chase_lock.truth_stop_margin_m', 2.5)          # 앞차 뒤 이만큼 남기고 서도록 감속도를 잰다
        self.declare_parameter('chase_lock.truth_brake_start_mps2', 1.5)       # 필요 감속도가 이 위면 브레이크를 직접 건다
        self.declare_parameter('chase_lock.truth_brake_full_mps2', 6.0)        # 필요 감속도가 이만큼이면 브레이크 1.0
        # 차선 변경(S15P21A205-129). 수치는 driving/lane_change.LaneChangeConfig 필드 · OCCUPANCY_PARAMS 와 1:1 이다.
        self.declare_parameter('lane_change.enabled', True)
        self.declare_parameter('lane_change.request_topic', TOPIC_LANE_CHANGE_REQUEST)
        # 트랙 번호가 처음 보인 뒤 이만큼 지나야 속도를 믿는다 — 인지는 처음 잡힌 검출을 속도 0 으로 낸다(뒤차 TTC).
        self.declare_parameter('lane_change.velocity_known_sec', 0.5)
        for field in dataclasses.fields(LaneChangeConfig):
            self.declare_parameter(f'lane_change.{field.name}', field.default)
        for name in OCCUPANCY_PARAMS:
            self.declare_parameter(f'lane_change.occupancy.{name}', getattr(OccupancyConfig, name))
        # 추월(S15P21A205-130) — 차선 변경이 켜져 있어야 돈다. 수치는 driving/overtake.OvertakeConfig 필드와 1:1 이다.
        self.declare_parameter('overtake.enabled', True)
        # sides · chase_sides 는 문자열 목록이라 float 로 못 읽는다 — 아래 두 곳에서 건너뛴다.
        for field in dataclasses.fields(OvertakeConfig):
            if isinstance(field.default, tuple):
                continue
            self.declare_parameter(f'overtake.{field.name}', field.default)
        # 회피(S15P21A205-131) — 차선 변경이 켜져 있어야 돈다. 수치는 driving/avoidance.AvoidConfig 필드와 1:1 이다.
        self.declare_parameter('avoidance.enabled', True)
        for field in dataclasses.fields(AvoidConfig):
            self.declare_parameter(f'avoidance.{field.name}', field.default)
        # 대상 차량 추종(S15P21A205-98) — 수치는 driving/follow.FollowConfig 필드와 1:1 이다. 목표 차두시간(thw_sec)도
        # 연다 — 2026-09-22 부터 공격성 단계가 아니라 모드(순찰 · 추적)가 차간을 정한다.
        for field in dataclasses.fields(FollowConfig):
            self.declare_parameter(f'follow.{field.name}', field.default)

        # 인지를 쓸지 말지는 파라미터로 고르지 않는다. perception_node 가 떠 있으면
        # 그쪽을 쓰고, 없으면 제동한 채 선다 — 참값으로 달리는 것은 use_gt 를 켰을 때뿐이다.

        self.rate_hz = float(self.get_parameter('control.rate_hz').value)
        if self.rate_hz <= 0.0:
            # 0 이면 create_timer 에서 ZeroDivisionError 로 노드가 통째로 죽는다.
            self.get_logger().warn(
                f'control.rate_hz 가 {self.rate_hz} 다 — 30 Hz 로 둔다')
            self.rate_hz = 30.0
        self.latency_sec = float(self.get_parameter('localization.latency_sec').value)
        self.use_gt = bool(self.get_parameter('use_gt').value)
        self.return_speed = float(self.get_parameter('return.max_speed_mps').value)
        self.return_lookahead = float(self.get_parameter('return.min_lookahead_m').value)
        self.signal_enabled = bool(self.get_parameter('traffic_light.enabled').value)
        self.signal_cfg = SignalConfig(**{
            field.name: float(self.get_parameter(f'traffic_light.{field.name}').value)
            for field in dataclasses.fields(SignalConfig)})
        # enabled 만 bool 이고 나머지는 거리 · 속도 · 시간이다(S15P21A205-166).
        self.aeb = Aeb(AebConfig(**{
            field.name: (bool(self.get_parameter(f'aeb.{field.name}').value) if field.name == 'enabled'
                         else float(self.get_parameter(f'aeb.{field.name}').value))
            for field in dataclasses.fields(AebConfig)}))
        # 회전 반경은 차량 축거로 낸다 — 파라미터를 두 곳에 두지 않는다.
        self.aeb.cfg = dataclasses.replace(
            self.aeb.cfg, wheelbase_m=float(self.get_parameter('vehicle.wheelbase_m').value))
        self.aeb_cmd = None                 # 마지막 긴급제동 판정 — 상태 줄이 쓴다
        self._aeb_on = False                # 직전 틱에 걸려 있었나 — 걸림 · 풀림을 한 번씩 찍는다
        # 참값 대상(S15P21A205-238) — 뒷범퍼 오프셋 · 최소 갭 제동 문턱(chase_lock.truth_* 주석).
        self.truth_rear_m = float(self.get_parameter('chase_lock.truth_rear_m').value)
        self.truth_min_gap_m = float(self.get_parameter('chase_lock.truth_min_gap_m').value)
        self.truth_min_ttc_sec = float(self.get_parameter('chase_lock.truth_min_ttc_sec').value)
        self.truth_lat_m = float(self.get_parameter('chase_lock.truth_lat_m').value)
        self.truth_approach = (float(self.get_parameter('chase_lock.truth_approach_decel_mps2').value),
                               float(self.get_parameter('chase_lock.truth_accel_lead_mps').value))
        self.truth_stop_margin_m = float(self.get_parameter('chase_lock.truth_stop_margin_m').value)
        self.truth_brake_start = float(self.get_parameter('chase_lock.truth_brake_start_mps2').value)
        self.truth_brake_full = float(self.get_parameter('chase_lock.truth_brake_full_mps2').value)
        self._truth_decel_on = False        # 직전 틱에 감속 제동을 걸고 있었나 — 걸림 · 풀림을 한 번씩 찍는다
        # 이번 틱 참값 대상 (앞범퍼 → 대상 뒷범퍼 m, 옆 m, 자차 진행 방향 속도 m/s, 가속도 m/s²) — _follow_step 이 채운다(truth_body_gap)
        self.truth_gap = None
        self._truth_brake_on = False        # 직전 틱에 참값 최소 갭 제동이 걸려 있었나
        # enabled 만 bool 이고 나머지는 거리 · 속도다(S15P21A205-165).
        self.crosswalk_cfg = CrosswalkConfig(**{
            field.name: (bool(self.get_parameter(f'crosswalk.{field.name}').value)
                         if field.name == 'enabled'
                         else float(self.get_parameter(f'crosswalk.{field.name}').value))
            for field in dataclasses.fields(CrosswalkConfig)})
        self.aggressiveness = int(self.get_parameter('driving.aggressiveness').value)
        self.maneuver = aggressiveness.profile(self.aggressiveness)     # 기준치 표 — 단계가 바뀌면 통째로 바꿔 끼운다
        self.tracking_level = int(self.get_parameter('driving.tracking_level').value)
        self.tracking_boost = False     # 지금 추적 단계로 올려 둔 상태인가
        self.lane_enabled = bool(self.get_parameter('lane_change.enabled').value)
        self.lane_cfg = LaneChangeConfig(**{
            field.name: float(self.get_parameter(f'lane_change.{field.name}').value)
            for field in dataclasses.fields(LaneChangeConfig)})
        self.occupancy_cfg = OccupancyConfig(
            front_m=self.signal_cfg.front_m, length_m=float(self.get_parameter('vehicle.length_m').value),
            **{name: float(self.get_parameter(f'lane_change.occupancy.{name}').value) for name in OCCUPANCY_PARAMS})
        self.velocity_known_sec = float(self.get_parameter('lane_change.velocity_known_sec').value)
        self.overtake_enabled = self.lane_enabled and bool(self.get_parameter('overtake.enabled').value)
        self.overtake_cfg = OvertakeConfig(**{
            field.name: float(self.get_parameter(f'overtake.{field.name}').value)
            if not isinstance(field.default, tuple) else field.default
            for field in dataclasses.fields(OvertakeConfig)})
        self.avoid_enabled = self.lane_enabled and bool(self.get_parameter('avoidance.enabled').value)
        self.avoid_cfg = AvoidConfig(**{
            field.name: float(self.get_parameter(f'avoidance.{field.name}').value)
            for field in dataclasses.fields(AvoidConfig)})
        self.follow = FollowController(FollowConfig(**{
            field.name: float(self.get_parameter(f'follow.{field.name}').value)
            for field in dataclasses.fields(FollowConfig)}))
        self.follow_cmd = None              # 이번 틱 추종 명령(FollowCommand). 상태 줄이 찍는다
        self.follow_lost = False            # 이번 틱에 대상을 못 봤나. 상태 줄이 찍는다(서지는 않는다)
        # 마지막으로 쓴 추종 상한(m/s). 대상을 놓친 동안 이것을 들고 간다 — FollowController.last 는
        # 대상 번호가 바뀌면 reset() 이 지워 버려서, 번호가 튀는 동안에는 쓸 수 없다(2026-09-22 실측).
        self.follow_cap = None
        self.acc_time_gap = float(self.get_parameter('acc.time_gap_sec').value)
        self.acc_chase_time_gap = float(self.get_parameter('acc.chase_time_gap_sec').value)

        self.vehicle_state = VehicleState()
        self.object_list = []
        self.last_cmd = None                # 마지막으로 낸 ControlCmd. 상태 줄이 찍는다
        self.path_hint = 0
        self.offset = 0.0
        # ── 판단 노드 지령 ──
        self.gate = DecisionGate(self.get_parameter('decision.timeout_sec').value)
        self.hold_reason = None             # 이번 틱에 판단 게이트가 막은 이유. 상태 줄이 찍는다
        self.decision_state = None          # 마지막으로 받은 PatrolState.state
        self.driver = None
        # driver 와 함께 세팅되지만 초기화는 따로 해 둔다. 둘이 항상 같이
        # 설정된다는 보장이 코드 어디에도 없어서, 가드를 하나 빠뜨리면
        # AttributeError 로 떨어진다.
        self.points = []
        self.is_closed_path = False
        self.route_error = None             # 다시 시도해도 소용없는 실패
        # 판단 노드가 내려보낸 경로(S15P21A205-163). 받은 뒤로는 스스로 코스를 다시 만들지 않는다 —
        # 두 노드가 서로 다른 경로를 보면 제어는 멀쩡히 따라가는데 판단이 경로 이탈로 ABORT 한다.
        self.route_chain = None             # 지금 따라가는 링크 목록
        # 경로 설치 잠금 — on_route(기본 콜백 그룹)와 첫 코스 생성(제어 틱)이 다른 스레드에서 돈다. 제어가 자기
        # 순환 탐색(상암 수~수십 s)을 도는 동안 판단 경로가 설치되면, 탐색이 끝나고 그 위를 덮어 두 노드가 다른
        # 길을 봤다(2026-09-26 검토 — 판단이 코스 표로 곧바로 까는 route_code 기동). 평소 제어 틱은 잡지 않는다.
        self._route_lock = threading.Lock()
        self._first_pose_at = None          # 첫 pose 를 받은 시각 — 판단 경로를 기다리는 기준(DECISION_ROUTE_WAIT_SEC)
        self.route_label = '코스'           # 로그에 찍을 이름 — '코스' · '추적 경로' · '복귀 경로'
        self._route_retry_at = 0.0          # 다음 경로 생성 시도 시각
        # ── 방향지시등 ──
        self.signal_plan = None             # 경로의 방향지시 구간(turn_signal.TurnSignalPlan)
        self.turn_signal = turn_signal.OFF  # 마지막으로 실어 보낸 번호
        self.signal_span = None             # 지금 켜 둔 구간 — 경계에서 붙들어 두는 기준(TurnSignalPlan.at)
        # (전환 시각, 이전, 이후, 이유, 경로 위 거리). 제어 틱이 쌓고 상태 줄 스레드가 찍는다.
        self.signal_events = collections.deque(maxlen=50)
        # ── 신호 정지 ──
        self.signal_gate = None             # 경로를 만들 때 세운다(SignalGate). traffic_light.enabled 가 꺼져 있으면 None
        self.crosswalk_gate = None          # 경로를 만들 때 세운다(CrosswalkGate). crosswalk.enabled 가 꺼져 있으면 None
        self.crosswalk_cmd = None           # 마지막 횡단보도 판정 — 상태 줄이 쓴다
        self._crosswalk_key = None          # 판정이 바뀌었는지 보는 열쇠
        self.light_states = {}              # 신호 id → (색 비트, 받은 시각 _now)
        self.signal_cmd = None              # 이번 틱 판정(SignalCommand). 상태 줄이 찍는다
        self._signal_key = None             # 직전 틱 (정지선, 이유) — 바뀔 때만 로그를 쌓는다
        self._stopped_line = None           # 정지선 앞에 선 것을 로그에 남긴 정지선
        # (판정 시각, 문장). 제어 틱이 쌓고 상태 줄 스레드가 찍는다.
        self.stop_events = collections.deque(maxlen=50)
        # (바뀐 시각, 이전 단계, 새 단계). 파라미터 콜백이 쌓고 상태 줄 스레드가 찍는다.
        self.level_events = collections.deque(maxlen=10)
        # ── 차선 변경 ──
        self.lane_change = None             # 경로를 만들 때 세운다(LaneChange). lane_change.enabled 가 꺼져 있으면 None
        self.path_frame = None              # 경로 좌표(PathFrame) — 트랙이 옆 차로 앞 · 옆 · 뒤 어디인지
        self.lane_cmd = None                # 이번 틱 판정(LaneCommand). 방향지시등 · 상태 줄이 읽는다
        self.lane_tracks = []               # /perception/tracks → lane_occupancy.Track
        self.track_seen = {}                # 트랙 번호 → [처음 본 시각, 마지막 본 시각] (_now)
        # ── 추월 ──
        self.overtake = None                # 경로를 만들 때 세운다(Overtake). overtake.enabled 가 꺼져 있으면 None
        self.chase_lane = ChaseLane()       # 추적 중 대상의 칼치기를 따라 차로를 옮긴다(driving/chase_lane.py)
        self.chase_lock = ChaseLock()       # 추종 대상을 번호가 아니라 물체로 쥔다(driving/chase_lock.py)
        # 시연 — SUSPECT 참값 위치(suspect_fix). None 이면 확인하지 않는다(_subscribe_decision 이 켠다).
        self.suspect_fix = None
        self.legacy_tracks, self.legacy_objects, self.legacy_at = [], [], None     # 융합을 켰을 때의 LiDAR · 레이더 트랙
        self._chase_target_ahead_m = None   # 이번 틱 대상의 앞 거리 — 차로를 옮길 때 대상을 점유에서 뺄지 가른다
        self.hazards = []                   # 경로 위 신호 정지선 · 교차로 회전 링크 시작(m) — 추월을 시작하지 않을 곳
        self.route_length = 0.0             # 웨이포인트 수 × 간격 — 순환 경로 감기
        self.follow_target_id = 0           # 마지막 /decision/target 의 target_id — SAFE-03
        # ── 회피 ──
        self.avoidance = None               # 경로를 만들 때 세운다(Avoidance). avoidance.enabled 가 꺼져 있으면 None
        self.avoid_cmd = None               # 이번 틱 판정(AvoidCommand). 상태 줄이 읽는다
        self.stop_line_s = []               # 경로 위 신호 정지선(m) — 그 앞 대기 줄은 피하지 않는다

        # ── 인지 결과 ──
        self.perc_pose_at = None            # 인지 pose 가 도착한 시각(_now)
        self.perc_pose = None               # /perception/pose 로 받은 자차 pose
        self.perc_objects = []              # /perception/tracks → ObjectInfo 목록
        self.seen = {}                      # 토픽별 마지막 수신 시각(참값 포함)
        self.gt_state = VehicleState()      # 참값(use_gt). 폴백이자 측위 오차의 기준
        self.gt_objects = []
        self.loc_error = None

        # 콜백 그룹 — 제어 틱과 구독은 한 그룹이라 차례로 돌고, 상태 줄만 따로 돈다.
        # 느린 로그가 제어 틱을 막지 않게 하려는 것이다(모듈 주석 끝 문단). 상태 줄은 값을
        # 읽기만 한다.
        self._control_group = MutuallyExclusiveCallbackGroup()
        self._report_group = MutuallyExclusiveCallbackGroup()

        self.cmd_pub = self.create_publisher(ControlCmd, TOPIC_CONTROL_CMD, QOS_CONTROL_CMD)
        self._subscribe_perception()
        self._subscribe_decision()
        if self.use_gt:
            self._subscribe_ground_truth()
        if self.signal_enabled:
            self._subscribe_traffic_lights()
        if self.lane_enabled:
            self._subscribe_lane_change_request()
        self.create_subscription(String, TOPIC_DECISION_ROUTE, self.on_route, QOS_DECISION_ROUTE)

        self.create_timer(1.0 / self.rate_hz, self.on_control_tick,
                          callback_group=self._control_group)
        self.create_timer(1.0, self.on_report_tick, callback_group=self._report_group)
        self.add_on_set_parameters_callback(self._on_set_parameters)
        self.get_logger().info(f'주행 공격성 {aggressiveness.describe(self.aggressiveness)}')
        self.get_logger().info(
            f"속도 — 상한 {self.get_parameter('max_velocity_kmh').value:g} km/h(도로 제한속도는 보지 않는다) · "
            f"곡선 횡가속도 {self.get_parameter('speed.lateral_accel_mps2').value:g} m/s² · "
            f"곡선 앞 감속 {self.get_parameter('speed.decel_limit_mps2').value:g} m/s² · "
            f"미리보기 {self.get_parameter('speed.preview_sec').value:g} s · "
            f"곡률 창 {self.get_parameter('speed.curve_window').value} · "
            f"추종 게인 P {self.get_parameter('speed.p_gain').value:g} · "
            f"앞보기 {self.get_parameter('steer.lookahead_gain').value:g}×v"
            f"({self.get_parameter('steer.min_lookahead_m').value:g}~"
            f"{self.get_parameter('steer.max_lookahead_m').value:g} m) · "
            f"정지 중 조향 유지 {self.get_parameter('steer.hold_speed_mps').value:g} m/s 미만")

    # ── 인지 구독 ───────────────────────────────────────────
    def _subscribe_perception(self):
        """perception_node 가 내놓은 결과를 받는다.

        QoS 는 SensorData(BEST_EFFORT). 발행 쪽이 그 프로파일이라 기본값
        (RELIABLE)으로 구독하면 매칭 자체가 되지 않는데, 증상은 "데이터 0건"
        뿐이라 원인을 찾기 어렵다.
        """
        q = qos_profile_sensor_data
        g = self._control_group
        self.create_subscription(Odometry, TOPIC_POSE, self.on_pose, q, callback_group=g)
        self.create_subscription(
            TrackedObjectArray, TOPIC_TRACKS, self.on_tracks, q, callback_group=g)
        # AI 카메라 융합을 켜면 LiDAR · 레이더 트랙이 여기로 온다 — 옆 · 뒤를 보는 데 같이 쓴다(TOPIC_TRACKS_LEGACY 주석).
        self.create_subscription(
            TrackedObjectArray, TOPIC_TRACKS_LEGACY, self.on_tracks_legacy, q, callback_group=g)

    # ── 참값 구독 ───────────────────────────────────────────
    def _subscribe_ground_truth(self):
        """morai_io_node 가 SI 단위로 바꿔 낸 참값을 받는다. use_gt 일 때만 부른다.

        타입이 인지 결과와 같아 읽는 코드도 같다(planar_pose · track_to_object_info).
        """
        q = qos_profile_sensor_data
        g = self._control_group
        self.create_subscription(Odometry, TOPIC_GT_EGO, self.on_gt_ego, q, callback_group=g)
        self.create_subscription(
            TrackedObjectArray, TOPIC_GT_OBJECTS, self.on_gt_objects, q, callback_group=g)
        self.get_logger().warn(
            f'use_gt — 인지가 끊긴 동안 참값({TOPIC_GT_EGO} · {TOPIC_GT_OBJECTS})으로 '
            '주행한다. 운영 경로에서는 끈다(명세 07)')

    # ── 신호 구독 ───────────────────────────────────────────
    def _subscribe_traffic_lights(self):
        """신호 상태를 받는다. 신호마다 받은 시각을 들고 있다가 SignalGate 가 나이로 끊김을 본다.

        QoS 는 SensorData — 발행 쪽(morai_io_node)이 그 프로파일이다. 지난 상태는 쓸모가 없다.
        """
        topic = self.get_parameter('traffic_light.topic').value
        self.create_subscription(TrafficLightArray, topic, self.on_traffic_lights,
                                 qos_profile_sensor_data, callback_group=self._control_group)
        self.get_logger().info(
            f'신호 상태 구독 {topic} — {self.signal_cfg.stale_sec:g} s 넘게 끊긴 신호는 '
            '넘으면 안 되는 색으로 본다')

    def on_traffic_lights(self, msg):
        # 헤더 시각이 아니라 도착 시각으로 잰다 — 발행 쪽 시계를 믿지 않는다(_fresh 주석).
        self._seen('traffic_lights')
        at = self.seen['traffic_lights']
        for light in msg.lights:
            self.light_states[light.id] = (int(light.color), at)

    # ── 차선 변경 요청 ──────────────────────────────────────
    # ── 판단 노드 경로 (S15P21A205-163) ────────────────────
    ROUTE_LABEL = {'patrol': '코스', 'chase': '추적 경로', 'back': '복귀 경로'}

    def on_route(self, msg):
        """판단 노드가 내려보낸 링크 목록으로 경로를 다시 만든다.

        같은 chain 을 같은 build_chain 에 넣으므로 두 노드가 글자 그대로 같은 경로를 본다.
        모르는 링크가 섞여 있거나 글이 깨졌으면 지금 경로를 그대로 둔다 — 경로가 없어지는
        것보다 낫다.
        """
        try:
            data = json.loads(msg.data)
            chain = [str(x) for x in data['chain']]
            closed = bool(data.get('closed', False))
        except (TypeError, ValueError, KeyError) as exc:
            self.get_logger().error(f'판단 경로를 읽지 못했다: {exc} — 지금 경로를 유지한다')
            return
        if not chain or chain == self.route_chain:
            return
        try:
            points, meta = build_chain(chain, map_name=self.get_parameter('map_name').value,
                                       closed=closed, mgeo_dir=self.get_parameter('mgeo_dir').value or None)
        except (OSError, ValueError, KeyError, RuntimeError) as exc:
            self.get_logger().error(f'판단 경로를 만들지 못했다: {exc} — 지금 경로를 유지한다')
            return
        with self._route_lock:
            self.route_chain = chain
            self.route_label = self.ROUTE_LABEL.get(str(data.get('kind', '')), '판단 경로')
            # 이 경로로 갈아탄 뒤에는 스스로 코스를 다시 만들지 않는다.
            self.route_error = None
            self._install_route(points, meta)

    def _subscribe_lane_change_request(self):
        """시험용 차선 변경 요청을 받는다.

            ros2 topic pub --once /control/lane_change_request std_msgs/String "data: left"
        """
        topic = self.get_parameter('lane_change.request_topic').value
        self.create_subscription(String, topic, self.on_lane_change_request, QOS_LANE_CHANGE_REQUEST,
                                 callback_group=self._control_group)
        self.get_logger().info(f'차선 변경 요청 구독 {topic} — left · right · return · cancel')

    def on_lane_change_request(self, msg):
        kind = msg.data.strip().lower()
        if self.decision_state in CHASE_STATES and kind in ('left', 'right', 'return'):
            # **추적 중 차로는 제어가 대상을 직접 보고 따른다**(_chase_lane_tick). 판단의 요청은 대상의 차로
            # 변경을 알아채고 나서 오므로 5 초 넘게 늦고, 그때는 대상이 이미 돌아와 있어 반대로 옮기게 된다
            # (2026-09-25 KIAPI 실측).
            self.get_logger().info(f"차선 변경 요청 '{kind}' 무시 — 추적 중에는 제어가 대상 차로를 직접 따른다",
                                   throttle_duration_sec=5.0)
            return
        if self.lane_change is None:
            self.get_logger().warn(f"차선 변경 요청 '{msg.data}' 무시 — 경로가 아직 없다")
        elif not self.lane_change.request(kind):
            self.get_logger().warn(f"차선 변경 요청 '{msg.data}' 무시 — left · right · return · cancel 만 받는다")

    # ── 판단 구독 ───────────────────────────────────────────
    def _subscribe_decision(self):
        """판단 노드의 지령(mode)으로 주행 여부를 정한다. 상태는 로그와 비상등에 쓴다."""
        g = self._control_group
        self.create_subscription(FollowTarget, TOPIC_DECISION_TARGET,
                                 self.on_decision_target, QOS_DECISION_TARGET, callback_group=g)
        self.create_subscription(PatrolState, TOPIC_DECISION_STATE,
                                 self.on_decision_state, QOS_DECISION_STATE, callback_group=g)
        if bool(self.get_parameter('chase_lock.suspect_fix').value):
            self.suspect_fix = suspect_fix.FixHolder()
            # 판단이 참값 대상(TRUTH_ID)을 주면 chase_lock 이 이 참값을 대상 자체로 쓴다.
            self.chase_lock.truth_source = self._suspect_anchor
            self.create_subscription(String, suspect_fix.TOPIC, self.on_suspect_fix, QOS_SUSPECT_FIX, callback_group=g)
            self.get_logger().warn(
                f'시연 — 추적 대상을 SUSPECT 참값 위치({suspect_fix.TOPIC})로 확인한다 · 옆 {suspect_fix.LAT_M:g} m · '
                f'앞뒤 {suspect_fix.LON_M:g} m 밖의 트랙은 대상으로 받지 않는다 · 판단 대상이 #{suspect_fix.TRUTH_ID} 면 '
                f'참값을 대상으로 쫓는다(뒷범퍼 {self.truth_rear_m:g} m · 갭 {self.truth_min_gap_m:g} m · '
                f'TTC {self.truth_min_ttc_sec:g} s 아래면 제동)')

    def on_suspect_fix(self, msg):
        try:
            fix = suspect_fix.parse(msg.data)
        except suspect_fix.FixError as exc:
            self.get_logger().warn(f'{exc}', throttle_duration_sec=5.0)
            return
        self.suspect_fix.receive(fix, time.monotonic(), time.time())

    def _suspect_anchor(self):
        """(Fix, 흐른 시간) — 시연에서 새 위치가 있을 때만. 아니면 None(확인하지 않는다)."""
        return None if self.suspect_fix is None else self.suspect_fix.current(time.monotonic())

    def on_decision_target(self, msg):
        # 헤더 시각이 아니라 도착 시각으로 잰다 — 판단 노드의 시계를 믿지 않는다.
        self.gate.update(msg.mode, time.monotonic(), target_id=msg.target_id,
                         desired_gap=msg.desired_gap, desired_speed=msg.desired_speed)
        self.follow_target_id = int(msg.target_id)
        # 참값 대상으로 들어가고 나오는 것은 여기서 바로 맞춘다 — chase_lock 은 트랙이 올 때만 갱신되는데, 참값 대상은
        # 인지 트랙이 하나도 안 와도 이어져야 한다. 인지 번호 사이의 전환은 그대로 on_tracks 가 맡는다.
        target = int(msg.target_id) if msg.mode == MODE_FOLLOW else 0
        lock = self.chase_lock
        if (target == suspect_fix.TRUTH_ID) != lock.truth:
            lock.update(self._now(), target if target == suspect_fix.TRUTH_ID else 0, [],
                        anchor=self._suspect_anchor())

    def on_decision_state(self, msg):
        """상태가 바뀔 때만 한 줄 남긴다. 제어 로그만 봐도 왜 섰는지 알 수 있어야 한다."""
        if msg.state == self.decision_state:
            return
        before = ('없음' if self.decision_state is None
                  else STATE_NAMES.get(self.decision_state, self.decision_state))
        text = f'판단 상태 {before} → {STATE_NAMES.get(msg.state, msg.state)}'
        if msg.state == STATE_ABORT:
            self.get_logger().error(f'{text} — {msg.abort_reason}. 제동한다')
            if self.lane_change is not None:
                # 차가 서므로 옆 거리를 바로 0 으로 둔다. 경로에 다시 붙는 것은 판단 RETURN 몫이다.
                self.lane_change.reset(self._now(), '판단 ABORT')
                self.lane_cmd = None
            if self.avoidance is not None:
                self.avoidance = Avoidance(self.route_length, self.is_closed_path, self.avoid_cfg)
                self.avoid_cmd = None
        else:
            self.get_logger().info(text)
        self.decision_state = msg.state

    # ── 주행 공격성 ─────────────────────────────────────────
    def _on_set_parameters(self, params):
        """주행 중 파라미터 변경 — 공격성 단계만 바로 반영한다. 범위(1~5)와 형은 선언이 먼저 거른다.

        파라미터 서비스 스레드에서 돈다. 기준치 표를 통째로 바꿔 끼우므로 제어 틱은 옛 표나 새 표 가운데 하나를
        온전히 본다. 로그는 상태 줄 스레드가 찍는다(모듈 주석 끝 문단). 다른 파라미터는 기동 때 한 번 읽어서
        바꿔도 주행에 반영되지 않는다 — 막지는 않는다.
        """
        for param in params:
            if param.name != 'driving.aggressiveness':
                continue
            try:
                maneuver = aggressiveness.profile(int(param.value))
            except (TypeError, ValueError) as exc:
                return SetParametersResult(successful=False, reason=str(exc))
            before = self.aggressiveness
            self.aggressiveness = int(param.value)
            if not self.tracking_boost:
                # 추적으로 올려 둔 동안에는 표를 바꾸지 않는다 — 추적이 끝날 때 새 단계로 돌아간다.
                self.maneuver = maneuver
            self.level_events.append((self._now(), before, self.aggressiveness))
        return SetParametersResult(successful=True)

    def _apply_tracking_level(self, chasing):
        """추적(TRACKING · HANDOVER) 동안 주행 공격성을 tracking_level 로 올리고, 벗어나면 되돌린다.

        **관찰 · 보고에서는 올리지 않는다**(2026-09-22) — 차간과 마찬가지로 그 둘은 순찰 쪽이다.

        **설정 단계보다 낮추지는 않는다** — 사람이 5 로 두고 달리는데 추적이 4 로 내리면
        기동이 오히려 소극적이 된다. 전환은 상태 줄 스레드가 찍도록 level_events 에 쌓는다.
        """
        if self.tracking_level <= 0:
            return                                  # 꺼 두었다
        want = chasing and self.tracking_level > self.aggressiveness
        if want == self.tracking_boost:
            return                                  # 바뀐 것이 없다
        level = self.tracking_level if want else self.aggressiveness
        before = self.tracking_level if self.tracking_boost else self.aggressiveness
        self.maneuver = aggressiveness.profile(level)
        self.tracking_boost = want
        self.level_events.append((self._now(), before, level))

    # ── 경로 ────────────────────────────────────────────────
    def _may_build_own_route(self, now):
        """스스로 코스를 만들어도 되나 — 첫 pose 뒤 DECISION_ROUTE_WAIT_SEC 동안은 판단 경로를 기다린다.

        그 안에 판단 경로가 오면 on_route 가 주행기를 깔아 이 자리에 다시 오지 않는다 — 순환 탐색을 아예 안 돈다.
        """
        if self._first_pose_at is None:
            self._first_pose_at = now
            self.get_logger().info(f'판단 경로를 {DECISION_ROUTE_WAIT_SEC:g} s 기다린다 — 안 오면 스스로 코스를 만든다')
        return now - self._first_pose_at >= DECISION_ROUTE_WAIT_SEC

    def _build_route(self, pose, src):
        """지금 자차 위치에서 순회 코스를 만든다. 첫 pose 를 받고 한 번 돈다.

        **기동 시점이 아니라 pose 를 받은 뒤에 만든다.** 코스는 차가 선 자리와 방향에서
        골라야 하는데 그것을 아는 것이 pose 다 — 인지가 살아 있으면 /perception/pose,
        use_gt 면 참값. 시뮬레이터에 현재 링크를 묻지 않는다(이 노드는 MORAI 를 모른다).

        경로 생성은 한 번에 0.2~0.8 초 걸린다(실측 KIAPI 0.2 · K-City 0.8 초).
        제어 타이머 안에서 도는 블로킹이지만 차가 아직 서 있을 때 한 번뿐이다.

        시작 링크를 고르는 규칙은 route.plan_route 에 있다. 판단 노드·기록기와 같은
        경로를 봐야 해서 그쪽에 모았다.
        """
        if self.route_error:
            return                          # 다시 해도 같은 곳에서 막힌다
        if self.route_chain is not None:
            return                          # 판단 노드가 준 경로를 따라간다(S15P21A205-163)

        x, y = float(pose.position.x), float(pose.position.y)
        yaw_deg = math.degrees(pose.yaw)

        try:
            planned = plan_route(
                self.get_parameter('map_name').value,
                self.get_parameter('mgeo_dir').value or None,
                start_link=self.get_parameter('start_link').value,
                # 차가 선 링크가 차량 방향과 어긋나 있을 수 있다(실측 96° 차이).
                # 위치만이 아니라 방향이 맞는 링크를 찾는다.
                pose=(x, y, yaw_deg))
        except RouteError as exc:
            # 맵 파일·링크 ID 문제라 다음 pose 에서도 같다.
            self.route_error = f'경로 생성 실패: {exc}'
            self.get_logger().error(
                f'{self.route_error} — map_name · start_link 를 확인하고, 맵 파일이 '
                '없으면 mgeo_dir 파라미터나 EAGLEEYE_MGEO_DIR 로 MgeoData 디렉터리를 지정할 것')
            return

        if planned is None:
            # 위치가 더 좋아지면 될 수도 있다(측위가 아직 수렴 중이거나 차가
            # 도로 밖에 있는 경우). 실패로 못박지 않고 다음 pose 를 기다린다.
            self.get_logger().warn(
                f'({x:.1f}, {y:.1f}) heading {yaw_deg:.1f}° 근처에 진행 방향이 '
                '맞는 링크가 없다 — 차량을 도로 위 진행 방향으로 둘 것',
                throttle_duration_sec=5.0)
            return
        with self._route_lock:
            if self.route_chain is not None:
                # 탐색하는 동안 판단 경로가 왔다 — 그것을 따른다. 판단이 코스 표로 곧바로 깐 코스는 이 탐색과 다른
                # 길일 수 있어서, 덮으면 판단이 경로 이탈 ABORT 를 낸다.
                self.get_logger().info('스스로 만든 코스를 버린다 — 그사이 판단 경로가 왔다')
                return
            self._install_route(*planned, src=src, pose=(x, y, yaw_deg))

    def _install_route(self, points, meta, src='', pose=None):
        """이 경로를 따라간다 — 주행기 · 방향지시등 · 신호 · 차선 변경 · 회피를 전부 다시 만든다.

        순찰 코스(_build_route)와 판단 노드가 내려보낸 추적 경로(on_route)가 여기서 만난다
        (S15P21A205-163). 경로가 바뀌면 경로 위 거리(s)가 통째로 달라지므로 s 를 기억하는
        것은 전부 새로 만들어야 한다 — 남겨 두면 엉뚱한 곳에서 신호에 서고 차선을 바꾼다.
        """
        try:
            # PathManager 가 짧은 경로에서 던진다. 제어 타이머 밖으로 빠져나가면 노드가
            # 죽으므로 여기서 받아 경로 없음으로 둔다.
            driver = Driver(points, cfg={
                'hz': self.rate_hz,
                'is_closed_path': meta['closed'],
                'max_velocity': self.get_parameter('max_velocity_kmh').value,
                'wheelbase': self.get_parameter('vehicle.wheelbase_m').value,
                'max_steering': self.get_parameter('vehicle.max_steering_deg').value,
                'vehicle_length': self.get_parameter('vehicle.length_m').value,
                'sensor_corridor_m': self.get_parameter('acc.sensor_corridor_m').value,
                'acc_time_gap': self.acc_time_gap,
                'acc_velocity_gain': self.get_parameter('acc.velocity_gain').value,
                'acc_distance_gain': self.get_parameter('acc.distance_gain').value,
                'lateral_accel': self.get_parameter('speed.lateral_accel_mps2').value,
                'chase_lateral_accel': self.get_parameter('speed.chase_lateral_accel_mps2').value,
                'chase_max_velocity': self.get_parameter('chase_max_velocity_kmh').value,
                'chase_hold_throttle': self.get_parameter('speed.chase_hold_throttle_per_mps').value,
                'decel_limit': self.get_parameter('speed.decel_limit_mps2').value,
                'speed_preview_sec': self.get_parameter('speed.preview_sec').value,
                'window_size': self.get_parameter('speed.curve_window').value,
                'p_gain': self.get_parameter('speed.p_gain').value,
                'i_gain': self.get_parameter('speed.i_gain').value,
                'd_gain': self.get_parameter('speed.d_gain').value,
                'lfd_gain': self.get_parameter('steer.lookahead_gain').value,
                'min_lfd': self.get_parameter('steer.min_lookahead_m').value,
                'max_lfd': self.get_parameter('steer.max_lookahead_m').value,
                'steer_hold_speed': self.get_parameter('steer.hold_speed_mps').value,
            })
        except Exception as exc:  # noqa: BLE001
            self.route_error = f'경로 생성 실패: {exc}'
            self.get_logger().error(self.route_error)
            return

        self.points = points
        self.is_closed_path = meta['closed']
        self.path_hint = 0
        self.driver = driver
        self.signal_plan = turn_signal.TurnSignalPlan(
            meta['signal_spans'], meta['meters'], meta['closed'])
        # 켜 둔 구간은 **옛 경로의 것**이다 — 경로 위 거리의 원점도 구간 목록도 바뀌었다. 들고 가면 새 계획이
        # 모르는 구간을 넘기게 되어 `TurnSignalPlan.at` 이 ValueError 로 노드를 죽였다(2026-09-27 상암 — 추적
        # 경로를 1.3 s 사이 두 번 새로 깔 때 '차선 변경 우' 구간을 쥔 채였다). 지시등 자체는 다음 틱에 새 계획으로 다시 고른다.
        self.signal_span = None
        if self.signal_enabled:
            self.signal_gate = SignalGate(
                meta['stop_lines'], meta['meters'], meta['closed'], self.signal_cfg)
        if self.crosswalk_cfg.enabled:
            self.crosswalk_gate = CrosswalkGate(
                meta.get('crosswalks') or (), meta['meters'], meta['closed'], self.crosswalk_cfg)
        # 경로 좌표 — 트랙이 경로 위 어디인지(차선 변경 · 추월 · 회피 · 추종이 쓴다).
        self.path_frame = PathFrame(points, meta['closed'], DEFAULT_SPACING)
        if self.lane_enabled:
            self.lane_change = LaneChange(meta['lane_spans'], len(points) * DEFAULT_SPACING, meta['closed'],
                                          self.lane_cfg, self.occupancy_cfg)
        self.route_length = len(points) * DEFAULT_SPACING
        if self.avoid_enabled:
            self.avoidance = Avoidance(self.route_length, meta['closed'], self.avoid_cfg)
            self.stop_line_s = sorted(stop.s for stop in meta['stop_lines'])
        if self.overtake_enabled:
            self.overtake = Overtake(self.overtake_cfg)
            # 교차로 구간은 행위 지점 LEAD_M 앞에서 시작하므로 더해 회전 링크 시작으로 되돌린다. 급곡선은 20 m 안에서
            # 20° 넘게 꺾이기 시작하는 곳이다(PathFrame.sharp_turns).
            self.hazards = sorted([stop.s for stop in meta['stop_lines']]
                                  + [span.start + turn_signal.LEAD_M for span in meta['signal_spans']
                                     if span.reason.startswith('교차로')]
                                  + self.path_frame.sharp_turns())

        self.get_logger().info(
            f"{self.route_label} {describe_route(points, meta)} · 제한 {meta['max_speed']} km/h")
        if pose is not None:
            self.get_logger().info(
                f"자차({src}) ({pose[0]:.1f}, {pose[1]:.1f}) heading {pose[2]:.1f}° "
                f"축거 {self.driver.cfg['wheelbase']:.3f} m "
                f"최대조향 {self.driver.cfg['max_steering']:.2f}°")
        junction, lane = self.signal_plan.counts()
        self.get_logger().info(
            f'방향지시 구간 — 교차로 {junction} · 차선 변경 {lane} '
            f'(행위 지점 {turn_signal.LEAD_M:.0f} m 전부터 켠다)')
        if self.crosswalk_gate is not None:
            spots = self.crosswalk_gate.spots
            c = self.crosswalk_cfg
            self.get_logger().info(
                f'횡단보도 {len(spots)}곳 — {summarize_crosswalks(spots)} '
                f'(보행자가 위에 있으면 정지선 {c.margin_m:g} m 앞에 서고, 둘레 {c.watch_m:g} m 안이면 '
                f'{c.pass_speed_mps * 3.6:.0f} km/h · 사람이 없으면 줄이지 않는다)')
        if self.signal_gate is not None:
            stops, c = self.signal_gate.stops, self.signal_cfg
            self.get_logger().info(
                f"신호 정지선 {len(stops)}곳{' — ' + summarize(stops) if stops else ''} "
                f'(앞범퍼가 정지선 {c.margin_m:g} m 앞에 선다 · 비보호 우회전은 {c.hold_sec:g} s 일시정지)')
        if self.lane_change is not None:
            self.get_logger().info(
                f"차선 변경 구간 — {summarize_lane_spans(meta['lane_spans'])} "
                f"(요청 {self.get_parameter('lane_change.request_topic').value})")
        # 경로 이탈 ABORT 가 그 이음매에서 나므로 미리 알려 준다.
        problem = seam_problem(meta)
        if problem:
            self.get_logger().error(f'{problem}. 시작 링크를 바꾸거나 다른 맵을 쓸 것')

    # ── 참값 입력 (use_gt) ──────────────────────────────────
    def on_gt_ego(self, msg):
        # 참값. 인지가 끊긴 동안의 폴백이자, 측위 오차 평가의 기준이다.
        self._seen('ego')
        p = planar_pose(msg)
        self.gt_state = VehicleState(x=p.x, y=p.y, yaw=p.yaw, velocity=p.v)

    def on_gt_objects(self, msg):
        # 참값 객체. 인지가 끊긴 동안의 폴백이다.
        self._seen('objects')
        self.gt_objects = [track_to_object_info(o) for o in msg.objects]

    # ── 인지 입력 ───────────────────────────────────────────
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _seen(self, key):
        self.seen[key] = self._now()

    def on_pose(self, msg):
        self._seen('pose')
        self.perc_pose_at = self.seen['pose']
        p = planar_pose(msg)
        self.perc_pose = VehicleState(x=p.x, y=p.y, yaw=p.yaw, velocity=p.v)

    def on_tracks(self, msg):
        self._seen('tracks')
        now = self.seen['tracks']
        # 자리를 **지금 시각으로** 민다(track_age_sec) — 자차는 지금으로 외삽하는데 트랙은 센서 시각 그대로였다.
        ages = [track_age_sec(o, msg, now) for o in msg.objects]
        self.perc_objects = [track_to_object_info(o, a) for o, a in zip(msg.objects, ages)]
        # 차선 변경 · 추월 · 회피 · 추종이 쓰는 트랙(번호 나이로 속도를 믿는지 가린다).
        self.lane_tracks = self._lane_tracks(msg.objects, now, ages)
        # 추종 대상을 물체로 쥔다(driving/chase_lock.py) — 번호가 바뀌어도 같은 차를 잇는다.
        g = self.gate
        self.chase_lock.update(now, g.target_id if g.mode == MODE_FOLLOW else 0, self.lane_tracks,
                               anchor=self._suspect_anchor())

    def on_tracks_legacy(self, msg):
        """AI 카메라 융합을 켰을 때의 LiDAR · 레이더 트랙 — 옆 차로 점유 · ACC · AEB 에만 보탠다(번호는 LEGACY_ID_OFFSET 을 더한다)."""
        now = self._now()
        ages = [track_age_sec(o, msg, now) for o in msg.objects]
        self.legacy_objects = [track_to_object_info(o, a, LEGACY_ID_OFFSET) for o, a in zip(msg.objects, ages)]
        self.legacy_tracks = self._lane_tracks(msg.objects, now, ages, id_offset=LEGACY_ID_OFFSET)
        self.legacy_at = now

    def _legacy_fresh(self):
        at = getattr(self, 'legacy_at', None)
        return at is not None and self._now() - at <= LEGACY_FRESH_SEC

    def _safety_tracks(self):
        """옆 차로 점유 · AEB 가 볼 트랙 — 제어 트랙에 (융합을 켰으면) LiDAR · 레이더 트랙을 보탠 것."""
        tracks = getattr(self, 'lane_tracks', [])
        return tracks + self.legacy_tracks if self._legacy_fresh() else tracks

    def _safety_objects(self, objects):
        """ACC 가 볼 물체 — 제어 물체에 (융합을 켰으면) LiDAR · 레이더 물체를 보탠 것."""
        return objects + self.legacy_objects if self._legacy_fresh() else objects

    def _lane_tracks(self, objects, now, ages=None, id_offset=0):
        """TrackedObject → lane_occupancy.Track. 번호가 처음 보인 뒤 velocity_known_sec 이 지나야 속도를 믿는다.

        인지 추적기는 처음 잡힌 검출을 속도 0 으로 낸다. 메시지에는 짝지어졌는지가 없고 confidence 는 센서마다 뜻이 달라
        번호의 나이로 가린다. 번호 0(시간 연관을 안 한 검출)은 늘 속도를 모르는 것으로 본다. ages 를 주면 자리를 지금
        시각으로 민다(track_age_sec). id_offset 은 다른 출처의 번호와 겹치지 않게 더한다(LEGACY_ID_OFFSET).
        """
        seen, out = self.track_seen, []
        for k, o in enumerate(objects):
            known = False
            number = o.id + id_offset if o.id else 0
            if number:
                entry = seen.setdefault(number, [now, now])
                entry[1] = now
                known = now - entry[0] >= self.velocity_known_sec
            x, y = _now_xy(o, ages[k]) if ages else (o.position.x, o.position.y)
            out.append(Track(x, y, o.velocity.x, o.velocity.y, number, o.source, known, int(o.classification)))
        for number in [n for n, (_, last) in seen.items() if now - last > TRACK_FORGET_SEC]:
            del seen[number]
        return out

    def _fresh(self, key):
        """그 토픽이 PERCEPTION_STALE_SEC 안에 들어왔는가.

        메시지 헤더 시각이 아니라 **도착 시각**으로 잰다. tracks 의 header.stamp
        는 MORAI 센서 프레임 시각이라 이 노드의 ROS 시계와 원점이 같다는 보장이
        없고, 두 시계를 빼면 멀쩡한 데이터가 통째로 낡은 것으로 보인다.

        참값('ego' · 'objects')에도 같은 창을 쓴다. 예전에는 한 번 받으면
        영영 '있음' 으로 두었는데, 그러면 인지가 죽고 MORAI 까지 끊긴 뒤에도
        **얼어붙은 마지막 참값**을 기준으로 계속 제어했다. use_gt 가 아니면
        구독하지 않으므로 늘 거짓이다.
        """
        return self._now() - self.seen.get(key, 0.0) <= PERCEPTION_STALE_SEC

    def _stale_perception(self):
        """소식이 끊긴 인지 토픽. 한 번도 안 온 것도 포함한다."""
        return [key for key in ('pose', 'tracks') if not self._fresh(key)]

    # ── 측위·인지 선택 ──────────────────────────────────────
    def _pose(self):
        """제어에 쓸 pose 와 그 출처. 둘 다 없으면 (None, None).

        인지가 살아 있으면 인지를 쓴다. 참값은 use_gt 일 때 인지가 끊긴 동안만 쓴다
        (완료조건 — 인지가 살아 있는 동안 참값은 제어에 쓰이지 않는다).
        """
        if self.perc_pose is not None and self._fresh('pose'):
            return self._predicted_perc_pose(), '인지'
        if self._fresh('ego'):
            return self.gt_state, '참값'
        return None, None

    def _predicted_perc_pose(self):
        """인지 pose 를 지금 시각으로 당긴다 — 도착 뒤 흐른 시간 + 파이프라인 지연.

        인지 pose 는 늦다. 한 바퀴 기록(K-City, 2026-09-13)에서 인지와 참값의 시간을
        밀어 맞춰 보니 80 ms 에서 오차가 가장 작았고(평균 0.567 → 0.238 m), 지연 0 의
        오차는 거의 진행 방향이었다(진행 −0.565 m · 횡 −0.026 m). 그 80 ms 에는 기록기가
        표본을 뜰 때의 메시지 나이(20 Hz 면 평균 25 ms 안팎)가 섞여 있다. 여기서는
        도착 뒤 나이를 따로 재고 나머지를 localization.latency_sec 으로 둔다.

        **위치만 진행 방향으로 옮기고 yaw 는 그대로 둔다.** 인지 yaw 는 참값과 ±3°
        안팎으로 흔들린다. 연속 pose 의 yaw 차로 요레이트를 내 yaw 까지 당겼더니 그
        흔들림이 조향으로 번져 직선에서 0.70 m 벗어났다(489 m — 그때 인지 위치의 횡오차는
        0.09 m 이하였다). 요레이트는 인지가 IMU 각속도로 내 줄 때 쓴다.
        """
        p = self.perc_pose
        dist = p.velocity * (max(0.0, self._now() - self.perc_pose_at) + self.latency_sec)
        return VehicleState(
            x=float(p.position.x) + dist * math.cos(p.yaw),
            y=float(p.position.y) + dist * math.sin(p.yaw),
            yaw=p.yaw, velocity=p.velocity)

    # ── 주기 실행 ───────────────────────────────────────────
    def on_control_tick(self):
        # 판단 게이트는 매 틱 본다. 주행 직전에 막지만, 이유는 상태 줄이 늘 찍는다.
        self.hold_reason = self.gate.blocked(time.monotonic())
        # 상태를 못 받는 동안에는 밟지 않는다. 대신 제동을 건다(_hold).
        pose, pose_src = self._pose()
        if pose is None:
            self._hold()
            return
        self.vehicle_state = pose

        if self.driver is None:
            # 경로는 첫 pose 를 받은 뒤에 만든다. 만드는 데 한 틱을 통째로
            # 쓰므로 이번 틱에는 주행 명령을 내지 않는다.
            #
            # 재시도는 ROUTE_RETRY_SEC 에 한 번으로 묶는다. pick_start_link 는
            # link_set.json 을 통째로 읽고 전 링크를 훑는다(실측 K-City 0.6 초).
            # 실패할 때마다 제어 주기(30 Hz)로 다시 부르면 실행기가 그것만 하다
            # 끝나고, 다른 콜백이 아예 못 돈다.
            now = self._now()
            if self._may_build_own_route(now) and now >= self._route_retry_at:
                self._route_retry_at = now + ROUTE_RETRY_SEC
                self._build_route(pose, pose_src)
            self._hold()
            return

        # 객체는 인지든 참값이든 출처가 하나는 있어야 한다.
        if not (self._fresh('tracks') or self._fresh('objects')):
            self._hold()
            return
        # 인지가 살아 있으면 목록이 비어 있어도 인지 쪽을 쓴다. "아무것도 못
        # 봤다" 를 참값으로 메우면 인지가 물체를 놓치는 것을 영영 볼 수 없다.
        from_perception = self._fresh('tracks')
        self.object_list = self.perc_objects if from_perception else self.gt_objects

        # 인지 pose 를 쓰는 동안에는 참값과의 오차를 계속 기록한다 (평가용 · use_gt).
        # 인지 정확도를 재는 수단이 이것 하나뿐이다.
        if self._fresh('ego') and self.perc_pose is not None and self._fresh('pose'):
            self.loc_error = ((self.perc_pose.position.x - self.gt_state.position.x) ** 2 +
                              (self.perc_pose.position.y - self.gt_state.position.y) ** 2) ** 0.5

        pos = self.vehicle_state.position
        # 상태 줄에 찍는 이탈량. 판정은 판단 노드가 한다. closed 를 넘겨야 한 바퀴째
        # 이음매에서 탐색창이 감긴다 — 안 넘기면 경로 위를 따라가도 이탈이 커진다.
        self.path_hint, self.offset = nearest_offset(
            self.points, pos.x, pos.y, self.path_hint,
            closed=self.is_closed_path)

        # ── 판단 노드가 PATROL · RETURN · FOLLOW 를 내고 있을 때만 달린다 ──
        if self.hold_reason:
            self.follow.reset()
            self.follow_cmd = None
            self._hold()
            return

        # RETURN 이면 경로 밖에서 다시 붙으러 간다 — 천천히, 앞보기 거리를 늘려 비스듬히 합류한다.
        speed_cap = min_lookahead = None
        if self.gate.mode == MODE_RETURN:
            speed_cap, min_lookahead = self.return_speed, self.return_lookahead
        # 추적 중에는 가장 공격적으로 — 대상을 놓치지 않는 것이 먼저다. 관찰 · 보고는 순찰 쪽이라 올리지 않는다.
        chasing = self.decision_state in CHASE_STATES
        self._apply_tracking_level(chasing)
        self.driver.set_chasing(chasing)
        # FOLLOW 면 대상과의 갭으로 목표 속도 상한을 정한다(driving/follow.py).
        if self.gate.mode == MODE_FOLLOW:
            self.follow_cmd = self._follow_step(from_perception, chasing)
            # **대상을 놓쳐도 서지도, 튀어 나가지도 않는다**(2026-09-22 결정 · 같은 날 보강).
            # 제동해 세우면 앞차가 달아나 다시 잡을 길이 없어지고(소실 → 정지 → SAFE-05 ABORT → 복귀를
            # 되풀이했다), 반대로 상한을 통째로 놓으면 순찰 최고 속도로 가속해 **대상을 지나쳐 버린다**
            # (KIAPI 실측 — 22.2 m/s 로 가속해 대상이 31 m 뒤로 갔고, 뒤는 인지가 못 봐 그대로 소실).
            # 그래서 마지막 상한을 그대로 들고 간다 — 앞차 속도 언저리라 갭이 크게 변하지 않는다.
            # 5 s 가 지나면 판단 노드가 SAFE-05 로 ABORT 하고, 그때 비로소 선다.
            self.follow_lost = self.follow_cmd is None
            if self.follow_cmd is not None:
                speed_cap = self.follow_cap = self.follow_cmd.speed_cap_mps
            elif self.follow_cap is not None:
                speed_cap = self.follow_cap
        else:
            self.follow.reset()
            self.follow_cmd = None
            self.follow_lost = False
            self.follow_cap = None
            self.truth_gap = None
        # 신호 교차로 — 넘으면 안 되는 신호면 정지선 앞에 서도록 목표 속도를 묶는다. 겹치면 낮은 쪽이다.
        signal_cap = self._signal_cap()
        if signal_cap is not None:
            speed_cap = signal_cap if speed_cap is None else min(speed_cap, signal_cap)
        # 횡단보도 — 신호와 겹치면 낮은 쪽이 남는다(S15P21A205-165).
        crosswalk_cap = self._crosswalk_cap()
        if crosswalk_cap is not None:
            speed_cap = crosswalk_cap if speed_cap is None else min(speed_cap, crosswalk_cap)
        # 회피 · 추월이 차선 변경을 요청하고, 차선 변경이 지역 경로를 옆 차로로 민다(강제 복귀가 막히면 구간 안에 선다).
        # 차로 안 비껴가기 옆 거리는 그 위에 더한다. 회피가 움직이는 동안은 추월을 보지 않는다.
        avoid = self._avoid_tick(from_perception)
        if avoid is None or avoid.state == AVOID_IDLE:
            self._overtake_tick(from_perception)
        self._chase_lane_tick(from_perception)
        lane = self._lane_change_tick(from_perception)
        lane_offset = None if lane is None else lane.offset
        if avoid is not None and avoid.offset is not None:
            lane_offset = _sum_offsets(lane_offset, avoid.offset)
        for cap in (None if lane is None else lane.speed_cap, None if avoid is None else avoid.speed_cap):
            if cap is not None:
                speed_cap = cap if speed_cap is None else min(speed_cap, cap)

        # 인지 객체와 참값 객체는 '경로 위' 판정 기준이 달라 따로 넘긴다(driver.execute).
        acc_objects = self._acc_tick(chasing)
        if from_perception:
            control_input, _ = self.driver.execute(
                self.vehicle_state, [], sensor_objects=acc_objects,
                speed_cap=speed_cap, min_lookahead=min_lookahead, lateral_offset=lane_offset)
        else:
            control_input, _ = self.driver.execute(
                self.vehicle_state, acc_objects, speed_cap=speed_cap, min_lookahead=min_lookahead,
                lateral_offset=lane_offset)
        # 긴급제동 — 목표 속도 상한으로는 늦은 순간이다. 페달을 바로 덮는다(S15P21A205-166).
        # 조향은 그대로 둔다 — 서는 동안 차로를 벗어나면 안 된다.
        if self._aeb_step(control_input.front_steer, chasing):
            self._publish_cmd(0.0, 1.0, control_input.front_steer)
            return
        # 참값 대상 앞 감속 제동 — PID 보다 세게 서야 하면 페달을 덮는다(driving/chase_lock.truth_decel_brake).
        brake = self._truth_decel_step()
        if brake > control_input.brake:
            self._publish_cmd(0.0, brake, control_input.front_steer)
            return
        # front_steer 에는 조향각(rad, 좌측 +)이 들어 있다(driver.execute). 시뮬레이터
        # 규약(정규화 · 부호)은 morai_io_node 가 붙인다.
        self._publish_cmd(control_input.accel, control_input.brake, control_input.front_steer)

    def on_report_tick(self):
        self._log_signal_events()
        self._log_stop_events()
        self._log_level_events()
        self._log_lane_events()
        self._log_overtake_events()
        self._log_avoid_events()
        stale = self._stale_perception()
        if stale:
            self.get_logger().warn(
                f"인지 미수신 {'·'.join(stale)} — eagleeye_perception 의 "
                'perception_node 가 떠 있는지, 그쪽으로 센서가 들어오는지 확인할 것',
                throttle_duration_sec=10.0)

        pose_from_perc = self.perc_pose is not None and self._fresh('pose')
        objs_from_perc = self._fresh('tracks')
        if not (pose_from_perc or self._fresh('ego')):
            gt = f' · 참값 {TOPIC_GT_EGO} 도 안 온다' if self.use_gt else ''
            self.get_logger().warn(
                f'자차 위치 없음 — {TOPIC_POSE} 가 들어오지 않는다{gt}. 제동한 채 서 있는다')
            return

        if self.driver is None:
            # 위치는 들어오는데 경로가 없다. 왜 없는지를 같이 적어야 MGeo 경로를 볼지
            # 시작 링크를 볼지 정할 수 있다 — 예전에는 증상이 한 줄로 똑같아서 둘을
            # 구분할 수 없었다.
            self.get_logger().warn(
                f"경로 없음 — 주행하지 않는다 "
                f"({self.route_error or '경로 생성 중'})")
            return

        if self.signal_gate is not None and not self._fresh('traffic_lights'):
            self.get_logger().warn(
                f"신호 상태 미수신 — {self.get_parameter('traffic_light.topic').value} 가 안 온다"
                '(morai_io_node). 신호 교차로마다 정지선 앞에 선다', throttle_duration_sec=10.0)

        if not (objs_from_perc or self._fresh('objects')):
            # **이것이 제어가 시작되지 않는 이유다.** 위치가 멀쩡히 들어와도
            # 객체 출처가 하나도 없으면 주행 명령 없이 제동만 나간다.
            gt = f' · 참값 {TOPIC_GT_OBJECTS} 도 안 온다' if self.use_gt else ''
            self.get_logger().warn(
                f'객체 정보 없음 — {TOPIC_TRACKS} 가 들어오지 않는다{gt}. **객체 출처가 '
                '있어야 제어가 시작된다**')
            return

        if self.gate.received_at is None:
            self.get_logger().warn(
                '판단 노드 지령이 없다 — eagleeye_decision 의 decision.sh 를 띄울 것. '
                '그 전까지 제동한 채 서 있는다', throttle_duration_sec=10.0)

        c = self.last_cmd
        # 조향은 전송 규약과 무관한 조향각(deg, 좌측 +)으로 찍는다.
        cmd_txt = ('명령 없음' if c is None else
                   f'thr {c.throttle:.2f} brk {c.brake:.2f} '
                   f'steer {math.degrees(c.steering):+5.1f}°')
        # 지금 무엇을 보고 달리는 중인지 한눈에 보여 준다. 값이 이상할 때
        # 인지를 보러 갈지 시뮬레이터 설정을 보러 갈지가 여기서 갈린다.
        loc = '인지' if pose_from_perc else '참값'
        perc = '인지' if objs_from_perc else '참값'
        err = f' 측위오차 {self.loc_error:4.2f} m' if self.loc_error is not None else ''
        # 목표 속도가 떨어졌을 때 곡률 때문인지 앞차 때문인지 구분할 수단.
        acc = '' if self.driver.acc_object_type is None else ' ACC'
        # 인지 객체 중 차체 폭 통로 안에 든 수. 객체가 여럿이어도 이게 0 이면 ACC 는 안 걸린다.
        in_path = f'(경로 {self.driver.sensor_in_path})' if objs_from_perc else ''
        # 판단 게이트 — 주행 중이면 '판단 PATROL', 서 있으면 그 이유(HOLD · 지령 끊김 …).
        dec = self.hold_reason or f'판단 {MODE_NAMES.get(self.gate.mode, self.gate.mode)}'
        if self.follow_lost and self.gate.target_id:
            dec += f' · 대상 #{self.gate.target_id} 소실'
        # **갭을 누가 정했는지 보이게 한다.** 추종 목표(gap_desired)와 실제 갭이 다르면 그 차이를
        # 만든 것은 대개 벤더 ACC 다 — ACC 는 `ego_v·time_gap + 5 m` 를 두므로 추적 목표
        # (max(5, 0.45·v))보다 커지는 구간이 있다. 위 `acc` 표시와 같이 읽으면 그 자리에서 갈린다
        # (2026-09-24 — 추적 갭이 12~13 m 로 목표보다 넓은데 로그만으로는 원인을 가릴 수 없었다).
        fc = self.follow_cmd
        if fc is not None:
            thw = '∞' if not math.isfinite(fc.thw_sec) else f'{fc.thw_sec:.2f}'
            dec += (f' · 추종 갭 {fc.gap_m:.1f}/{fc.gap_desired_m:.1f} m · THW {thw} s'
                    f' · 대상 {fc.target_speed_mps:.1f} · 상한 {fc.speed_cap_mps:.1f} m/s')
            if fc.note:
                dec += f' · {fc.note}'
        sig = ('' if self.turn_signal == turn_signal.OFF
               else f'  지시등 {turn_signal.NAMES[self.turn_signal]}')
        # 신호 정지 중이면 무엇 때문에 목표 속도가 묶였는지 — 신호 색 · 앞범퍼에서 정지선까지 거리.
        sc = self.signal_cmd
        if sc is not None and sc.speed_cap_mps is not None:
            sig += f'  신호 {color_name(sc.color)} {sc.distance_m:.1f} m'
        lane = self.lane_cmd
        if lane is not None and lane.offset is not None:
            sig += f'  차선 {LANE_STATE_NAMES[lane.state]} {lane.offset(0.0):+.1f} m'
        if self.overtake is not None and self.overtake.state != OVERTAKE_IDLE:
            sig += f'  {OVERTAKE_STATE_NAMES[self.overtake.state]}'
        avoid = self.avoid_cmd
        if avoid is not None and avoid.state != AVOID_IDLE:
            sig += f'  {AVOID_STATE_NAMES[avoid.state]}'
        # 추종 중이면 갭 · THW · 앞차 속도 — SAFE-02 위반이 이어진 시간도 같이.
        f = self.follow_cmd
        if f is not None:
            thw = '-' if math.isinf(f.thw_sec) else f'{f.thw_sec:.1f}'
            safe = f' SAFE-02 위반 {f.violation_sec:.1f} s' if f.violation_sec > 0.0 else ''
            note = f' ({f.note})' if f.note else ''
            # 번호는 **지금 쓰는 트랙**이다 — 판단 번호와 다르면 제어가 이어 잡은 것(chase_lock). 잇기 · 튐 버림 횟수를 같이.
            lock = self.chase_lock
            who = 'SUSPECT 참값' if lock.truth else f'#{lock.bound_id or self.gate.target_id}'
            sig += (f'  추종 {who} 갭 {f.gap_m:5.1f}/{f.gap_desired_m:4.1f} m '
                    f'THW {thw} s 앞차 {f.target_speed_mps:4.2f} m/s{safe}{note}'
                    + ('' if lock.truth else f' 잇기 {lock.relinks} · 튐 {lock.rejected}'
                       + (f' · SUSPECT 확인 옮김 {lock.anchor_moves} · 없음 {lock.anchor_misses}'
                          if self.suspect_fix is not None else '')))
        # 추적으로 올려 둔 동안에는 **실제로 쓰는 단계**를 찍는다. 설정값만 찍으면 THW 가
        # 왜 짧은지 로그로 설명되지 않는다(2026-09-18 실측에서 헷갈렸다).
        sig += (f'  공격성 {self.tracking_level}(추적)' if self.tracking_boost
                else f'  공격성 {self.aggressiveness}')
        self.get_logger().info(
            f'[위치 {loc}·객체 {perc}·{dec}]{err} '
            f'v {self.vehicle_state.velocity:5.2f} → {self.driver.target_velocity:5.2f} m/s{acc}  '
            f'({self.vehicle_state.position.x:8.2f},{self.vehicle_state.position.y:8.2f})  '
            f'이탈 {self.offset:4.2f} m  객체 {len(self.object_list):2d}{in_path}  {cmd_txt}{sig}')

    def _truth_decel_step(self):
        """참값 대상 앞에서 서는 데 필요한 브레이크(0~1). 참값 대상이 아니거나 필요 없으면 0. 걸림 · 풀림을 한 번씩 찍는다."""
        brake, why = 0.0, ''
        if self.truth_gap is not None:
            gap, lat, target_v, target_a = self.truth_gap
            brake, _, why = truth_decel_brake(
                gap, lat, target_v, target_a, float(self.vehicle_state.velocity), self.truth_stop_margin_m,
                self.truth_brake_start, self.truth_brake_full,
                behind_m=self.follow.cfg.ego_front_m + self.truth_rear_m, lat_max_m=self.truth_lat_m)
        if bool(why) != self._truth_decel_on:
            self._truth_decel_on = bool(why)
            self.stop_events.append((self._now(), why or '참값 대상 앞 감속 제동 해제'))
        return brake

    # ── 신호 정지 ───────────────────────────────────────────
    def _signal_cap(self):
        """이번 틱의 신호 정지 속도 상한(m/s). 볼 정지선이 없거나 넘어도 되면 None.

        위치는 방향지시등과 같이 path_hint(가장 가까운 웨이포인트) × 간격으로 잰다. 판정이 바뀌거나 정지선 앞에
        서면 로그를 쌓는다 — 찍는 것은 상태 줄 스레드다.
        """
        if self.signal_gate is None:
            return None
        s = self.path_hint * DEFAULT_SPACING
        v = float(self.vehicle_state.velocity)
        now = self._now()
        cmd = self.signal_gate.update(now, s, v, self.light_states)
        self.signal_cmd = cmd
        key = None if cmd is None else (cmd.stop, cmd.reason)
        if key != self._signal_key:
            self._signal_key = key
            if cmd is not None:
                self.stop_events.append((now, _signal_text(cmd, v, s)))
        # 정지선 가까이(stop_zone_m 안)에서 완전히 섰을 때 한 번 남긴다. 앞 정지선의 일시정지나 앞차 때문에 멀리 선 것은 빼고,
        # 판정의 '선 것'(0.3 m/s)이 아니라 0.1 m/s 로 본다 — 0.3 m/s 에서 찍힌 2.68 m 가 다 선 뒤 1.2 m 였다(2026-09-15).
        if (cmd is not None and cmd.speed_cap_mps is not None and v <= 0.1
                and cmd.distance_m <= self.signal_cfg.stop_zone_m and cmd.stop != self._stopped_line):
            self._stopped_line = cmd.stop
            self.stop_events.append((now, f'신호 {cmd.stop.light_id} 정지선 앞 정지 — 앞범퍼 → 정지선 '
                                          f'{cmd.distance_m:.2f} m (경로 {s:.0f} m)'))
        return None if cmd is None else cmd.speed_cap_mps

    def _aeb_step(self, steer_rad=0.0, chasing=False):
        """이번 틱에 긴급제동을 걸 것인가. 걸림 · 풀림을 한 번씩 로그에 쌓는다.

        조향각을 같이 넘긴다 — 곡선을 돌 때 곧게 뻗은 상자로 보면 길가 물체에 걸린다.
        **추적 중에는 대상을 뺀다**(aeb.update skip_id) — 5 m 로 붙는 동안 긴급제동이 걸린다.
        """
        now = self._now()
        v = self.vehicle_state
        # VehicleState 는 좌표를 position(Point) 으로 들고 있다 — 2026-09-16 실주행에서 잡았다.
        # 추적 중에는 대상과 그 중복 · 새 번호를 다 뺀다(chase_lock.near_ids) — 번호 하나만 빼면 속도를 모르는 새 번호가
        # 8 m 안에서 TTC 로 걸려 0.5 s 넘게 풀 브레이크가 났다(2026-09-26 검토).
        tracks = self._safety_tracks()          # 융합을 켰으면 LiDAR · 레이더 트랙도
        skip = self.chase_lock.near_ids(tracks, now) | {self.gate.target_id} if chasing else 0
        cmd = self.aeb.update(now, float(v.position.x), float(v.position.y), float(v.yaw),
                              float(v.velocity), tracks, steer_rad=float(steer_rad),
                              skip_id=skip)
        self.aeb_cmd = cmd
        if (cmd is not None) != self._aeb_on:
            self._aeb_on = cmd is not None
            self.stop_events.append((now, aeb_text(cmd) if cmd is not None else '긴급제동 해제'))
        # 참값 대상 최소 갭 — 위에서 대상 둘레를 뺐으므로 SUSPECT 와의 마지막 방어선은 이것이다(driving/chase_lock.truth_brake).
        why = ''
        if self.truth_gap is not None:
            gap, lat, target_v, _ = self.truth_gap
            why = truth_brake(gap, lat, target_v, float(v.velocity), self.truth_min_gap_m, self.truth_min_ttc_sec,
                              behind_m=self.follow.cfg.ego_front_m + self.truth_rear_m, lat_max_m=self.truth_lat_m)
        if bool(why) != self._truth_brake_on:
            self._truth_brake_on = bool(why)
            self.stop_events.append((now, f'제동 — {why}' if why else '참값 대상 제동 해제'))
        return cmd is not None or bool(why)

    def _crosswalk_cap(self):
        """이번 틱의 횡단보도 속도 상한(m/s). 볼 횡단보도가 없거나 사람이 없으면 None.

        사람 판정은 인지 분류(CLASS_PEDESTRIAN)를 믿는다 — LiDAR 군집 크기로 가른 값이다(S15P21A205-162).
        """
        if self.crosswalk_gate is None:
            return None
        now = self._now()
        cmd = self.crosswalk_gate.update(now, self.path_hint * DEFAULT_SPACING, self.lane_tracks)
        self.crosswalk_cmd = cmd
        key = None if cmd is None else (cmd.spot.idx, cmd.reason)
        if key != self._crosswalk_key:
            self._crosswalk_key = key
            if cmd is not None:
                self.stop_events.append((now, f'횡단보도 {cmd.spot.idx} {cmd.reason} — 앞범퍼 → 정지선 '
                                              f'{cmd.distance_m:.1f} m · 사람 {cmd.people} · 상한 '
                                              f'{cmd.speed_cap_mps * 3.6:.0f} km/h'))
        return None if cmd is None else cmd.speed_cap_mps

    def _log_stop_events(self):
        """신호 정지 판정 전환을 한 줄씩 찍는다. 판정 시각(ROS 시계)을 같이 싣는다 — 찍는 시각은 늦다."""
        while self.stop_events:
            at, text = self.stop_events.popleft()
            self.get_logger().info(f'{text} (판정 시각 {at:.2f})')

    def _log_level_events(self):
        """공격성 단계 전환을 한 줄씩 찍는다 — 새 기준치를 같이 싣는다."""
        while self.level_events:
            at, before, after = self.level_events.popleft()
            self.get_logger().info(
                f'주행 공격성 {before} → {aggressiveness.describe(after)} (바뀐 시각 {at:.2f})')

    # ── 차선 변경 ───────────────────────────────────────────
    def _lane_change_tick(self, from_perception):
        """이번 틱 차선 변경 명령(LaneCommand). 끄거나 경로가 없으면 None.

        경로 복귀(RETURN) 중이거나 인지 트랙이 끊겨 참값으로 달리는 동안(use_gt)은 기동하지 않고 경로 차로로 둔다 — 옆 차로
        점유는 인지 트랙으로만 본다. 위치는 신호 정지와 같이 path_hint × 간격이다.
        """
        lc = self.lane_change
        if lc is None:
            return None
        now = self._now()
        if self.gate.mode == MODE_RETURN or not from_perception:
            lc.reset(now, '경로 복귀' if self.gate.mode == MODE_RETURN else '인지 트랙 끊김')
            self.lane_cmd = None
            return None
        tracks = self._safety_tracks()          # 융합을 켰으면 LiDAR · 레이더 트랙도 — 옆 · 뒤 차를 본다
        ahead = self._chase_target_ahead_m
        if self.decision_state in CHASE_STATES and ahead is not None and ahead > CHASE_TARGET_CLEAR_M:
            # 추적 대상은 **우리가 들어가려는 바로 그 차로의 앞**에 있다 — 점유로 세면 대상을 따라 옮기는 것을
            # 대상 자신이 막는다. 옆에 나란히(가까이) 있을 때는 그대로 세서 옆으로 밀고 들어가지 않는다.
            # 대상과 그 중복 · 새 번호는 물체로 쥔 자리 둘레로 뺀다(chase_lock.near_ids).
            # 대상을 따라 들어가는 차로의 **앞쪽**은 대상의 자리다 — 대상 5 m 뒤쪽에 뜬 레이더 유령이 앞을 막아 옮기다
            # 되돌렸다(2026-09-26 KIAPI 실측 — '막힘 — 앞 radar#12 15.3 m', 헛 변경 2회). 옆 · 뒤만 센다. 들어간 뒤
            # 앞의 다른 차는 ACC · AEB 가 본다.
            skip = self.chase_lock.near_ids(tracks, now)
            front = self.follow.cfg.ego_front_m + CHASE_FRONT_ZONE_M
            kept = []
            for t in tracks:
                if t.id in skip:
                    continue
                found = self.path_frame.project(t.x, t.y, self.path_hint, back_m=60.0, ahead_m=150.0)
                if found is not None and found[0] > front:
                    continue
                kept.append(t)
            tracks = kept
        self.lane_cmd = lc.update(now, self.path_hint * DEFAULT_SPACING, float(self.vehicle_state.velocity),
                                  tracks, self.path_frame, self.path_hint, self.maneuver,
                                  observe=self.decision_state in LANE_LIMIT_STATES)
        return self.lane_cmd

    def _chase_lane_tick(self, from_perception):
        """추적 중 대상의 차로를 따라간다 — 대상이 옆 차로로 가면 곧바로 그 차로로 옮긴다(driving/chase_lane.py)."""
        self._chase_target_ahead_m = None
        lc = self.lane_change
        if lc is None or not from_perception or self.decision_state not in CHASE_STATES:
            self.chase_lane.reset()
            return
        lateral = speed = None
        # 대상은 물체로 쥔 것을 쓴다(chase_lock) — 번호가 바뀌는 틱에도 옆 거리가 끊기지 않는다.
        t = self.chase_lock.estimate(self._now())
        target = t.id if t is not None else self.follow_target_id
        if t is not None:
            found = self.path_frame.project(t.x, t.y, self.path_hint, back_m=30.0, ahead_m=150.0)
            if found is not None:
                rel, lateral, (hx, hy) = found
                self._chase_target_ahead_m = rel - self.follow.cfg.ego_front_m - (
                    FUSED_CENTER_TO_REAR_M if t.source == FUSED_SOURCE
                    else self.truth_rear_m if t.source == suspect_fix.TRUTH_SOURCE else 0.0)
                # 거른 속도 — 멈춘 물체로 갈아타는 것은 chase_lock 이 막는다. 아직 모르면 따지지 않는다(None).
                speed = t.vx * hx + t.vy * hy if self.chase_lock.velocity_known else None
        side = 1 if lc.side == 'left' else -1
        # 자차가 **가고 있는** 차로다. 옮기는 중에도 대상이 다른 차로로 가면 곧바로 거둔다 — 전에는 기동이 끝날
        # 때까지 요청을 안 내 대상이 돌아온 뒤에도 끝까지 옮겼다가 다시 돌아왔다(2026-09-26 검토).
        if lc.state == LANE_IDLE or lc.state == LANE_RETURN_SIGNAL:
            ego_lane = 0
        elif lc.state in (LANE_SIGNAL, LANE_KEEP) or (lc.state == LANE_SHIFT and not lc.aborted):
            ego_lane = side
        else:
            ego_lane = None                 # 되돌리는 중 · 복귀 중 — 끝나면 다시 본다
        want = self.chase_lane.update(self._now(), lateral, ego_lane, speed)
        if want is not None and lc.state == LANE_RETURN_SIGNAL:
            # 복귀하려던 참에 대상이 아직 그 옆 차로에 있다 — 복귀를 거둔다. 반대쪽이면 복귀를 마친 뒤 옮긴다.
            want = 'cancel' if want == lc.side else None
        if want is not None:
            lc.request(want, urgent=True)
            self.get_logger().info(f'추적 대상 #{target} 차로 따라감 — {want} (대상 옆 {lateral:+.1f} m)')

    def _log_lane_events(self):
        """차선 변경 판정 전환을 한 줄씩 찍는다. 판정 시각(ROS 시계)을 같이 싣는다 — 찍는 시각은 늦다."""
        lc = self.lane_change
        while lc is not None and lc.events:
            at, text = lc.events.popleft()
            self.get_logger().info(f'차선 변경 {text} (판정 시각 {at:.2f})')

    def _overtake_tick(self, from_perception):
        """이번 틱 추월 판정 — 요청이 나오면 차선 변경 기동에 넘긴다(다음 _lane_change_tick 이 처리).

        차선 변경과 같은 조건에서만 본다 — 경로 복귀(RETURN)나 인지 트랙이 끊긴 동안은 판정하지 않는다. 목표 속도는
        직전 틱 주행기의 ACC 전 속도(곡률 · 제한속도 · 상한)다. 앞차 때문에 ACC 가 낮춘 속도와 견주면 늘 같아진다.
        """
        ot, lc = self.overtake, self.lane_change
        # **추적 중에도 본다**(2026-09-23 결정 — 의심 차량이 추월해 도망치면 우리도 추월해 쫓아간다).
        # 그 전에는 FOLLOW 면 무조건 반환해 추월을 아예 보지 않았다. 대상 자신은 SAFE-03 이 뺀다
        # (driving/overtake.py `_idle` — observe · target_id 검사) — 중간에 낀 **다른 차**만 추월한다.
        if ot is None or lc is None or not from_perception:
            return
        if self.gate.mode not in (MODE_PATROL, MODE_FOLLOW):
            return
        now, s = self._now(), self.path_hint * DEFAULT_SPACING
        request = ot.update(now, s, float(self.driver.planned_velocity), self._overtake_lead(ot, s), lc,
                            self.maneuver, observe=self.decision_state in OBSERVE_STATES,
                            target_id=self.follow_target_id, hazard_ahead_m=self._hazard_ahead(s),
                            length_m=self.occupancy_cfg.length_m,
                            chasing=self.decision_state in CHASE_STATES)
        if request is not None:
            lc.request(request)

    def _overtake_lead(self, ot, s):
        """추월 전에는 경로 차로 앞차(find_lead), 추월 중이면 그 번호의 트랙 — 옆 차로에서는 차로를 가리지 않는다."""
        frame, hint, front = self.path_frame, self.path_hint, self.occupancy_cfg.front_m
        if ot.lead_id is None:
            lead = find_lead(self.lane_tracks, frame, hint, lambda rel: 0.0, self.overtake_cfg, front)
            # 선 물체(회피 still_mps 아래)는 회피가 맡는다 — 둘이 함께 차선 변경을 요청하지 않게.
            if lead is not None and self.avoidance is not None and abs(lead.speed) < self.avoid_cfg.still_mps:
                return None
            return lead
        now, ahead = self._now(), front + self.overtake_cfg.look_ahead_m
        for t in self.lane_tracks:
            if t.id == ot.lead_id:
                found = frame.project(t.x, t.y, hint, back_m=60.0, ahead_m=ahead)
                if found is not None:
                    rel, _, (hx, hy) = found
                    v = t.vx * hx + t.vy * hy
                    self._ot_last = (rel, v, now, t.id)
                    return Lead(t, rel, rel - front, v)
        # **번호가 사라지면 자리로 다시 잇는다.** 인지가 같은 차에 1~4 초마다 새 번호를 붙이는데, 번호로만
        # 쫓으면 lost_sec 뒤 「앞차를 놓쳤다」 로 보고 나란히 있는 채 복귀를 시작했다가 막혀 되돌리고 뒤로
        # 처졌다(2026-09-25 KIAPI 실측). 경로 차로에서 마지막 자리 + 상대속도로 예측한 자리 근처 트랙을 같은
        # 차로 보고 추월 모듈의 앞차 번호도 갈아 끼운다.
        last = getattr(self, '_ot_last', None)
        if last is None or last[3] != ot.lead_id or now - last[2] > self.overtake_cfg.lost_sec:
            return None
        rel0, v0, at, _ = last
        pred = rel0 + (v0 - float(self.vehicle_state.velocity)) * (now - at)
        best = None
        for t in self.lane_tracks:
            found = frame.project(t.x, t.y, hint, back_m=60.0, ahead_m=ahead)
            if found is None:
                continue
            rel, lateral, (hx, hy) = found
            if abs(lateral) > self.overtake_cfg.band_m or abs(rel - pred) > OVERTAKE_RELINK_M:
                continue
            if best is None or abs(rel - pred) < abs(best[1] - pred):
                best = (t, rel, t.vx * hx + t.vy * hy)
        if best is None:
            return None
        t, rel, v = best
        ot.lead_id = t.id
        self._ot_last = (rel, v, now, t.id)
        return Lead(t, rel, rel - front, v)

    def _hazard_ahead(self, s):
        """앞 가장 가까운 신호 정지선 · 교차로 회전 링크까지 거리(m). 없으면 None. 순환 경로면 한 바퀴로 감는다."""
        ahead = [(h - s) % self.route_length if self.is_closed_path else h - s
                 for h in self.hazards if self.is_closed_path or h >= s]
        return min(ahead) if ahead else None

    def _log_overtake_events(self):
        """추월 판정 전환을 한 줄씩 찍는다 — 판정 시각(ROS 시계)을 같이 싣는다."""
        ot = self.overtake
        while ot is not None and ot.events:
            at, text = ot.events.popleft()
            self.get_logger().info(f'추월 {text} (판정 시각 {at:.2f})')

    def _avoid_tick(self, from_perception):
        """이번 틱 회피 명령(AvoidCommand). 끄거나 경로가 없으면 None. 경로 복귀 · 인지 트랙 끊김이면 판정하지 않는다.

        차선 변경 요청은 LaneChange 에 바로 넘기고(다음 _lane_change_tick 이 처리), 차로 안 옆 거리 · 속도 상한은 돌려준다 —
        on_control_tick 이 차선 변경 옆 거리 · 상한과 합친다. 회피 중에는 그 물체를 번호로 다시 찾는다.
        """
        av, lc = self.avoidance, self.lane_change
        if av is None or lc is None or not from_perception or self.gate.mode != MODE_PATROL:
            self.avoid_cmd = None
            return None
        s = self.path_hint * DEFAULT_SPACING
        obstacle = find_obstacle(self.lane_tracks, self.path_frame, self.path_hint, self.avoid_cfg,
                                 self.occupancy_cfg.front_m, target_id=av.target_id)
        cmd = av.update(self._now(), s, float(self.vehicle_state.velocity), obstacle, lc, self.maneuver,
                        is_queue=lambda rel: self._in_queue_zone(s + rel), length_m=self.occupancy_cfg.length_m)
        if cmd.lane_request is not None:
            lc.request(cmd.lane_request)
        self.avoid_cmd = cmd
        return cmd

    def _in_queue_zone(self, s_obj):
        """경로 위 거리 s_obj 의 물체가 신호 정지선 앞 queue_zone_m 안인가 — 신호 대기 줄로 보고 피하지 않는다.

        신호 색은 보지 않는다. 진행 신호인데 안 움직이는 고장차는 ACC 가 뒤에 서 있게 된다 — 참고 스택처럼 진행 신호 대기
        시간으로 풀지는 다음에 정한다.
        """
        zone = self.avoid_cfg.queue_zone_m
        for line in self.stop_line_s:
            gap = (line - s_obj) % self.route_length if self.is_closed_path else line - s_obj
            if 0.0 <= gap <= zone:
                return True
        return False

    def _log_avoid_events(self):
        """회피 판정 전환을 한 줄씩 찍는다 — 판정 시각(ROS 시계)을 같이 싣는다."""
        av = self.avoidance
        while av is not None and av.events:
            at, text = av.events.popleft()
            self.get_logger().info(f'회피 {text} (판정 시각 {at:.2f})')

    def _acc_tick(self, chasing):
        """이번 틱 벤더 ACC 를 모드에 맞춘다 — 차두시간을 바꾸고, 추적 중에는 **대상을 목록에서 뺀다**.

        벤더 ACC 는 차량과 `ego_v·time_gap + 5 m` 를 두고 5 m 안이면 목표 속도를 0 으로 내린다
        (vendor/admodule/adaptive_cruise_control.py). 추적 차간이 5 m 라(2026-09-22 결정) 대상이 ACC 에 걸리면
        목표 갭에 닿는 순간 급제동해 영영 붙지 못한다 — 대상은 추종 제어(driving/follow.py)가 맡고 마지막
        방어선은 AEB 다. 나머지 물체는 추적 중에도 그대로 ACC 가 본다.
        """
        self.driver.adaptive_cruise_control.time_gap = (
            self.acc_chase_time_gap if chasing else self.acc_time_gap)
        target = self.gate.target_id
        objects = self._safety_objects(self.object_list)     # 융합을 켰으면 LiDAR · 레이더 물체도
        if not chasing or not target:
            return objects
        # 대상 · 그 중복 · 새 번호를 **물체로 쥔 자리** 둘레로 뺀다(chase_lock). 번호로만 빼던 때는 번호가 바뀐 틱에
        # 같은 앞차가 속도 0 인 새 번호로 남아 ACC 가 브레이크 1.0 을 냈다(2026-09-26 KIAPI 실측 — 28.6 → 16.5 m/s).
        # 대상을 한동안 못 봐도 예측 자리(hold_sec)로 뺀다.
        now = self._now()
        lock = self.chase_lock
        marks = tuple(f'#{n}' for n in lock.near_ids(self._safety_tracks(), now) | {target})
        at = lock.center(now)
        radius = lock.cfg.dup_radius_m
        # ObjectInfo 의 자리는 `.position.x` 다 — `.x` 로 읽어 노드가 죽었다(2026-09-25).
        return [o for o in objects
                if not o.name.endswith(marks)
                and (at is None or math.hypot(o.position.x - at[0], o.position.y - at[1]) > radius)]

    def _follow_step(self, from_perception, chasing):
        """FOLLOW 한 틱 — 대상 트랙(번호)을 경로 좌표로 옮겨 갭 · 경로 방향 속도를 재고 목표 속도 상한을 낸다.

        인지 트랙만 본다 — 참값으로 달리는 동안(use_gt 폴백)은 대상이 없는 것으로 본다. 갭은 경로를 따라 잰 앞
        거리에서 앞범퍼(follow.ego_front_m)를 뺀 값이다. 못 찾으면 FollowController 가 follow.lost_sec 동안 직전 명령을
        쓰고 그 뒤 None 을 준다 — 부른 쪽은 **상한만 놓고 순찰 속도로 계속 달린다**(서지 않는다). 목표 차간은
        모드가 정한다(chasing).
        """
        g = self.gate
        gap = target_v = None
        self.truth_gap = None
        # 대상은 **번호가 아니라 물체로** 찾는다(driving/chase_lock.py) — 거른 자리를 지금 시각으로 민 것이다.
        # 번호가 바뀌어도 같은 차면 serial 이 그대로라 추종이 처음부터 다시 시작하지 않는다.
        # 참값 대상은 인지 트랙과 무관하다 — 참값으로 달리는 동안(use_gt 폴백)에도 쫓는다.
        lock = self.chase_lock
        t = lock.estimate(self._now()) if (from_perception or lock.truth) and g.target_id else None
        if t is not None:
            # **뒤 창은 넉넉히 둔다**(2026-09-22). 10 m 였을 때 자차가 대상을 지나치면 투영이 None 이 되어
            # '소실' 로 잡혔고, 그대로 순찰 속도로 더 멀어지다 5 s 뒤 SAFE-05 ABORT 가 났다(KIAPI 실측 —
            # 대상이 28 m 뒤에 있었다). 창 안에 들면 갭이 음수로 나와 SAFE-03('대상이 자차 앞에 없다')가
            # 받아 속도를 0 으로 내리고, 대상이 다시 앞에 서면 추종이 이어진다.
            found = self.path_frame.project(t.x, t.y, self.path_hint, back_m=60.0, ahead_m=150.0)
            if found is not None:
                rel, _, (hx, hy) = found
                gap, target_v = rel - self.follow.cfg.ego_front_m, t.vx * hx + t.vy * hy
                if t.source == FUSED_SOURCE:        # 융합 트랙은 차 중심이다 — 뒷면까지로 고친다
                    gap -= FUSED_CENTER_TO_REAR_M
                elif t.source == suspect_fix.TRUTH_SOURCE:
                    gap -= self.truth_rear_m        # 참값은 뒤축 자리다 — 뒷범퍼까지로 고친다
                if not self.chase_lock.velocity_known:
                    # 속도를 모르는 대상은 0 이 아니라 **자차 속도**로 본다 — 0 으로 보면 추종 상한이 0 이 되어 섰다
                    # (2026-09-26 KIAPI 시연 교통 — 속도 모르는 새 번호로 갈아탄 뒤 10 s 정지).
                    target_v = float(self.vehicle_state.velocity)
        if t is not None and t.source == suspect_fix.TRUTH_SOURCE:
            # 최소 갭 제동(_aeb_step)은 경로가 아니라 **자차 좌표**로 잰다 — 경로 투영이 실패하거나 겹쳐 음수가 되는 순간이
            # 가장 위험하다(driving/chase_lock.truth_body_gap).
            vs = self.vehicle_state
            self.truth_gap = truth_body_gap(float(vs.position.x), float(vs.position.y), float(vs.yaw),
                                            self.follow.cfg.ego_front_m, t, self.truth_rear_m) + (float(t.a),)
        key = ('대상', self.chase_lock.serial) if g.target_id else 0
        return self.follow.update(time.monotonic(), key, float(self.vehicle_state.velocity), gap=gap,
                                  target_v=target_v, desired_gap=g.desired_gap, desired_speed=g.desired_speed,
                                  # **차간은 공격성이 아니라 모드가 정한다**(2026-09-22 결정) — 순찰 15 m ·
                                  # 추적 5 m. 공격성 단계는 추월 · 차선 변경 · 회피 여유만 정한다.
                                  # 추적에서만 벌어진 갭을 좁힌다. 관찰 · 보고는 뒤에서 천천히 붙는다(S15P21A205-164).
                                  chasing=chasing,
                                  # 참값 대상은 앞차 가속도를 안다 — 남은 거리로 붙는 속도를 정한다(driving/follow.approach_speed).
                                  approach=(float(t.a),) + self.truth_approach
                                  if t is not None and t.source == suspect_fix.TRUTH_SOURCE else None)

    # ── 방향지시등 ──────────────────────────────────────────
    def _update_turn_signal(self):
        """이번 명령에 실을 방향지시 번호. 판단 ABORT 면 비상, 차선 변경 중이면 그 방향, 경로 위 구간이면 그 방향, 아니면 소등.

        위치는 path_hint(가장 가까운 웨이포인트)로 잰다. 웨이포인트는 DEFAULT_SPACING 간격이라
        번호 × 간격이 경로 위 거리다.
        """
        s = self.path_hint * DEFAULT_SPACING
        span = None
        if self.decision_state == STATE_ABORT:
            signal, reason = turn_signal.HAZARD, '판단 ABORT'
        elif self.lane_cmd is not None and self.lane_cmd.signal is not None:
            # 차선 변경 기동이 켠 방향이 경로 구간보다 앞선다.
            signal, reason = self.lane_cmd.signal, f'차선 변경 {LANE_STATE_NAMES[self.lane_cmd.state]}'
        elif self.signal_plan is not None:
            # 켜 둔 구간을 넘긴다 — 경계에서 위치가 흔들려도 깜빡이지 않게(TurnSignalPlan.at).
            signal, span = self.signal_plan.at(s, self.signal_span)
            reason = span.reason if span is not None else None
        else:
            signal, reason = turn_signal.OFF, None
        # 같은 방향이 이어져도 구간이 바뀌면 한 줄 남긴다 — 어느 교차로 · 차선 변경 때문인지 로그로 가린다.
        if signal != self.turn_signal or (span is not None and span is not self.signal_span):
            self.signal_events.append((self._now(), self.turn_signal, signal, reason, s))
        self.turn_signal, self.signal_span = signal, span
        return signal

    def _log_signal_events(self):
        """방향지시등 전환을 한 줄씩 찍는다. 전환 시각 · 경로 위 거리를 같이 싣는다 — 찍는 시각은 늦다."""
        while self.signal_events:
            at, before, after, reason, s = self.signal_events.popleft()
            why = f' — {reason}' if reason else ''
            self.get_logger().info(
                f'방향지시등 {turn_signal.NAMES[before]} → {turn_signal.NAMES[after]}{why} '
                f'(경로 {s:.0f} m · 전환 시각 {at:.2f})')

    # ── 명령 · 정지 ─────────────────────────────────────────
    def _publish_cmd(self, throttle, brake, steering):
        """/control/cmd 로 낸다. 페달 범위(0~1)는 내는 쪽이 지키고, morai_io_node 가 한 번 더 자른다."""
        cmd = ControlCmd()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.throttle = _pedal(throttle)
        cmd.brake = _pedal(brake)
        cmd.steering = float(steering)
        cmd.turn_signal = self._update_turn_signal()
        self.cmd_pub.publish(cmd)
        self.last_cmd = cmd

    def _hold(self):
        """주행 명령을 낼 수 없는 틱에 제동을 건다.

        명령을 끊는 것만으로는 바로 서지 않는다. morai_io_node 는 /control/cmd 가 0.5 초
        끊겨야 제동하고, 기어 D 라 그 사이 크리핑으로 굴러간다 — 경로가 서기 전 몇 틱,
        인지가 끊긴 동안, 판단 노드가 세운 동안(HOLD · ABORT · 지령 끊김) 내내 제동을
        실어 보낸다. 방향지시등은 제동 명령에도 싣는다 — ABORT 비상등이 여기서 나간다.
        """
        self.signal_cmd = None
        # 서는 틱에는 '소실' 을 달지 않고 들고 있던 추종 상한도 버린다 — 조기 반환이 많아 지난 틱 값이
        # 그대로 남는데, 오래 선 뒤 FOLLOW 가 다시 와서 첫 틱부터 대상을 못 보면 옛 상한을 쓰게 된다.
        self.follow_lost, self.follow_cap = False, None
        self._publish_cmd(0.0, 1.0, 0.0)

    def shutdown(self):
        """끝날 때 제동을 한 번 낸다. 기어 P · 제어권 반납은 morai_io_node 몫이다.

        Ctrl+C 종료에서는 rclpy 가 이미 내려가 있어 발행이 안 된다(rosout 'publisher's
        context is invalid'). 그래도 괜찮다 — morai_io_node 가 /control/cmd 끊김으로 제동한다.
        """
        if not rclpy.ok():
            return
        try:
            self._hold()
        except Exception as exc:  # noqa: BLE001 — 종료 경로에서 더 던지지 않는다
            self.get_logger().warn(f'제동 명령 발행 실패: {exc}')


def main(args=None):
    # 브리지 5 · 계기판 6 · 제어 7 · 인지 8 · 기록기 9 · 판단 10 · MORAI 경계 12.
    # 겹치면 나중에 뜨는 쪽이 죽는다.
    dds_env.claim_participant_index(dds_env.INDEX_CONTROL)
    rclpy.init(args=args)
    # 스레드 둘 — 제어 그룹 하나 · 상태 줄 하나(모듈 주석 끝 문단).
    executor = MultiThreadedExecutor(num_threads=2)
    # 노드 생성도 try 안에 둔다. 밖에 두면 __init__ 이 던졌을 때 finally 가 아예
    # 돌지 않아 rclpy 가 정리되지 않은 채 프로세스가 끝난다.
    node = None
    try:
        node = ControlNode()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    except Exception:  # noqa: BLE001
        # Ctrl+C 에서 rclpy 는 컨텍스트부터 내린다. 그 사이 실행기가 대기 집합을 만들거나 타이머가
        # publish 하면 "context is not valid" 로 던진다(2026-09-13 · 09-14 실측). 종료 중이면
        # 삼키고, 아니면 진짜 오류이므로 올린다.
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
