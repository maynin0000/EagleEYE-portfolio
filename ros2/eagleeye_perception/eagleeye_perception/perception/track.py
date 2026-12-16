"""인지 결과 한 건 — 이 패키지가 밖으로 내보내는 유일한 물체 표현.

전에는 MORAI AD 모듈의 `ObjectInfo` 를 그대로 썼다. 그러면 인지가 주행 쪽
vendor 코드에 매달리고, 시뮬레이터 참값용으로 만들어진 자료형에 센서 추정값을
욱여넣게 된다. 참값은 모든 필드가 채워져 있지만 센서는 못 본 게 있다 —
LiDAR 는 한 프레임에서 속도를 모르고, MORAI 레이더는 분류를 주지 않는다.

그래서 **무엇을 못 봤는지가 남는 자료형**을 따로 둔다. `source` 와
`confidence` 가 그 역할이다. 값이 이상할 때 어느 센서 경로를 봐야 하는지
알 수 있어야 한다.

ROS 에 의존하지 않는다. 메시지 변환은 노드가 한다.
"""

import math

# 분류. eagleeye_msgs/TrackedObject 의 CLASS_* 상수와 값이 같아야 한다.
CLASS_UNKNOWN = 0
CLASS_VEHICLE = 1
CLASS_PEDESTRIAN = 2
CLASS_OBSTACLE = 3


# ── 크기로 가르기 (S15P21A205-162) ──────────────────────────
#
# 카메라 분류가 붙기 전까지 기하만으로 메운다. 카메라가 붙으면 이 결과를 덮어쓴다.
#
# **보이는 면만 잡힌다.** 차를 바로 뒤에서 보면 길이 4.5 m 가 아니라 폭 1.8 m 로 찍히고,
# 옆에서 보면 4.5 m 로 찍힌다. 그래서 '긴 변' 하나로 차를 가르지 않고 범위로 본다.
# 사람은 어느 쪽에서 봐도 수평 1 m 를 넘지 않는 대신 높이가 수평보다 크다 — 이 차이가
# 시점에 흔들리지 않는 유일한 단서다.
PED_LONG_M = 1.2        # 사람은 어느 방향에서 봐도 이보다 넓지 않다(어깨 · 걸음 폭)
# 사람으로 올리면 제어가 ACC 추가 감속을 얹는다(control_node.ADMODULE_TYPE). 가로등 · 표지판
# 기둥은 사람과 높이 · 폭이 겹치므로 **짧은 변**으로 막는다 — 기둥은 0.1~0.2 m 다.
PED_SHORT_M = 0.25
PED_HEIGHT_M = (0.9, 2.3)
CAR_LONG_M = (1.6, 7.0) # 아래는 뒤에서 본 승용차 폭, 위는 대형 버스. 넘으면 벽 · 가드레일이다
CAR_HEIGHT_M = (0.8, 2.8)


def classify_by_size(size_long, size_short, size_height):
    """수평 긴 변 · 짧은 변 · 지면 위 높이 (m) → CLASS_*.

    가를 수 없으면 CLASS_OBSTACLE 이다 — 크기를 재기 전과 같은 값이라 받는 쪽 거동이
    바뀌지 않는다. 확실할 때만 사람 · 차량으로 올린다.
    """
    if size_height <= 0.0 or size_long <= 0.0:
        return CLASS_OBSTACLE                       # 크기를 못 쟀다
    # 서 있는 사람은 넓이보다 높다 — 시점이 바뀌어도 뒤집히지 않는 단서다.
    if (PED_SHORT_M <= size_short and size_long <= PED_LONG_M
            and PED_HEIGHT_M[0] <= size_height <= PED_HEIGHT_M[1]
            and size_height > size_long):
        return CLASS_PEDESTRIAN
    if CAR_LONG_M[0] <= size_long <= CAR_LONG_M[1] and CAR_HEIGHT_M[0] <= size_height <= CAR_HEIGHT_M[1]:
        return CLASS_VEHICLE
    return CLASS_OBSTACLE


# ── 상태 품질 (TrackedObject.velocity_valid · heading_valid) ────────────────
#
# AI 판별 노드(eagleeye_anomaly)는 **유효하다고 표시된 트랙만** 피처로 쓴다
# (stream_adapter.build_observation 의 fields_valid). "모른다" 로 통째로 내리면 AI 가 우리
# 트랙을 한 건도 안 받는다 — 2026-09-24 develop 병합 직후가 그 상태였다.
#
# 이 자료형의 요점이 "무엇을 못 봤는지 남긴다" 이므로, 아는 대로 표시한다.
#   · 속도 — 추적기가 이전 프레임과 짝지어야 변위에서 속도가 난다. 짝지은 프레임은
#     confidence 0.9, 처음 본 프레임은 0.4 이고 그때 vx·vy 는 0 이다(radar_tracker.py:144).
#     레이더가 아직 0.4 인데 LiDAR 속도를 옮겨 실은 경우(fuse())는 confidence 가 낮은 채로
#     속도가 진짜다 — 그래서 speed > 0 도 유효로 본다.
#   · 헤딩 — heading 은 atan2(vy, vx) 라 속도 파생이고 정지하면 0 을 낸다. 서 있는 차의
#     0 rad 을 유효라고 주면 AI 의 heading_error 피처가 통째로 거짓이 된다.
VELOCITY_VALID_CONFIDENCE = 0.9
# 판단의 '움직임' 문턱(2 m/s)보다 낮게 둔다 — 헤딩은 방향만 맞으면 되고, 저속에서 버리면
# 추적 대상이 설 때마다 AI 입력이 끊긴다.
HEADING_VALID_SPEED_MPS = 0.5


def quality_flags(track, velocity_confidence=VELOCITY_VALID_CONFIDENCE,
                  heading_speed_mps=HEADING_VALID_SPEED_MPS):
    """트랙 하나의 상태 품질 → (velocity_valid, heading_valid, reason).

    reason 은 무효일 때만 채운다 — 유효하면 빈 문자열이다.
    """
    velocity_valid = bool(track.confidence >= velocity_confidence or track.speed > 0.0)
    heading_valid = bool(velocity_valid and track.speed > heading_speed_mps)
    if not velocity_valid:
        reason = 'VELOCITY_NOT_ESTABLISHED'          # 처음 본 프레임 — 변위가 없다
    elif not heading_valid:
        reason = 'HEADING_UNRELIABLE_AT_LOW_SPEED'
    else:
        reason = ''
    return velocity_valid, heading_valid, reason


class Track:
    """맵 좌표계의 물체 하나.

    좌표는 **맵 기준(m)** 이다. 센서 기준 좌표를 그대로 담지 않는다 — 자차가
    움직이면 같은 물체의 센서 좌표가 매 프레임 달라져서 추적이 불가능하다.
    """

    __slots__ = ('id', 'x', 'y', 'vx', 'vy', 'classification', 'source', 'confidence',
                 'size_long', 'size_short', 'size_height')

    def __init__(self, x, y, vx=0.0, vy=0.0, track_id=0,
                 classification=CLASS_UNKNOWN, source='', confidence=0.0,
                 size_long=0.0, size_short=0.0, size_height=0.0):
        # 프레임 간 유지되는 번호. 0 은 "시간 연관을 하지 않는 검출" 이라는 뜻이다.
        # 레이더 · LiDAR 모두 추적기(point_tracker.py)가 번호를 준다 — 0 은 추적 없이 만든 결과뿐이다.
        self.id = int(track_id)
        self.x = float(x)
        self.y = float(y)
        self.vx = float(vx)
        self.vy = float(vy)
        self.classification = int(classification)
        self.source = str(source)
        self.confidence = float(confidence)
        # 관측된 크기 (m). **방향을 모른다** — LiDAR 는 보이는 면만 찍히고 물체가 어느 쪽을
        # 보고 있는지 알 수 없어서 '길이 · 폭' 이 아니라 수평 긴 변 · 짧은 변으로 둔다.
        # 높이는 지면 위 높이다(밑면은 지면 제거로 잘려 보이지 않는다). 0 은 '모른다' —
        # 레이더는 크기를 주지 않는다.
        self.size_long = float(size_long)
        self.size_short = float(size_short)
        self.size_height = float(size_height)

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)

    @property
    def heading(self):
        """진행 방향 (rad). 정지해 있으면 의미가 없으니 0 을 낸다."""
        return math.atan2(self.vy, self.vx) if self.speed > 1e-3 else 0.0

    def distance_to(self, other):
        return math.hypot(self.x - other.x, self.y - other.y)

    def __repr__(self):
        return (f'Track({self.x:.1f}, {self.y:.1f}, '
                f'{self.speed:.1f} m/s, {self.source})')
