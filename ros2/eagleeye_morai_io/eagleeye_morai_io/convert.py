"""MORAI 메시지 변환과 단위 정규화 — **`morai_ros2_msgs` 를 import 하는 파일은 이것 하나다.**

명세 03 §2.4-(7) 이 morai_io 에 준 책임 중 단위 정규화와 버전 전환이 여기 있다. 노드
(morai_io_node · lap_recorder)는 MORAI 메시지 타입도 여기서 가져다 쓰고, 나머지 모듈은
SI 단위(m/s, rad)의 평범한 값만 다룬다. 상위 패키지(eagleeye_control · eagleeye_decision)는
MORAI 를 전혀 모른다(요구사항 SIM-21).

    grep -rn "morai_ros2_msgs" eagleeye_morai_io --include=*.py | grep -v vendor
    → 이 파일만 나와야 한다

패키지 이름이 문서와 다르다. 명세는 `morai_msgs` 라고 적고 있으나 26.R1.H3
실제 설치본은 `morai_ros2_msgs` 다. rosbridge 쪽 타입 문자열은 여전히
`morai_msgs/...` 이므로(eagleeye_perception 의 morai_topics) 양쪽을 헷갈리지 않는다.

단위 함정 (reference/ROS2_통신메시지.md 확인) —
  * CtrlCmd.front_steer                정규화 -1~1. rad 이 아니다. 실제각 = 값 x 최대조향각
                                       부호는 조향각(좌측 +)과 반대 — to_front_steer()
  * EgoVehicleStatus.velocity          m/s
  * ObjectStatus.velocity              km/h   ← ego 와 다르다
  * EgoVehicleStatus.heading           deg
  * EgoVehicleStatus.angular_velocity  deg/s
"""

import math

from morai_ros2_msgs.msg import (  # noqa: F401 — 노드가 여기서 가져다 쓴다
    CtrlCmd,
    EgoVehicleStatus,
    Lamps,
    ObjectStatusList,
)

# longl_cmd_type. 넣지 않으면 0 으로 나가고 SIM 이 명령을 통째로 무시한다.
# 스로틀 · 브레이크로만 몬다 — 속도 PID 는 제어 노드에 있다(eagleeye_msgs/ControlCmd).
LONGL_THROTTLE = 1

KMH_TO_MS = 1.0 / 3.6


def _clamp(value, lo, hi):
    return max(lo, min(hi, value))


# ── 제어 명령 ─────────────────────────────────────────────
def sanitize_command(throttle, brake, steer_rad, max_steering_rad):
    """ControlCmd 값 → 보낼 (throttle, brake, steer_rad). 하나라도 유한하지 않으면 None.

    페달은 0~1, 조향은 ±최대조향각으로 자른다. **NaN 은 자르기로 막히지 않는다** —
    max(0.0, min(1.0, nan)) 은 1.0 이라 전 스로틀이 된다. None 을 받은 쪽이 제동으로 바꾼다.
    """
    if not all(math.isfinite(v) for v in (throttle, brake, steer_rad)):
        return None
    return (_clamp(float(throttle), 0.0, 1.0),
            _clamp(float(brake), 0.0, 1.0),
            _clamp(float(steer_rad), -max_steering_rad, max_steering_rad))


def to_front_steer(steer_rad, max_steering_rad):
    """조향각(rad, 좌측 +) → CtrlCmd.front_steer(-1~1, 부호 반대).

    규약은 MORAI ROS 2 주행 예제와 같다 — reference/morai_standard 의
    `ros_manager._to_front_steer()` 와 같은 식이다. 크기 실측은 그쪽 기록:
    0.1 → 3.625° · 0.2 → 7.25° · 0.4 → 14.5° = 보낸값 × 최대조향각(Niro 36.25°).

    gRPC `ControlVehicle.steer` 는 rad 좌측 + 라서 이 변환을 거치면 안 된다
    (SimBootstrap.drive).
    """
    return float(_clamp(-steer_rad / max_steering_rad, -1.0, 1.0))


def make_ctrl_cmd(throttle, brake, steer_rad, max_steering_rad):
    """보낼 명령 → CtrlCmd. ROS 2 규약(정규화 · 부호)은 여기서만 붙인다."""
    cmd = CtrlCmd()
    cmd.longl_cmd_type = LONGL_THROTTLE
    cmd.accel = float(_clamp(throttle, 0.0, 1.0))
    cmd.brake = float(_clamp(brake, 0.0, 1.0))
    cmd.front_steer = to_front_steer(steer_rad, max_steering_rad)
    cmd.rear_steer = 0.0
    return cmd


# ── 방향지시등 ────────────────────────────────────────────
# eagleeye_msgs ControlCmd.turn_signal 번호. gRPC VehicleTurnSignal 도 번호가 같다
# (UNSPECIFIED 0 · LEFT 1 · RIGHT 2 · ALL 3 — reference/부록-gRPC-API.md).
TURN_SIGNAL_OFF = 0
TURN_SIGNAL_LEFT = 1
TURN_SIGNAL_RIGHT = 2
TURN_SIGNAL_HAZARD = 3
TURN_SIGNAL_NAMES = {TURN_SIGNAL_OFF: '소등', TURN_SIGNAL_LEFT: '좌',
                     TURN_SIGNAL_RIGHT: '우', TURN_SIGNAL_HAZARD: '비상'}


def sanitize_turn_signal(value):
    """ControlCmd.turn_signal → 보낼 번호. 모르는 값은 소등으로 본다."""
    value = int(value)
    return value if value in TURN_SIGNAL_NAMES else TURN_SIGNAL_OFF


def make_lamps(signal):
    """방향지시 번호 → Lamps. ROS 2 Lamps 는 방향(turn_signal 0 · 1 · 2)과 비상(emergency_signal)을 따로 받는다."""
    lamps = Lamps()
    signal = sanitize_turn_signal(signal)
    hazard = signal == TURN_SIGNAL_HAZARD
    lamps.turn_signal = TURN_SIGNAL_OFF if hazard else signal
    lamps.emergency_signal = 1 if hazard else 0
    return lamps


# ── 참값 ──────────────────────────────────────────────────
def ego_speed(status):
    """EgoVehicleStatus → 종방향 속도 (m/s). velocity 는 이미 m/s 라 변환 없다."""
    return float(status.velocity.x)


def ego_heading_rad(status):
    """EgoVehicleStatus.heading (deg) → rad."""
    return math.radians(float(status.heading))


def ego_yaw_rate(status):
    """EgoVehicleStatus.angular_velocity.z (deg/s) → rad/s."""
    return math.radians(float(status.angular_velocity.z))


def object_speed(obj):
    """ObjectStatus → 속력 (m/s). 이쪽은 km/h 로 온다."""
    v = obj.velocity
    return math.hypot(v.x, v.y) * KMH_TO_MS


def object_heading_rad(obj):
    """ObjectStatus.heading → rad. 문서에 단위가 없다 — EgoVehicleStatus 처럼 deg 로 본다(미검증)."""
    return math.radians(float(obj.heading))
