"""주행 공격성 단계 — 추월 · 회피 · 차선 변경 · 추종 기준치. ROS 없이 돈다(S15P21A205-128).

단계는 1(매우 보수) ~ 5(매우 공격)다. 1 · 3 · 5 의 기준치를 표(ANCHORS)로 두고 실측으로 고친다. 2 · 4 는 양옆
단계의 가운데 값이다 — 시험은 1 · 3 · 5 에 모으고 사이 단계는 계산으로 둔다(2026-09-15 결정).

**차간은 여기서 정하지 않는다**(2026-09-22). 추종 차간 · SAFE-02 문턱은 판단 상태(순찰 15 m · 추적 5 m)가 정하고
(driving/follow.py · 제어 README 「모드별 차간」), 공격성은 추월 · 차선 변경 · 회피 여유만 정한다. 도로 제한속도
(SAFE-01)는 속도 프로파일이 지키므로, 여기에는 제한속도를 넘기는 항목을 두지 않는다.

제어 노드는 파라미터 driving.aggressiveness 로 단계를 받고, 주행 중 바뀌면 profile() 로 새 기준치를 통째로 바꿔
끼운다. 기준치를 쓰는 곳 — 차선 변경(S15P21A205-129) · 추월(130) · 회피(131) · 추종(98).
"""

import dataclasses
from dataclasses import dataclass

LEVELS = (1, 2, 3, 4, 5)
DEFAULT_LEVEL = 3
LEVEL_NAMES = {1: '매우 보수', 2: '보수', 3: '보통', 4: '공격', 5: '매우 공격'}


@dataclass(frozen=True)
class ManeuverProfile:
    overtake_speed_gap_mps: float    # 앞차가 목표 속도보다 이만큼 느리면 추월을 생각한다
    overtake_hold_sec: float         # 그 상태가 이만큼 이어져야 추월을 요청한다
    lane_front_gap_m: float          # 옮겨 갈 차로의 앞 빈 거리가 이만큼은 돼야 옮긴다
    lane_rear_ttc_sec: float         # 옮겨 갈 차로의 뒤차와 부딪칠 때까지 시간(TTC)이 이만큼은 돼야 옮긴다
    lane_change_sec: float           # 옆 차로로 넘어가는 데 들이는 시간
    max_lateral_accel_mps2: float    # 넘어갈 때 허용하는 횡가속
    avoid_side_clearance_m: float    # 차로 안에서 비껴갈 때 물체와 차체 사이에 둘 여유


# 1 · 3 · 5 기준치 — 초안이다. 실측으로 고치면 제어 README 「주행 공격성」 표에 근거를 남긴다.
ANCHORS = {
    1: ManeuverProfile(5.0, 8.0, 50.0, 6.0, 5.0, 1.0, 1.5),
    3: ManeuverProfile(3.0, 4.0, 30.0, 4.0, 4.0, 2.0, 1.0),
    # 5 는 추적(tracking_level)에서 쓴다 — 대상의 칼치기를 따라 2 s 에 옮긴다. 3 s · 3.0 m/s² 일 때는 대상이 옮기고
    # 5 s 가까이 지나서야 옆 차로에 들어가 다음 칼치기를 놓쳤다(2026-09-26 KIAPI 실측). 3.8 m 를 2 s 면 횡가속 4.7 m/s².
    5: ManeuverProfile(1.5, 2.0, 20.0, 2.5, 2.0, 5.0, 0.6),
}


def _midpoint(a, b):
    return ManeuverProfile(**{f.name: (getattr(a, f.name) + getattr(b, f.name)) / 2.0
                              for f in dataclasses.fields(ManeuverProfile)})


def profile(level):
    """단계 → 기준치. 1~5 정수가 아니면 ValueError — bool · 실수 · 문자열도 받지 않는다."""
    if isinstance(level, bool) or not isinstance(level, int) or level not in LEVELS:
        raise ValueError(f'공격성 단계는 1~5 정수다: {level!r}')
    return ANCHORS.get(level) or _midpoint(ANCHORS[level - 1], ANCHORS[level + 1])


def describe(level):
    """로그용 한 줄 — '3(보통) — 추월 속도차 3.0 m/s · 4.0 s 지속 · 옆 차로 앞 30 m · 뒤차 TTC 4.0 s · …'."""
    p = profile(level)
    return (f'{level}({LEVEL_NAMES[level]}) — 추월 속도차 {p.overtake_speed_gap_mps:g} m/s · '
            f'{p.overtake_hold_sec:g} s 지속 · 옆 차로 앞 {p.lane_front_gap_m:g} m · '
            f'뒤차 TTC {p.lane_rear_ttc_sec:g} s · 차선 변경 {p.lane_change_sec:g} s · '
            f'횡가속 {p.max_lateral_accel_mps2:g} m/s² · 측면 여유 {p.avoid_side_clearance_m:g} m')
