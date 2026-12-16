"""Aeb — 긴급제동 판정 (S15P21A205-166).

자차는 원점에서 +x 방향(yaw 0)으로 달린다고 본다. 앞범퍼는 3.7 m 앞이다.
"""

import collections
import math

import pytest

from eagleeye_control.driving.aeb import Aeb, AebConfig

Track = collections.namedtuple('Track', 'x y vx vy id velocity_known')


def obj(front_m, lateral=0.0, speed=0.0, number=7, known=True):
    """앞범퍼에서 front_m 앞, 옆 lateral 인 물체. speed 는 자차와 같은 방향 속도."""
    return Track(3.7 + front_m, lateral, speed, 0.0, number, known)


def gate(**kw):
    # 판정 로직 시험은 한 틱만 부른다 — 확인 시간(confirm_sec)은 아래 두 시험에서 따로 켠다.
    kw.setdefault('confirm_sec', 0.0)
    return Aeb(AebConfig(**kw))


def fire(aeb, now, ego_v, tracks):
    return aeb.update(now, 0.0, 0.0, 0.0, ego_v, tracks)


def test_stationary_obstacle_inside_ttc_fires():
    # 20 m/s 로 달리는데 앞 20 m 에 선 물체 — TTC 1.0 s
    cmd = fire(gate(), 0.0, 20.0, [obj(20.0)])
    assert cmd is not None and cmd.reason == 'TTC'
    assert cmd.ttc_sec == pytest.approx(1.0) and cmd.gap_m == pytest.approx(20.0)
    assert cmd.closing_mps == pytest.approx(20.0)


def test_same_speed_lead_does_not_fire():
    """앞차가 같은 속도로 가면 다가오지 않는다 — 여기서 밟으면 순찰이 안 된다."""
    assert fire(gate(), 0.0, 20.0, [obj(15.0, speed=20.0)]) is None


def test_slower_lead_fires_only_when_the_closing_speed_matters():
    g = gate()
    # 2 m/s 만 빠르다 · 앞 30 m → TTC 15 s · 필요 감속 0.07 m/s²
    assert fire(g, 0.0, 20.0, [obj(30.0, speed=18.0)]) is None
    # 같은 속도차라도 3 m 앞이면 못 선다 — 필요 감속 0.67... 이 아니라 TTC 1.5 s
    cmd = fire(g, 0.0, 20.0, [obj(2.0, speed=18.0)])
    assert cmd is not None and cmd.reason == 'TTC'


def test_very_close_obstacle_fires_on_required_decel_even_with_long_ttc():
    """TTC 가 커도 그 거리에서 못 서면 밟는다."""
    # 30 m/s · 앞 60 m · 앞차 10 m/s → TTC 3.0 s(> 1.2) · 필요 감속 (20²)/(2·60) = 3.33
    assert fire(gate(decel_mps2=3.0), 0.0, 30.0, [obj(60.0, speed=10.0)]).reason == '감속도 한계'
    assert fire(gate(decel_mps2=6.0), 0.0, 30.0, [obj(60.0, speed=10.0)]) is None


def test_objects_beside_the_car_are_ignored():
    assert fire(gate(), 0.0, 20.0, [obj(20.0, lateral=2.0)]) is None
    assert fire(gate(), 0.0, 20.0, [obj(20.0, lateral=1.0)]) is not None


def test_objects_behind_or_too_far_are_ignored():
    assert fire(gate(), 0.0, 20.0, [obj(-1.0)]) is None          # 앞범퍼 뒤
    assert fire(gate(range_m=30.0), 0.0, 40.0, [obj(35.0)]) is None


def test_unknown_velocity_is_only_trusted_up_close():
    """갓 잡힌 트랙은 속도가 0 으로 온다 — 멀리서 그걸 정지 물체로 보면 앞차마다 밟는다."""
    g = gate(unknown_m=8.0)
    assert fire(g, 0.0, 20.0, [obj(20.0, known=False)]) is None
    assert fire(g, 0.0, 20.0, [obj(6.0, known=False)]) is not None


def test_creeping_car_does_not_brake_itself_stuck():
    assert fire(gate(min_speed_mps=1.0), 0.0, 0.5, [obj(1.0)]) is None


def test_brake_is_held_briefly_after_the_object_goes_away():
    g = gate(hold_sec=0.5)
    assert fire(g, 0.0, 20.0, [obj(20.0)]) is not None
    assert fire(g, 0.3, 20.0, []) is not None       # 인지가 한 프레임 놓쳤다 — 계속 잡는다
    assert fire(g, 0.6, 20.0, []) is None


def test_disabled_never_fires():
    assert fire(gate(enabled=False), 0.0, 20.0, [obj(5.0)]) is None


def test_the_nearest_threat_wins():
    cmd = fire(gate(), 0.0, 20.0, [obj(30.0, number=1), obj(10.0, number=2)])
    assert cmd.track_id == 2


def test_a_turn_does_not_fire_on_roadside_objects():
    """곡선을 돌 때 곧게 뻗은 상자로 보면 길가 물체에 걸린다 — 2026-09-16 K-City 실측 오작동."""
    g = gate()
    # 좌회전 중(조향 +0.25 rad · 반경 약 11 m). 20 m 앞에서 왼쪽으로 18 m 휘므로
    # 자차 정면에 놓인 물체는 지나갈 자리가 아니다.
    ahead = obj(20.0, lateral=0.0)
    assert g.update(0.0, 0.0, 0.0, 0.0, 20.0, [ahead], steer_rad=0.25) is None
    # 조향이 0 이면 그 물체는 그대로 위협이다
    g.reset()
    assert g.update(0.0, 0.0, 0.0, 0.0, 20.0, [ahead], steer_rad=0.0) is not None


def test_a_turn_still_fires_on_what_is_on_the_arc():
    """돌아 들어가는 자리에 있는 물체는 잡는다."""
    g = gate()
    # 조향 +0.05 rad → 곡률 0.0176/m. 앞범퍼 포함 23.7 m 앞이면 왼쪽으로 4.9 m 휜다
    on_arc = obj(20.0, lateral=4.9)
    assert g.update(0.0, 0.0, 0.0, 0.0, 20.0, [on_arc], steer_rad=0.05) is not None


def test_heading_is_respected():
    """자차가 북쪽(yaw 90°)을 보면 맵 +y 쪽 물체가 앞이다."""
    g = gate()
    north = Track(0.0, 3.7 + 20.0, 0.0, 0.0, 7, True)
    assert g.update(0.0, 0.0, 0.0, math.pi / 2, 20.0, [north]) is not None
    g.reset()
    assert g.update(0.0, 0.0, 0.0, 0.0, 20.0, [north]) is None


def test_one_frame_velocity_spike_does_not_brake():
    """인지 속도는 한 프레임씩 튄다 — 2026-09-22 KIAPI 실측에서 자차 15 m/s · 앞차 9.2 m/s 인데
    '접근 45.3 m/s' 로 나와 추종 중에 브레이크 1.0 이 걸렸다. confirm_sec 동안 이어져야 민다."""
    aeb = gate(confirm_sec=0.1)
    spike = obj(21.5, speed=-30.0, number=19)          # 앞차가 뒤로 30 m/s — 잡음
    assert aeb.update(0.0, 0.0, 0.0, 0.0, 15.0, [spike]) is None   # 첫 프레임엔 안 민다
    assert aeb.update(0.03, 0.0, 0.0, 0.0, 15.0, []) is None       # 잡음이 사라지면 그걸로 끝


def test_a_real_obstacle_still_brakes_after_confirm():
    """진짜로 가까워지면 confirm_sec 뒤에 민다 — 30 Hz 에서 세 프레임이다."""
    aeb = gate(confirm_sec=0.1)
    near = obj(8.0, number=2)                          # 정지 물체
    assert aeb.update(0.0, 0.0, 0.0, 0.0, 15.0, [near]) is None
    assert aeb.update(0.05, 0.0, 0.0, 0.0, 15.0, [near]) is None
    got = aeb.update(0.12, 0.0, 0.0, 0.0, 15.0, [near])
    assert got is not None and got.track_id == 2
