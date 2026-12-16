"""Driver 목표 속도 — 감속도 제한 프로파일과 미리보기.

K-City 880 m 곡선(반경 7.5 m)에서 목표가 11 m 사이에 11.1 → 4.9 m/s 로 떨어졌고,
지금 선 점의 목표만 보던 속도 제어가 늦어 곡선에 1.5 m/s 빨리 들어갔다(횡오차 0.64 m).
"""

import math

import pytest

from eagleeye_control.driving.driver import Driver
from eagleeye_control.vendor.admodule.vehicle_state import VehicleState

SPACING = 0.5


def make_driver(**cfg):
    path = [(i * SPACING, 0.0) for i in range(400)]      # x 축 직선 200 m
    base = {'is_closed_path': False, 'hz': 10.0}
    base.update(cfg)
    return Driver(path, cfg=base)


def test_profile_never_drops_faster_than_decel_limit():
    d = make_driver(decel_limit=2.0)
    prof = d.path_manager.velocity_profile
    for i in range(len(prof) - 1):
        assert prof[i] <= math.sqrt(prof[i + 1] ** 2 + 2.0 * 2.0 * SPACING) + 1e-9, i


def test_open_path_ramps_down_before_the_end():
    d = make_driver(decel_limit=2.0)
    prof = d.path_manager.velocity_profile
    # vendor 는 끝 10 점을 0 으로 둔다. 그 바로 앞은 2 m/s² 로 설 수 있는 속도 이하
    assert prof[-11] <= math.sqrt(2.0 * 2.0 * SPACING) + 1e-9
    # 20 m 앞은 sqrt(2·2·20) = 8.94 m/s 이하 — 제한속도(11.1)보다 낮다
    assert prof[-50] < prof[0]


def test_preview_takes_minimum_over_distance_ahead():
    d = make_driver(speed_preview_sec=1.0)
    prof = d.path_manager.velocity_profile
    for i in range(len(prof)):
        prof[i] = 11.11
    prof[20] = 3.0                                     # 10 m 앞 급곡선
    fast = VehicleState(x=0.0, y=0.0, yaw=0.0, velocity=10.0)   # 1초 10 m → 20 점 앞까지
    slow = VehicleState(x=0.0, y=0.0, yaw=0.0, velocity=4.0)    # 1초 4 m → 8 점 앞까지
    _, v_fast = d._local_path(fast)
    _, v_slow = d._local_path(slow)
    assert v_fast == 3.0
    assert v_slow == 11.11


def test_speed_cap_limits_target_velocity():
    d = make_driver()
    state = VehicleState(x=10.0, y=0.0, yaw=0.0, velocity=5.0)
    d.execute(state, [], speed_cap=3.0)
    assert d.target_velocity == pytest.approx(3.0)
    d.execute(state, [], speed_cap=None)
    assert d.target_velocity > 3.0


def test_min_lookahead_merges_back_less_sharply():
    d = make_driver()
    off = VehicleState(x=10.0, y=3.0, yaw=0.0, velocity=3.0)     # 경로 왼쪽 3 m
    sharp, _ = d.execute(off, [])
    gentle, _ = d.execute(off, [], min_lookahead=8.0)
    assert sharp.front_steer < 0.0 and gentle.front_steer < 0.0   # 둘 다 경로 쪽(오른쪽)으로
    assert abs(gentle.front_steer) < abs(sharp.front_steer)
    assert d.pure_pursuit.min_lfd == d.cfg['min_lfd']              # 틱이 끝나면 되돌린다


def test_local_path_has_fixed_size_and_starts_at_nearest():
    d = make_driver()
    state = VehicleState(x=30.2, y=0.4, yaw=0.0, velocity=5.0)
    local_path, _ = d._local_path(state)
    assert len(local_path) == d.cfg['local_path_size']
    assert abs(float(local_path[0].x) - 30.0) < 1e-9


def test_chase_profile_is_faster_on_curves_and_swaps_in_and_out():
    # 추적 중에는 곡선 횡가속 · 상한을 넓힌 프로파일로 바꿔 끼운다(2026-09-25 — 앞차만큼 속도를 내야 한다)
    r = 60.0
    path = [(r * math.cos(k * 0.5 / r), r * math.sin(k * 0.5 / r)) for k in range(int(2 * math.pi * r / 0.5))]
    d = Driver(path, cfg={'is_closed_path': True, 'hz': 10.0, 'max_velocity': 80.0, 'lateral_accel': 2.8,
                          'chase_max_velocity': 110.0, 'chase_lateral_accel': 5.0})
    patrol = max(d.path_manager.velocity_profile)
    d.set_chasing(True)
    chase = max(d.path_manager.velocity_profile)
    assert patrol == pytest.approx(math.sqrt(r * 2.8), rel=0.05)
    assert chase == pytest.approx(math.sqrt(r * 5.0), rel=0.05)
    d.set_chasing(False)
    assert max(d.path_manager.velocity_profile) == pytest.approx(patrol)
    plain = Driver(path, cfg={'is_closed_path': True, 'hz': 10.0, 'max_velocity': 80.0, 'lateral_accel': 2.8})
    plain.set_chasing(True)                                   # 추적 프로파일이 없으면 그대로
    assert max(plain.path_manager.velocity_profile) == pytest.approx(patrol)
