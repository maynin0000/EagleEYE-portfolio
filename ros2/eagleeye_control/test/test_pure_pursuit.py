"""조향 Pure Pursuit — 목표점 보간 · 짧은 경로 · 정지 중 조향 유지 (S15P21A205-252).

2026-09-28 상암 sc_test6 — 앞보기가 하한 2 m 에 걸리는 저속(3~6 m/s)에서 목표점이 경로점 간격 0.5 m 씩
건너뛰어 조향이 +15° · −13° · +19° 로 뒤집혔고, 선 채로 −21° 까지 감긴 뒤 출발해 옆으로 튀었다.
"""

import math

import pytest

from eagleeye_control.driving.driver import Driver
from eagleeye_control.driving.pure_pursuit import PurePursuit
from eagleeye_control.vendor.admodule.point import Point
from eagleeye_control.vendor.admodule.pure_pursuit import PurePursuit as VendorPurePursuit
from eagleeye_control.vendor.admodule.vehicle_state import VehicleState

L = 2.845
SPACING = 0.5


def straight(n=100, y=0.0):
    return [Point(i * SPACING, y) for i in range(n)]


def steer(pp_cls, path, state, min_lfd=2.0):
    pp = pp_cls(lfd_gain=0.65, wheelbase=L, min_lfd=min_lfd, max_lfd=30.0)
    pp.path = path
    pp.vehicle_state = state
    return pp.calculate_steering_angle()


def test_matches_vendor_when_lookahead_lands_on_a_point():
    # 차가 경로점 위에 있고 lfd 가 간격의 배수면 목표점이 경로점과 겹친다 — 원본과 같아야 한다
    path = straight(y=0.0)
    on = VehicleState(x=10.0, y=0.0, yaw=0.05, velocity=1.0)        # lfd = 하한 2.0 → 목표 (12.0, 0)
    assert steer(PurePursuit, path, on) == pytest.approx(steer(VendorPurePursuit, path, on), abs=1e-9)
    assert steer(PurePursuit, path, on) < 0.0                       # 왼쪽으로 틀어져 있다 → 오른쪽으로


def test_steering_changes_smoothly_as_the_car_moves():
    # 경로 왼쪽 0.2 m 에서 0.05 m 씩 앞으로 — 원본은 목표점이 0.5 m 씩 건너뛰어 조향이 계단처럼 튄다
    path = straight(y=0.0)
    ours, vendor = [], []
    for k in range(40):
        s = VehicleState(x=10.0 + 0.05 * k, y=0.2, yaw=0.0, velocity=1.0)
        ours.append(steer(PurePursuit, path, s))
        vendor.append(steer(VendorPurePursuit, path, s))
    jump = lambda xs: max(abs(b - a) for a, b in zip(xs, xs[1:]))
    assert jump(ours) < math.radians(0.2)
    assert jump(vendor) > 5 * jump(ours)
    # 제자리에서 앞으로만 옮겼으니 보간한 조향은 거의 같다
    assert max(ours) - min(ours) < math.radians(0.5)


def test_interpolated_target_is_exactly_lookahead_away():
    pp = PurePursuit(lfd_gain=0.65, wheelbase=L, min_lfd=4.0, max_lfd=30.0)
    pp.path = straight(y=0.0)
    pp.vehicle_state = VehicleState(x=10.13, y=0.37, yaw=0.1, velocity=2.0)
    rx, ry, ld = pp.target()
    assert ld == pytest.approx(4.0)
    assert math.hypot(rx, ry) == pytest.approx(4.0, abs=1e-9)
    assert rx > 0.0


def test_short_path_aims_at_its_far_end_instead_of_going_straight():
    # 지역 경로(점 4개 · 1.5 m)가 lfd 보다 짧다. 원본은 조향 0 을 낸다
    path = [Point(10.0 + i * SPACING, 1.0) for i in range(4)]
    state = VehicleState(x=10.0, y=0.0, yaw=0.0, velocity=10.0)     # lfd 6.5 m
    assert steer(VendorPurePursuit, path, state) == 0.0
    assert steer(PurePursuit, path, state) > 0.0                    # 경로가 왼쪽 → 왼쪽으로


def test_far_off_path_keeps_vendor_behaviour():
    # 앞쪽 첫 점부터 lfd 밖(경로 옆 3 m · 복귀 RETURN) — 원본과 같은 점 · 같은 분모
    path = straight(y=0.0)
    state = VehicleState(x=10.0, y=3.0, yaw=0.0, velocity=1.0)
    assert steer(PurePursuit, path, state) == pytest.approx(steer(VendorPurePursuit, path, state), abs=1e-9)


def test_no_point_ahead_gives_zero():
    path = [Point(-5.0 + i * SPACING, 0.0) for i in range(5)]      # 전부 뒤
    assert steer(PurePursuit, path, VehicleState(x=0.0, y=0.0, yaw=0.0, velocity=3.0)) == 0.0


def make_driver(**cfg):
    base = {'is_closed_path': False, 'hz': 10.0}
    base.update(cfg)
    return Driver([(i * SPACING, 0.0) for i in range(400)], cfg=base)


def test_driver_holds_steering_while_stopped():
    d = make_driver()
    moving, _ = d.execute(VehicleState(x=10.0, y=0.3, yaw=0.0, velocity=2.0), [])
    assert moving.front_steer < 0.0
    # 선 채로 오차가 더 커져도 조향을 더 감지 않는다
    stopped, _ = d.execute(VehicleState(x=10.0, y=0.8, yaw=0.3, velocity=0.1), [])
    assert stopped.front_steer == pytest.approx(moving.front_steer)
    # 다시 움직이면 새로 낸다
    again, _ = d.execute(VehicleState(x=10.0, y=0.8, yaw=0.3, velocity=1.0), [])
    assert again.front_steer != pytest.approx(moving.front_steer)


def test_driver_hold_can_be_turned_off():
    d = make_driver(steer_hold_speed=0.0)
    out, _ = d.execute(VehicleState(x=10.0, y=0.5, yaw=0.0, velocity=0.0), [])
    assert out.front_steer < 0.0


def test_default_min_lookahead_is_four_metres():
    d = make_driver()
    assert d.pure_pursuit.min_lfd == pytest.approx(4.0)
    assert isinstance(d.pure_pursuit, PurePursuit)
