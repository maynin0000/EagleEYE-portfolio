"""lane_occupancy — 가짜 트랙으로 옆 차로 앞 · 옆 · 뒤 점유와 공격성 단계별 기준을 본다 (S15P21A205-129)."""

import pytest

from eagleeye_control.driving import aggressiveness
from eagleeye_control.driving.lane_occupancy import OccupancyConfig, Track, blockers, describe
from eagleeye_control.driving.path_frame import PathFrame

SPACING = 0.5
HINT = 200                          # 자차 x 100 m
EGO_X = HINT * SPACING
V_EGO = 8.0
CFG = OccupancyConfig()
REAR_M = CFG.length_m - CFG.front_m
LEVEL3 = aggressiveness.profile(3)
FRAME = PathFrame([(i * SPACING, 0.0) for i in range(801)], False, SPACING)      # x 축 400 m


def car(rel, lateral=3.0, speed=V_EGO, known=True, number=7):
    """자차 기준 rel m 앞(뒤는 음수) · 경로 왼쪽 lateral m 에서 x 방향으로 speed 로 가는 트랙."""
    return Track(EGO_X + rel, lateral, speed, 0.0, number, 'lidar', known)


def check(*tracks, profile=LEVEL3, center=lambda rel: 3.0):
    return blockers(tracks, FRAME, HINT, V_EGO, center, profile, CFG)


def test_empty_lane_is_clear():
    assert check() == []


def test_vehicle_ahead_inside_the_front_gap_blocks_when_we_close_on_it():
    (b,) = check(car(20.0, speed=0.0))                                  # 선 차 — 8 m/s 로 다가간다
    assert b.zone == '앞' and b.gap == pytest.approx(20.0 - CFG.front_m)
    assert check(car(40.0, speed=0.0)) == []                           # 36.3 m ≥ 30 m


def test_vehicle_ahead_that_keeps_pace_does_not_block():
    """같이 달리거나 멀어지는 앞차는 앞 공간이 줄지 않는다 — 최소 간격만 지키면 그 뒤로 들어간다.

    2026-09-25 KIAPI 실측 — 추월 뒤 경로 차로 26 m 앞의 레이더 헛트랙에 복귀가 20 초 넘게 묶였다.
    """
    assert check(car(20.0, speed=V_EGO)) == []                          # 같은 속도
    assert check(car(20.0, speed=V_EGO + 3.0)) == []                    # 멀어진다
    assert check(car(20.0, speed=V_EGO - 3.0)) == []                    # 16 m 에 3 m/s — TTC 5 s


def test_vehicle_ahead_too_close_blocks_whatever_its_speed():
    (b,) = check(car(10.0, speed=V_EGO + 3.0))                          # 6.3 m < 8 m
    assert b.zone == '앞'


def test_vehicle_ahead_with_unknown_speed_still_blocks_inside_the_front_gap():
    assert [b.zone for b in check(car(20.0, speed=V_EGO, known=False))] == ['앞']


def test_front_gap_follows_aggressiveness():
    ahead = car(26.0, speed=0.0)                                        # 앞범퍼에서 22.3 m · 선 차
    assert check(ahead, profile=aggressiveness.profile(5)) == []        # 20 m
    assert [b.zone for b in check(ahead, profile=aggressiveness.profile(1))] == ['앞']      # 50 m


def test_vehicle_alongside_blocks_whatever_its_speed():
    assert [b.zone for b in check(car(0.0, speed=0.0))] == ['옆']
    assert [b.zone for b in check(car(-3.5, lateral=2.2))] == ['옆']


def test_rear_vehicle_blocks_only_when_ttc_is_short():
    (b,) = check(car(-20.0, speed=14.0))                                # 6 m/s 로 다가온다
    assert b.zone == '뒤' and b.ttc == pytest.approx((20.0 - REAR_M) / 6.0)
    assert check(car(-20.0, speed=9.0)) == []                           # 1 m/s — 19 s
    assert check(car(-20.0, speed=5.0)) == []                           # 멀어진다


def test_rear_vehicle_with_unknown_speed_blocks_only_when_near():
    assert [b.zone for b in check(car(-10.0, speed=0.0, known=False))] == ['뒤']
    assert check(car(-30.0, speed=0.0, known=False)) == []


def test_objects_outside_the_target_lane_or_range_are_ignored():
    assert check(car(10.0, lateral=0.2), car(10.0, lateral=5.5)) == []  # 내 차로 · 목표 차로 밖
    assert check(car(-45.0, speed=20.0)) == []                          # 뒤 40 m 너머
    assert [b.zone for b in check(car(10.0, lateral=0.3), center=lambda rel: 0.0)] == ['앞']   # 경로 차로로 돌아갈 때


def test_blockers_are_sorted_by_gap_and_described():
    found = check(car(25.0, speed=0.0, number=3), car(-20.0, speed=14.0, number=9))
    assert [b.zone for b in found] == ['뒤', '앞']                     # 19.0 m · 21.3 m
    assert describe(found[0]) == '뒤 lidar#9 19.0 m · TTC 3.2 s'
    assert describe(found[1]).startswith('앞 lidar#3 21.3 m')
