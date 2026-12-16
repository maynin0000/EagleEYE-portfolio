"""Localization — GPS+IMU 측위. WGS84→UTM · 안테나 보정 · 위치 미분 속도 · 음영 구간. ROS 없이 돈다."""

import math

import pytest

from eagleeye_perception.perception.localization import (MAX_GPS_DT, MIN_GPS_DT, Localization,
                                                          quaternion_to_yaw, wgs84_to_utm)

LAT, LON = 37.24, 126.77
EAST, NORTH = wgs84_to_utm(LAT, LON)


def test_utm_zone52_center_meridian_and_scale():
    # 중앙 자오선(129°E)은 easting 이 false easting 500,000 그대로, 적도는 northing 0
    e, n = wgs84_to_utm(0.0, 129.0)
    assert e == pytest.approx(500000.0, abs=1e-6)
    assert n == pytest.approx(0.0, abs=1e-6)
    # 위도 1° 는 자오선 호장 약 110.57 km × 축척 0.9996
    _, n1 = wgs84_to_utm(1.0, 129.0)
    assert n1 == pytest.approx(110574.0 * 0.9996, rel=1e-3)
    # 동쪽으로 가면 easting 이 는다. 서울 근처 1 km 동쪽은 약 1 km
    e_a, _ = wgs84_to_utm(37.5, 127.0)
    e_b, _ = wgs84_to_utm(37.5, 127.0 + 1.0 / (111.32 * math.cos(math.radians(37.5))))
    assert e_b - e_a == pytest.approx(1000.0, rel=0.01)


def test_quaternion_to_yaw_round_trip():
    for yaw in (-3.0, -1.0, 0.0, 0.5, 2.5):
        assert quaternion_to_yaw(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)) == pytest.approx(yaw)


def test_map_offset_and_antenna_correction():
    loc = Localization(antenna_xy=(1.368, 0.0))
    loc.update_imu(0.0, 0.0, 0.0, 1.0, 0.0)                     # yaw 0 → 안테나가 +x 앞
    loc.update_gps(LAT, LON, EAST - 100.0, NORTH - 200.0, 0.0)  # 맵 좌표 (100, 200) 이 나오는 오프셋
    assert loc.ready
    # 안테나가 차량 원점 앞 1.368 m 라 원점은 그만큼 뒤다
    assert (loc.x, loc.y) == pytest.approx((100.0 - 1.368, 200.0))
    # yaw 90° 면 보정이 y 축으로 돈다
    loc.update_imu(0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4), 0.1)
    loc.update_gps(LAT, LON, EAST - 100.0, NORTH - 200.0, 0.1)
    assert (loc.x, loc.y) == pytest.approx((100.0, 200.0 - 1.368), abs=1e-6)


def test_speed_from_position_difference_with_low_pass():
    loc = Localization(antenna_xy=(0.0, 0.0), speed_alpha=0.3)
    loc.update_imu(0.0, 0.0, 0.0, 1.0, 0.0)
    loc.update_gps(LAT, LON, EAST, NORTH, 0.0)
    assert loc.velocity == 0.0
    loc.update_gps(LAT, LON, EAST - 1.0, NORTH, 0.1)             # 0.1 s 에 1 m → 10 m/s
    assert loc.velocity == pytest.approx(0.3 * 10.0)
    loc.update_gps(LAT, LON, EAST - 2.0, NORTH, 0.2)
    assert loc.velocity == pytest.approx(0.3 * 10.0 + 0.7 * 3.0)


@pytest.mark.parametrize('dt', [MIN_GPS_DT / 10, MAX_GPS_DT * 2])
def test_speed_ignores_bunched_or_gapped_frames(dt):
    # 밀린 프레임을 몰아 처리하면 1 ms 간격으로 콜백이 오고(200 m/s), 끊겼다 오면 한 번에 나눈다.
    # 둘 다 위치는 갱신하되 속도는 건드리지 않는다
    loc = Localization(antenna_xy=(0.0, 0.0))
    loc.update_gps(LAT, LON, EAST, NORTH, 0.0)
    loc.update_gps(LAT, LON, EAST - 1.0, NORTH, 0.1)
    before = loc.velocity
    loc.update_gps(LAT, LON, EAST - 3.0, NORTH, 0.1 + dt)
    assert loc.velocity == before
    assert loc.x == pytest.approx(3.0)


def test_shadow_zone_keeps_previous_fix_and_zero_quaternion_is_ignored():
    loc = Localization(antenna_xy=(0.0, 0.0))
    assert loc.update_gps(0.0, 0.0, 0.0, 0.0, 0.0) is False     # 음영 — 적도로 튀면 안 된다
    assert not loc.has_gps and loc.x is None
    loc.update_gps(LAT, LON, EAST - 5.0, NORTH, 0.0)
    assert loc.update_gps(0.0, 0.0, 0.0, 0.0, 0.1) is False
    assert loc.x == pytest.approx(5.0)
    assert loc.update_imu(0.0, 0.0, 0.0, 0.0) is False
    assert not loc.has_imu and not loc.ready
    loc.update_imu(0.0, 0.0, 0.0, 1.0)
    assert loc.ready and loc.fix_stamp == 0.0
