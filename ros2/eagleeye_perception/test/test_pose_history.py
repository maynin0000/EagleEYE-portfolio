"""PoseHistory · Localization.pose_at — 센서 프레임을 헤더 시각의 pose 로 옮기는지.

마지막 테스트가 S15P21A205-92 의 재현이다. 우회전 중인 차가 0.15 s 전에 찍힌 LiDAR 프레임을
받는다. 도착 순간의 pose 로 옮기면 경로 밖 기둥이 옆으로 1.5 m 넘게 밀리고, 헤더 시각의
pose 로 옮기면 제자리에 놓인다.
"""

import math

import numpy as np
import pytest

from eagleeye_perception.perception.lidar_cluster import LidarClusterer
from eagleeye_perception.perception.localization import Localization, wgs84_to_utm
from eagleeye_perception.perception.pose_history import PoseHistory

LAT, LON = 37.24, 126.77
EAST, NORTH = wgs84_to_utm(LAT, LON)


def feed_gps(loc, x, y, stamp):
    """맵 좌표 (x, y) 가 나오도록 오프셋을 맞춰 GPS 한 프레임을 넣는다."""
    loc.update_gps(LAT, LON, EAST - x, NORTH - y, stamp)


def feed_imu(loc, yaw, stamp):
    loc.update_imu(0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0), stamp)


def test_interpolates_position_and_yaw():
    h = PoseHistory()
    h.add_position(10.0, 0.0, 0.0)
    h.add_position(10.1, 1.0, 2.0)
    h.add_yaw(10.0, 0.0)
    h.add_yaw(10.1, 0.2)
    assert h.at(10.05) == pytest.approx((0.5, 1.0, 0.1))


def test_yaw_interpolates_across_pi():
    h = PoseHistory()
    h.add_position(0.0, 0.0, 0.0)
    h.add_yaw(0.0, math.pi - 0.1)
    h.add_yaw(1.0, -math.pi + 0.1)
    # 가운데는 ±π 다. 이어 붙이지 않으면 0 이 되어 반 바퀴 돈 것이 된다.
    assert abs(h.at(0.5)[2]) == pytest.approx(math.pi)


def test_before_oldest_sample_uses_oldest():
    h = PoseHistory()
    h.add_position(5.0, 1.0, 1.0)
    h.add_position(5.1, 2.0, 1.0)
    h.add_yaw(5.0, 0.3)
    assert h.at(4.0) == pytest.approx((1.0, 1.0, 0.3))


def test_extrapolates_briefly_past_newest():
    h = PoseHistory()
    h.add_position(0.0, 0.0, 0.0)
    h.add_position(0.1, 1.0, 0.0)          # 10 m/s
    h.add_yaw(0.0, 0.0)
    assert h.at(0.15)[0] == pytest.approx(1.5)
    assert h.at(5.0)[0] == pytest.approx(3.0)     # 0.2 s 까지만 연장


def test_old_samples_are_dropped_and_out_of_order_ignored():
    h = PoseHistory(window_sec=1.0)
    for i in range(7):
        h.add_yaw(i * 0.5, i * 0.1)
    h.add_position(0.0, 0.0, 0.0)
    h.add_yaw(1.0, 9.0)                    # 거꾸로 온 표본
    assert h.at(0.0)[2] == pytest.approx(0.4)     # 2.0 s 표본이 가장 오래된 것
    assert h.lag(2.5) == pytest.approx(0.5)


def test_localization_pose_at_and_lag():
    loc = Localization(antenna_xy=(0.0, 0.0))
    feed_imu(loc, 0.0, 100.0)
    feed_gps(loc, 0.0, 0.0, 100.0)
    feed_gps(loc, 1.0, 0.0, 100.1)
    feed_imu(loc, -0.2, 100.2)
    x, y, yaw = loc.pose_at(100.05)
    assert (x, y) == pytest.approx((0.5, 0.0), abs=1e-6)
    assert yaw == pytest.approx(-0.05)
    assert loc.lag(100.0) == pytest.approx(0.2)


def test_late_lidar_frame_keeps_roadside_pole_in_place():
    """우회전 중 0.15 s 늦게 온 LiDAR 프레임 — 헤더 시각 pose 는 기둥을 제자리에 둔다."""
    loc = Localization(antenna_xy=(0.0, 0.0))
    scan_t, now_t = 200.0, 200.15
    # 스캔 순간 차는 원점 · 동쪽. 0.15 s 뒤 0.75 m 나아가며 오른쪽으로 0.1 rad(요레이트 38°/s) 돌았다.
    feed_imu(loc, 0.0, scan_t)
    feed_gps(loc, 0.0, 0.0, scan_t)
    feed_gps(loc, 0.75, 0.0, now_t)
    feed_imu(loc, -0.1, now_t)

    pole = np.array([20.0, -3.0])                 # 경로(x 축) 오른쪽 3 m
    clusterer = LidarClusterer()
    mx, my, mz = clusterer.mount
    rng = np.random.default_rng(0)
    # 스캔 순간 pose 가 원점 · yaw 0 이라 차량 좌표 = 맵 좌표. 센서 좌표로 장착 오프셋을 뺀다.
    pts = np.column_stack([
        pole[0] - mx + rng.uniform(-0.1, 0.1, 40),
        pole[1] - my + rng.uniform(-0.1, 0.1, 40),
        rng.uniform(0.8, 1.6, 40) - mz,
    ]).astype(np.float32)

    aligned = clusterer.detect(pts, *loc.pose_at(scan_t))
    arrival = clusterer.detect(pts, loc.x, loc.y, loc.yaw)
    assert len(aligned) == len(arrival) == 1
    assert math.hypot(aligned[0].x - pole[0], aligned[0].y - pole[1]) < 0.2
    assert math.hypot(arrival[0].x - pole[0], arrival[0].y - pole[1]) > 1.5
