"""Driver.execute lateral_offset — 차선 변경이 지역 경로를 옆 차로로 민다. 조향 · 센서 객체 통로가 민 경로를 본다 (S15P21A205-129)."""

import pytest

from eagleeye_control.driving.driver import Driver
from eagleeye_control.vendor.admodule.object_info import ObjectInfo
from eagleeye_control.vendor.admodule.vehicle_state import VehicleState

LIDAR_OBSTACLE = 2      # control_node.ADMODULE_TYPE[CLASS_OBSTACLE]


def make_driver():
    return Driver([(i * 0.5, 0.0) for i in range(400)], cfg={'is_closed_path': False, 'hz': 10.0})


def start_state():
    return VehicleState(x=0.0, y=0.0, yaw=0.0, velocity=5.0)


def test_offset_moves_the_local_path_and_steers_toward_it():
    d = make_driver()
    control, path = d.execute(start_state(), [], lateral_offset=lambda ahead: 3.5)
    assert all(p.y == pytest.approx(3.5) for p in path)
    assert control.front_steer > 0.0                                   # 왼쪽으로 꺾는다
    straight, base = d.execute(start_state(), [])
    assert all(p.y == pytest.approx(0.0) for p in base)
    assert straight.front_steer == pytest.approx(0.0, abs=1e-6)


def test_offset_moves_the_sensor_corridor_to_the_new_lane():
    d = make_driver()
    in_left_lane = ObjectInfo(x=12.0, y=3.5, velocity=0.0, object_type=LIDAR_OBSTACLE, name='lidar#1')
    d.execute(start_state(), [], sensor_objects=[in_left_lane])
    assert d.sensor_in_path == 0
    d.execute(start_state(), [], sensor_objects=[in_left_lane], lateral_offset=lambda ahead: 3.5)
    assert d.sensor_in_path == 1
