"""Driver.execute 의 센서 객체 통로 — 길가 구조물은 거르고 경로 위 물체는 잡는다.

2026-09-13 K-City 838 m 지점: 경로 중심선에서 2.41 m 떨어진 LiDAR 객체 앞에서
vendor 차량 기준(2.5 m)에 걸려 목표 속도 0 으로 섰다. 그 배치를 직선 경로로 옮겨 본다.
"""

from eagleeye_control.driving.driver import Driver
from eagleeye_control.vendor.admodule.object_info import ObjectInfo
from eagleeye_control.vendor.admodule.vehicle_state import VehicleState

LIDAR_OBSTACLE = 2      # control_node.ADMODULE_TYPE[CLASS_OBSTACLE]
NPC_VEHICLE = 1


def make_driver():
    path = [(i * 0.5, 0.0) for i in range(400)]          # x 축 직선 200 m
    return Driver(path, cfg={'is_closed_path': False, 'hz': 10.0})


def start_state():
    return VehicleState(x=0.0, y=0.0, yaw=0.0, velocity=5.0)


def test_roadside_sensor_object_is_ignored():
    d = make_driver()
    roadside = ObjectInfo(x=8.8, y=-2.41, velocity=0.0,
                          object_type=LIDAR_OBSTACLE, name='lidar#0')
    d.execute(start_state(), [], sensor_objects=[roadside])
    assert d.sensor_in_path == 0
    assert d.acc_object_type is None
    assert d.target_velocity > 0.0


def test_sensor_object_on_path_stops():
    d = make_driver()
    ahead = ObjectInfo(x=8.8, y=0.5, velocity=0.0,
                       object_type=LIDAR_OBSTACLE, name='lidar#0')
    d.execute(start_state(), [], sensor_objects=[ahead])
    assert d.sensor_in_path == 1
    assert d.acc_object_type == LIDAR_OBSTACLE
    # 8.8 m − 차량 길이 4.667 m < 기본 간격 5 m → 목표 0
    assert d.target_velocity == 0.0


def test_ground_truth_object_keeps_vendor_threshold():
    d = make_driver()
    npc = ObjectInfo(x=8.8, y=-2.41, velocity=0.0, object_type=NPC_VEHICLE, name='npc')
    d.execute(start_state(), [npc])
    assert d.sensor_in_path == 0
    assert d.acc_object_type == NPC_VEHICLE
