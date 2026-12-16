"""ground_truth — MORAI 참값을 인지 결과와 같은 타입으로 옮긴다. 가짜 MORAI 메시지로 본다."""

import math
from types import SimpleNamespace

import pytest
from builtin_interfaces.msg import Time

from eagleeye_common.odometry import planar_pose
from eagleeye_msgs.msg import TrackedObject, TrafficLight
from eagleeye_morai_io import ground_truth


def _vec(x=0.0, y=0.0, z=0.0):
    return SimpleNamespace(x=x, y=y, z=z)


def _header():
    return SimpleNamespace(stamp=Time(sec=12, nanosec=500))


def _obj(uid, obj_type, x=0.0, kmh=0.0, heading=0.0):
    return SimpleNamespace(unique_id=uid, type=obj_type, heading=heading,
                           velocity=_vec(kmh), position=_vec(x, 1.0, 0.0))


def test_ego_odometry_reads_back_through_planar_pose():
    status = SimpleNamespace(header=_header(), position=_vec(10.0, -3.0, 0.5),
                             velocity=_vec(4.2), heading=30.0,
                             angular_velocity=_vec(z=-10.0))
    odom = ground_truth.ego_odometry(status)
    # 제어 노드가 인지 pose 를 읽는 함수 그대로 읽힌다
    pose = planar_pose(odom)
    assert (pose.x, pose.y, pose.v) == pytest.approx((10.0, -3.0, 4.2))
    assert pose.yaw == pytest.approx(math.radians(30.0))
    assert odom.twist.twist.angular.z == pytest.approx(math.radians(-10.0))
    assert (odom.header.stamp.sec, odom.header.frame_id) == (12, 'map')


def test_object_tracks_maps_types_and_drops_ego():
    status = SimpleNamespace(
        header=_header(),
        npc_list=[_obj(3, 1, x=20.0, kmh=36.0, heading=90.0), _obj(1, -1)],
        pedestrian_list=[_obj(7, 0, x=5.0)],
        obstacle_list=[_obj(9, 2, x=8.0)])
    tracks = ground_truth.object_tracks(status)
    got = {t.id: t for t in tracks.objects}
    assert set(got) == {3, 7, 9}                        # -1(Ego) 는 빠진다
    assert got[3].classification == TrackedObject.CLASS_VEHICLE
    assert got[7].classification == TrackedObject.CLASS_PEDESTRIAN
    assert got[9].classification == TrackedObject.CLASS_OBSTACLE
    car = got[3]
    assert math.hypot(car.velocity.x, car.velocity.y) == pytest.approx(10.0)   # 36 km/h
    assert car.velocity.y == pytest.approx(10.0)         # heading 90° 방향
    assert (car.source, car.confidence) == (ground_truth.SOURCE, 1.0)
    assert car.tracking_status == 'GROUND_TRUTH'
    assert car.position_valid and car.velocity_valid and car.heading_valid
    assert car.measurement_accepted and car.measurement_age_ms == 0.0
    assert car.measurement_stamp.sec == status.header.stamp.sec
    assert tracks.end_to_end_latency_ms == -1.0
    assert not tracks.latency_clock_valid


def test_traffic_lights_keep_color_bits_in_id_order():
    msg = ground_truth.traffic_lights({'C2': 48, 'C1': 20, 'C3': 70000}, Time(sec=3))
    assert [(light.id, light.color) for light in msg.lights] == [('C1', 20), ('C2', 48), ('C3', 70000 & 0xFFFF)]
    assert (msg.source, msg.header.stamp.sec, msg.header.frame_id) == ('sim', 3, 'map')
    assert msg.lights[1].color & TrafficLight.COLOR_LEFT and msg.lights[1].color & TrafficLight.COLOR_GREEN
