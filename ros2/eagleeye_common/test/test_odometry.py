"""odometry.planar_pose — /perception/pose 를 읽는 노드들이 같은 값을 얻는지."""

import math
from types import SimpleNamespace as NS

import pytest

from eagleeye_common.odometry import planar_pose, quaternion_to_yaw


def odometry(x, y, yaw, v):
    q = NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))
    return NS(pose=NS(pose=NS(position=NS(x=x, y=y, z=0.0), orientation=q)),
              twist=NS(twist=NS(linear=NS(x=v, y=0.0, z=0.0))))


@pytest.mark.parametrize('yaw', [0.0, math.pi / 2, -math.pi / 2, 3.0, -3.0])
def test_quaternion_round_trip(yaw):
    q = odometry(0, 0, yaw, 0).pose.pose.orientation
    assert quaternion_to_yaw(q) == pytest.approx(yaw)


def test_planar_pose_fields():
    p = planar_pose(odometry(12.5, -3.0, math.pi / 2, 8.9))
    assert (p.x, p.y, p.v) == pytest.approx((12.5, -3.0, 8.9))
    assert p.yaw == pytest.approx(math.pi / 2)
