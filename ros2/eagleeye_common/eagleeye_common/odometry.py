"""nav_msgs/Odometry → 평면 pose. /perception/pose 를 읽는 노드가 같이 쓴다.

제어 노드 · 판단 노드 · 주행 기록기가 같은 토픽을 읽는다. 셋이 변환을 각자 적어 두면
한쪽만 고쳐졌을 때 같은 순간의 위치·방향이 노드마다 달라진다.

메시지 타입은 import 하지 않고 필드 이름만 본다 — ROS 없이 테스트할 수 있다.
"""

import collections
import math

# 맵 좌표 x · y (m), 진행 방향 yaw (rad), 종방향 속력 v (m/s).
PlanarPose = collections.namedtuple('PlanarPose', 'x y yaw v')


def quaternion_to_yaw(q):
    """쿼터니언 → yaw (rad).

    tf_transformations 는 ROS 2 기본 설치에 없어 따로 깔아야 하는데, 여기서
    필요한 것은 z 축 회전 하나뿐이라 그 의존을 새로 들이지 않는다.
    """
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def planar_pose(msg):
    """Odometry → PlanarPose. twist.twist.linear.x 는 차량 좌표계 종방향 속력(m/s)이다."""
    p = msg.pose.pose
    return PlanarPose(x=float(p.position.x), y=float(p.position.y),
                      yaw=quaternion_to_yaw(p.orientation),
                      v=float(msg.twist.twist.linear.x))
