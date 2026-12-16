"""MORAI 참값 → 내부 타입(SI 단위). morai_io_node 가 /ground_truth/* 로 낸다.

참값은 **평가와 제어 노드 use_gt 전용**이다 — 명세 07 GT 사용 규칙. 운영 경로에서는 아무도
구독하지 않는다. 신호 상태만 예외다 — 카메라 신호 인지가 없어 제어 노드가 운영 경로에서 구독한다(S15P21A205-100).
상위 노드는 MORAI 타입 대신 인지 결과와 같은 타입으로 받는다.

  /ego_vehicle_status  EgoVehicleStatus  →  /ground_truth/ego      nav_msgs/Odometry       (/perception/pose 와 같은 배치)
  /object_status       ObjectStatusList  →  /ground_truth/objects  TrackedObjectArray      (/perception/tracks 와 같은 타입)
  gRPC 신호 상태       {신호 id: 색 비트} → /ground_truth/traffic_lights  TrafficLightArray (카메라 신호 인지와 같은 타입)

같은 타입이라 받는 쪽이 같은 코드(odometry.planar_pose · track_to_object_info)로 읽는다.

MORAI 메시지 타입은 import 하지 않는다 — 필드와 단위 변환(convert.py)만 쓴다.
"""

import math

from geometry_msgs.msg import Point, Quaternion, Vector3
from nav_msgs.msg import Odometry

from eagleeye_msgs.msg import TrackedObject, TrackedObjectArray, TrafficLight, TrafficLightArray

from . import convert

# 좌표계 이름. 인지 pose(/perception/pose)와 같다.
FRAME_MAP = 'map'
FRAME_BASE = 'base_link'

# MORAI ObjectStatus.type → TrackedObject.classification.
#   MORAI   -1 Ego · 0 보행자 · 1 NPC 차량 · 2 정적 장애물
# 표에 없는 값(-1 Ego)은 목록에서 뺀다. 자기 자신을 전방 장애물로 잡으면 ACC 가 목표 속도를
# 0 으로 묶어 출발하지 못한다. 명세 07 은 다중 Ego 에서 Ego #2 도 -1 로 온다고 적었다 — 그때는
# 자기 자신만 골라 빼야 한다.
OBJECT_CLASS = {
    0: TrackedObject.CLASS_PEDESTRIAN,
    1: TrackedObject.CLASS_VEHICLE,
    2: TrackedObject.CLASS_OBSTACLE,
}

# 참값으로 올린 객체의 TrackedObject.source. 인지 결과('lidar' · 'radar')와 갈라 보려고 둔다.
SOURCE = 'ground_truth'

# 시뮬레이터 신호 상태로 올린 TrafficLightArray.source. 카메라 인지는 'camera' 를 낸다.
TRAFFIC_LIGHT_SOURCE = 'sim'


def yaw_quaternion(yaw):
    """yaw (rad) → z 축 회전 쿼터니언."""
    return Quaternion(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))


def ego_odometry(status):
    """EgoVehicleStatus → nav_msgs/Odometry.

    twist.twist.linear.x 에 종방향 속도(m/s), angular.z 에 요레이트(rad/s)를 싣는다. 헤더 시각은
    MORAI 가 준 값 그대로다 — 비어 있으면 부르는 쪽이 채운다.
    """
    odom = Odometry()
    odom.header.stamp = status.header.stamp
    odom.header.frame_id = FRAME_MAP
    odom.child_frame_id = FRAME_BASE
    p = status.position
    odom.pose.pose.position = Point(x=float(p.x), y=float(p.y), z=float(p.z))
    odom.pose.pose.orientation = yaw_quaternion(convert.ego_heading_rad(status))
    odom.twist.twist.linear.x = convert.ego_speed(status)
    odom.twist.twist.angular.z = convert.ego_yaw_rate(status)
    return odom


def object_tracks(status_list):
    """ObjectStatusList → eagleeye_msgs/TrackedObjectArray.

    속도는 크기(km/h → m/s)를 heading 방향으로 놓는다. ObjectStatus.velocity 가 어느 좌표계의
    성분인지 문서에 없어 크기만 믿는다 — 제어 노드도 속도는 크기만 쓴다.
    """
    tracks = TrackedObjectArray()
    tracks.header.stamp = status_list.header.stamp
    tracks.header.frame_id = FRAME_MAP
    tracks.published_at = status_list.header.stamp
    tracks.latency_clock_valid = False
    tracks.end_to_end_latency_ms = -1.0
    tracks.processing_latency_ms = -1.0
    tracks.camera_age_ms = -1.0
    tracks.lidar_age_ms = -1.0
    tracks.pose_age_ms = -1.0
    for obj in (list(status_list.npc_list) + list(status_list.pedestrian_list)
                + list(status_list.obstacle_list)):
        classification = OBJECT_CLASS.get(obj.type)
        if classification is None:
            continue                    # -1(Ego) 등. 자기 자신은 장애물이 아니다
        heading = convert.object_heading_rad(obj)
        speed = convert.object_speed(obj)
        tracks.objects.append(TrackedObject(
            id=max(0, int(obj.unique_id)),
            classification=classification,
            position=Point(x=float(obj.position.x), y=float(obj.position.y),
                           z=float(obj.position.z)),
            velocity=Vector3(x=speed * math.cos(heading), y=speed * math.sin(heading), z=0.0),
            heading=heading,
            source=SOURCE,
            confidence=1.0,
            measurement_stamp=status_list.header.stamp,
            position_valid=True,
            velocity_valid=True,
            heading_valid=True,
            measurement_accepted=True,
            tracking_status='GROUND_TRUTH',
            measurement_age_ms=0.0,
            quality_reason='SIMULATOR_GROUND_TRUTH'))
    return tracks


def traffic_lights(lights, stamp):
    """{신호 id: MORAI TrafficLightColor 비트} → eagleeye_msgs/TrafficLightArray.

    색 비트는 TrafficLight.COLOR_* 와 같은 값이라 그대로 싣는다(uint16 을 넘는 비트는 자른다). 신호 id 순으로
    둔다 — 기록을 눈으로 대 볼 때 같은 순서라야 한다.
    """
    msg = TrafficLightArray()
    msg.header.stamp = stamp
    msg.header.frame_id = FRAME_MAP
    msg.source = TRAFFIC_LIGHT_SOURCE
    msg.lights = [TrafficLight(id=str(lid), color=int(color) & 0xFFFF)
                  for lid, color in sorted(lights.items())]
    return msg
