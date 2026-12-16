#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""관리 패널 순찰 경로를 판단 노드에 보낸다 — **시험 도구이자 계약 예제**다(S15P21A205-231).

관리 패널(시나리오 노드)은 짠 순찰 경로를 이 형식 그대로 보낸다. 받는 쪽 규칙(순환으로 닫기 · 받지 않는 경로)은
eagleeye_decision/panel_route.py 머리말이 계약이다.

    토픽   /scenario/patrol_route · std_msgs/String(JSON)
    QoS    RELIABLE · TRANSIENT_LOCAL · depth 10 — 판단이 늦게 떠도 받는다
    본문   {"route_code": "ROUTE_A", "name": "상암 순찰로", "map_name": "R_KR_PR_Sangam_NoBuildings",
            "link_path": ["A219AS318204", ...]}                      여럿이면 {"routes": [ ... ]}

판단은 받은 경로를 코스 표에 올리고, 관제 순찰 시작 명령의 route_code 가 그 번호면 그 코스로 갈아탄다. 지금 도는
코스의 번호면 곧바로 다시 갈아탄다.

실행 (ParticipantIndex 는 auto 로 — 고정 번호는 스택이 쓴다)

    CYCLONEDDS_URI=file:///tmp/dds_auto.xml RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
      python3 send_patrol_route.py --code ROUTE_B --links A219AS318204,A219AS318205,...
    python3 send_patrol_route.py --code ROUTE_A --from-table      # 우리 코스 표의 chain 을 그대로 보낸다
"""

import argparse
import json
import os
import sys
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

TOPIC = '/scenario/patrol_route'
QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
MAP = 'R_KR_PR_Sangam_NoBuildings'


def table_chain(code, map_name):
    here = os.path.dirname(os.path.abspath(__file__))
    sys.path.insert(0, os.path.normpath(os.path.join(here, '..')))
    from eagleeye_decision.course_table import CourseTable, default_path
    course = CourseTable.load(default_path(os.path.join(here, '..', 'config'), map_name), map_name).get(code)
    if course is None:
        sys.exit(f'코스 표에 {code} 가 없다')
    return course.chain


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('--code', required=True, help='관제 route_code (ROUTE_A …)')
    p.add_argument('--name', default='', help='로그에 보일 이름')
    p.add_argument('--map', default=MAP)
    p.add_argument('--links', default='', help='링크 번호를 달리는 순서대로 쉼표로 — 출발 → 도착 한 방향이면 된다')
    p.add_argument('--from-table', action='store_true', help='우리 코스 표의 chain 을 보낸다(시험용)')
    p.add_argument('--hold-sec', type=float, default=3.0, help='보낸 뒤 이만큼 떠 있다 — 받는 쪽이 붙을 시간')
    args = p.parse_args()
    links = table_chain(args.code.upper(), args.map) if args.from_table else \
        [x.strip() for x in args.links.split(',') if x.strip()]
    if not links:
        sys.exit('--links 나 --from-table 을 준다')
    body = {'route_code': args.code, 'name': args.name or args.code, 'map_name': args.map, 'link_path': links}

    rclpy.init()
    node = rclpy.create_node('send_patrol_route')
    pub = node.create_publisher(String, TOPIC, QOS)
    pub.publish(String(data=json.dumps(body, ensure_ascii=False)))
    node.get_logger().info(f'{TOPIC} ← {args.code} · 링크 {len(links)}개')
    end = time.monotonic() + args.hold_sec
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
