#!/usr/bin/env python3
"""관제 명령 시험 도구 — command.request data 형식 JSON 한 건을 /comm/command 로 낸다(S15P21A205-103).

관제 연동 노드(comm)가 붙기 전에 판단 노드의 기각 · 인계 · 순찰 정지 · 시작 · 추적 시작을 흉내 낸다. DDS 측정 번호 14.

    python3 eagleeye_decision/scripts/comm_command.py STOP_PATROLLING
    python3 eagleeye_decision/scripts/comm_command.py RETURN_TO_PATROL --event-id <사건 번호> --track-id 17
    python3 eagleeye_decision/scripts/comm_command.py START_PATROL --command-id same-id    # 같은 번호를 다시 보내면 무시된다
"""

import argparse
import json
import time
import uuid

from eagleeye_common import dds_env


def main():
    parser = argparse.ArgumentParser(description='/comm/command 에 관제 명령 한 건을 낸다')
    parser.add_argument('command_type', help='START_PATROL · RETURN_TO_PATROL · STOP_PATROLLING · START_TRACKING')
    parser.add_argument('--event-id', default=None, help='사건 번호(없으면 null)')
    parser.add_argument('--track-id', type=int, default=None, help='대상 트랙 번호 — TRACK-<번호> 로 싣는다')
    parser.add_argument('--command-id', default=None, help='명령 번호(없으면 새 UUID)')
    parser.add_argument('--vehicle-code', default='PV_001')
    parser.add_argument('--wait', type=float, default=5.0, help='판단 노드 구독을 기다리는 시간(초)')
    parser.add_argument('--raw', action='store_true', help='command_type 자리의 글을 JSON 으로 만들지 않고 그대로 보낸다')
    args = parser.parse_args()

    dds_env.claim_participant_index(14)
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String

    body = {'command_id': args.command_id or str(uuid.uuid4()), 'command_type': args.command_type.upper(),
            'session_id': None, 'vehicle_code': args.vehicle_code, 'route_code': None, 'scenario_id': None,
            'event_id': args.event_id, 'track_id': None if args.track_id is None else f'TRACK-{args.track_id}'}
    rclpy.init()
    node = rclpy.create_node('comm_command_tool')
    pub = node.create_publisher(String, '/comm/command', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                                                    durability=DurabilityPolicy.VOLATILE))
    deadline = time.monotonic() + args.wait
    while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        print(f'  /comm/command 구독자가 {args.wait:g} s 안에 없다 — 판단 노드가 떠 있는지 볼 것')
    text = args.command_type if args.raw else json.dumps(body, ensure_ascii=False)
    pub.publish(String(data=text))
    end = time.monotonic() + 0.5
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    print(f'  {time.time():.1f} 보냄 — {text}')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
