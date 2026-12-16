#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""가짜 AI 이상 점수 — `/ai/anomaly` 를 대신 낸다. **시험 도구다**(S15P21A205-231).

AI 파트의 판별 노드가 아직 없어서 추적 배관이 운영 경로로 한 번도 돌지 않았다. 판단 노드는 이미
`AnomalyScore` 를 받아 `final = α·룰 + (1−α)·100·점수` 로 결합할 준비가 끝나 있다(`fusion.py`) —
**비어 있는 것은 점수를 내는 쪽 하나뿐이다.** 이 도구가 그 자리에 선다.

    AI 팀 노드가 오면 이것만 안 띄우면 된다. 판단 노드는 한 줄도 바뀌지 않는다.

**이 파일이 곧 계약 예제다.** AI 파트에 넘길 것 —

  토픽 · 타입   `/ai/anomaly` · `eagleeye_msgs/AnomalyScore`
  track_id      **우리 `/perception/tracks` 의 TrackedObject.id** 다. AI 가 자기 번호 체계를 쓰면
                여기서 변환해 실어야 한다 — 판단 노드는 이 번호로 트랙을 찾는다
  주기          트랙마다 ≥ 5 Hz. 1.0 s 끊기면 판단이 α 1.0(룰 베이스)으로 물러선다
  score         0.0 ~ 1.0
  evidence      명세 12 §4.2 표준 코드만. 판단의 「서로 다른 근거 2종」(OBSERVE → REPORT)에 룰 코드와
                합쳐 센다 — UNKNOWN 은 세지 않는다

대상 고르기 — 기본은 **자차 앞 · 같은 방향 · 움직이는 가장 가까운 트랙**이다. 시나리오 SUSPECT 가
그것이다. 길가 구조물과 마주 오는 차를 거르려고 `--min-speed` 와 진행 방향 45° 를 본다.

실행 (ParticipantIndex 는 auto 로 — 고정 번호는 스택이 쓴다)

    CYCLONEDDS_URI=file:///tmp/dds_auto.xml RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
      python3 fake_anomaly.py --score 0.8 --codes SWERVE,LANE_CROSS
"""

import argparse
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

from eagleeye_msgs.msg import AnomalyScore, TrackedObjectArray

TOPIC_TRACKS = '/perception/tracks'
TOPIC_POSE = '/perception/pose'
TOPIC_ANOMALY = '/ai/anomaly'
# 판단 노드의 QOS_AI_ANOMALY 와 같아야 한다 — 다르면 "incompatible QoS" 로 한 건도 안 간다.
QOS_ANOMALY = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y ** 2 + q.z ** 2))


class FakeAnomaly(Node):

    def __init__(self, args):
        super().__init__('fake_anomaly')
        self.args = args
        self.pose = None            # (x, y, yaw)
        self.tracks = []            # [(id, x, y, vx, vy)]
        self.create_subscription(TrackedObjectArray, TOPIC_TRACKS, self.on_tracks, qos_profile_sensor_data)
        self.create_subscription(Odometry, TOPIC_POSE, self.on_odom, qos_profile_sensor_data)
        self.pub = self.create_publisher(AnomalyScore, TOPIC_ANOMALY, QOS_ANOMALY)
        self.create_timer(1.0 / max(1.0, args.hz), self.on_tick)
        self.sent = 0
        self.last_id = 0
        self.held_at = 0.0                  # 붙들고 있는 대상을 마지막으로 본 시각
        self.get_logger().warn(
            f'**가짜 AI 점수다** — 점수 {args.score:g} · 근거 {",".join(args.codes)} · {args.hz:g} Hz · '
            f'앞 {args.range_m:g} m · 옆 {args.side_m:g} m · 최소 속도 {args.min_speed:g} m/s. '
            'AI 판별 노드가 오면 이 도구를 띄우지 않는다')

    def on_odom(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, yaw_of(p.orientation))

    def on_tracks(self, msg):
        self.tracks = [(o.id, o.position.x, o.position.y, o.velocity.x, o.velocity.y)
                       for o in msg.objects if o.id]

    def pick(self):
        """점수를 낼 트랙 번호. 없으면 0.

        **한 번 고른 대상은 조건을 만족하는 동안 계속 붙든다.** 진짜 AI 는 트랙마다 창을 쌓아
        점수를 내므로 대상이 매 틱 바뀌지 않는데, 매번 「가장 가까운 앞차」를 새로 고르면 잡물이
        많은 구간에서 대상이 초당 몇 번씩 갈아탄다 — 2026-09-24 KIAPI 실측에서 대상 속도가
        9.2~26.2 m/s 로 널뛰었다(서로 다른 차였다). 그러면 판단이 10 s 관찰을 못 쌓아
        REPORT 가 안 열리고, 시험 결과도 돌릴 때마다 달라진다.

        놓친 뒤 `--hold-sec` 안에 다시 보이면 같은 번호를 이어 간다 — 인지가 한두 프레임
        빠뜨리는 것으로 대상을 갈아타지 않게.
        """
        ok = self.candidates()
        if self.last_id in ok:
            self.held_at = self.now()
            return self.last_id                 # 붙들고 있던 대상이 아직 조건을 만족한다
        if self.last_id and self.now() - self.held_at <= self.args.hold_sec:
            return self.last_id                 # 잠깐 안 보인다 — 아직 놓지 않는다
        if not ok:
            return 0
        self.held_at = self.now()
        return min(ok, key=ok.get)              # 가장 가까운 앞차를 새 대상으로

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def candidates(self):
        """조건을 만족하는 트랙 → 자차 앞 거리. 가까운 것이 작은 값이다."""
        if self.pose is None:
            return {}
        ex, ey, yaw = self.pose
        hx, hy = math.cos(yaw), math.sin(yaw)
        a = self.args
        out = {}
        for tid, x, y, vx, vy in self.tracks:
            dx, dy = x - ex, y - ey
            ahead = dx * hx + dy * hy
            side = -dx * hy + dy * hx
            if not (0.0 < ahead <= a.range_m) or abs(side) > a.side_m:
                continue
            speed = math.hypot(vx, vy)
            if speed < a.min_speed:
                continue                        # 선 것 · 길가 구조물
            if vx * hx + vy * hy < 0.7071 * speed:
                continue                        # 마주 오는 차(45° 밖)
            out[tid] = ahead
        return out

    def on_tick(self):
        tid = self.pick()
        if not tid:
            return
        if tid != self.last_id:
            self.get_logger().info(f'대상 트랙 #{tid} 에 점수를 낸다 (이전 #{self.last_id or "없음"})')
            self.last_id = tid
        msg = AnomalyScore()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.track_id = int(tid)
        msg.score = float(self.args.score)
        msg.evidence_codes = list(self.args.codes)
        msg.evidence_values = [float(self.args.score)] * len(self.args.codes)
        msg.window_sec = float(self.args.window_sec)
        msg.model_version = self.args.model
        self.pub.publish(msg)
        self.sent += 1


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument('--score', type=float, default=0.8, help='이상 점수 0~1 (기본 0.8)')
    p.add_argument('--codes', default='SWERVE,LANE_CROSS',
                   help='근거 코드 — 쉼표로. REPORT 는 서로 다른 2종을 요구한다')
    p.add_argument('--hz', type=float, default=5.0, help='발행 주기 (기본 5 — 명세 하한)')
    p.add_argument('--range-m', dest='range_m', type=float, default=80.0, help='자차 앞 이 안의 트랙만')
    p.add_argument('--side-m', dest='side_m', type=float, default=5.0, help='옆 이 안의 트랙만')
    p.add_argument('--min-speed', dest='min_speed', type=float, default=2.0, help='이보다 빠른 트랙만')
    p.add_argument('--hold-sec', dest='hold_sec', type=float, default=2.0,
                   help='고른 대상이 안 보여도 이만큼은 붙든다 (기본 2 — 인지가 한두 프레임 빠뜨려도 '
                        '대상을 갈아타지 않게. 0 이면 매 틱 가장 가까운 앞차를 새로 고른다)')
    p.add_argument('--window-sec', dest='window_sec', type=float, default=5.0)
    p.add_argument('--model', default='fake_v1')
    args = p.parse_args()
    args.codes = [c.strip().upper() for c in args.codes.split(',') if c.strip()]

    rclpy.init()
    node = FakeAnomaly(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info(f'낸 점수 {node.sent} 건')
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
