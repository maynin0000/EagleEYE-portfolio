#!/usr/bin/env python3
"""MORAI 레이더 토픽을 구독해 jsonl 로 남긴다.

토픽명과 메시지 타입을 인자로 받는다. 경로가 둘이기 때문이다.
  ROS2 네이티브 : /radar/scan  ·  morai_ros2_msgs/msg/RadarDetections
  rosbridge     : /radar       ·  (MORAI 가 광고하는 타입에 맞춰 --type 지정)

시간축은 collect_suspect.py 의 Recorder 와 맞춘다. 거기 t_sim_us 가 epoch
마이크로초이므로 여기서도 t_us 를 epoch 마이크로초로 쓴다. 같은 머신이고
WSL 은 mirrored 라 시계가 공유되므로 사후 정합에 보정이 필요 없다.

추출 간격은 체크리스트 7번(0.2초 · 5Hz)에 맞춰 리샘플한다. 원본 20Hz 를
그대로 받고 저장할 때만 솎아낸다 - 구독을 5Hz 로 만들 방법은 없다.

실행:
  python3 radar_recorder.py --out /mnt/c/.../runs/<run>/radar.jsonl --duration 60
"""
from __future__ import annotations

import argparse
import json
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rosidl_runtime_py.convert import message_to_ordereddict
from rosidl_runtime_py.utilities import get_message


def stamp_us(msg) -> int | None:
    """header.stamp 을 epoch 마이크로초로. 없으면 None."""
    h = getattr(msg, "header", None)
    st = getattr(h, "stamp", None) if h is not None else None
    if st is None:
        return None
    return int(st.sec) * 1_000_000 + int(st.nanosec) // 1000


def count_of(msg) -> int:
    """검출 개수. RadarDetections 는 detections, 다른 타입은 첫 배열 필드."""
    for name in ("detections", "detection", "objects", "points"):
        v = getattr(msg, name, None)
        if v is not None:
            try:
                return len(v)
            except TypeError:
                pass
    return 0


class Recorder(Node):
    def __init__(self, args) -> None:
        super().__init__("morai_radar_recorder")
        self.args = args
        self.fp = open(args.out, "w", encoding="utf-8", newline="\n")
        self.seen = 0        # 수신한 프레임
        self.kept = 0        # 저장한 프레임
        self.last_kept = 0.0
        self.first_us: int | None = None
        self.last_us: int | None = None
        # 저장 간격. 20Hz 를 5Hz 로 솎을 때 지터로 한 칸씩 밀리지 않게
        # 여유를 조금 둔다(주기의 10%).
        self.period = (1.0 / args.hz) * 0.9 if args.hz > 0 else 0.0

        try:
            cls = get_message(args.type)
        except Exception as exc:
            raise SystemExit(
                f"메시지 타입 '{args.type}' 을 찾지 못했다: {exc}\n"
                f"  ~/ros2_ws/install/setup.bash 를 source 했는지, 패키지명이 "
                f"맞는지 확인할 것 (이 워크스페이스는 morai_ros2_msgs 로 빌드돼 있다)."
            ) from exc

        # BEST_EFFORT 구독자는 RELIABLE 퍼블리셔와도 매칭된다. 반대는 안 된다.
        # 퍼블리셔의 QoS 를 모르므로 넓은 쪽을 고른다.
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
        )
        self.sub = self.create_subscription(cls, args.topic, self.on_msg, qos)
        print(f"구독 {args.topic} [{args.type}] -> {args.out}", file=sys.stderr, flush=True)

    def on_msg(self, msg) -> None:
        now = time.time()
        self.seen += 1
        if self.period and (now - self.last_kept) < self.period:
            return
        self.last_kept = now
        t_us = int(now * 1_000_000)
        if self.first_us is None:
            self.first_us = t_us
        self.last_us = t_us
        rec = {
            "t_us": t_us,
            "t_stamp_us": stamp_us(msg),
            "n": count_of(msg),
            "msg": message_to_ordereddict(msg),
        }
        self.fp.write(json.dumps(rec, ensure_ascii=False, default=str) + "\n")
        self.kept += 1
        if self.kept % 25 == 0:
            self.fp.flush()
            print(f"  {self.kept}프레임 저장 (수신 {self.seen})", file=sys.stderr, flush=True)

    def finish(self) -> None:
        self.fp.flush()
        self.fp.close()
        span = ((self.last_us - self.first_us) / 1e6
                if self.first_us and self.last_us and self.last_us > self.first_us else 0.0)
        rate = self.kept / span if span > 0 else 0.0
        print(f"\n수신 {self.seen} · 저장 {self.kept} · {span:.1f}초 · 저장 {rate:.2f} Hz",
              file=sys.stderr, flush=True)
        if self.seen == 0:
            print("  *** 한 건도 못 받았다. probe_ros2.sh 로 토픽이 실제로 "
                  "있는지부터 확인할 것 ***", file=sys.stderr, flush=True)


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--topic", default="/radar/scan", help="구독할 토픽")
    p.add_argument("--type", default="morai_ros2_msgs/msg/RadarDetections",
                   help="메시지 타입 (패키지/msg/이름)")
    p.add_argument("--out", required=True, help="출력 jsonl 경로")
    p.add_argument("--hz", type=float, default=5.0,
                   help="저장 주기. 0 이면 받은 것을 전부 저장 (기본 5 = 0.2초)")
    p.add_argument("--duration", type=float, default=0.0,
                   help="이 초만큼 받고 종료. 0 이면 Ctrl-C 까지")
    args = p.parse_args()

    rclpy.init()
    node = Recorder(args)
    stop = {"now": False}

    def bye(*_):
        stop["now"] = True
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, bye)

    t0 = time.time()
    try:
        while rclpy.ok() and not stop["now"]:
            rclpy.spin_once(node, timeout_sec=0.1)
            if args.duration and (time.time() - t0) >= args.duration:
                break
    finally:
        node.finish()
        node.destroy_node()
        rclpy.shutdown()
    return 0 if node.seen else 1


if __name__ == "__main__":
    raise SystemExit(main())
