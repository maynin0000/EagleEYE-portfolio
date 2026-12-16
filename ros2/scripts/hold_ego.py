# -*- coding: utf-8 -*-
"""Ego 한 대를 그 자리에 세워 둔다. 배경 정지차량용. WSL 에서 실행한다.

    python3 hold_ego.py                 # 2번 Ego 를 브레이크로 붙잡는다
    python3 hold_ego.py --actor 1       # 1번 Ego
    python3 hold_ego.py --mode velocity # 브레이크로 안 서면 목표속도 0 으로

External Ctrl 인 Ego 는 아무 명령도 안 보내면 **가만히 있지 않고 기어간다**
(자동변속기 크립과 같다). 배경 차량으로 쓰려면 매 주기 제동을 보내 붙잡아야 한다.
S15P21A205-74 의 회피 실측에서 앞을 막는 정지차량을 만들 때 쓴다.

Ctrl+C 로 멈추면 차는 다시 기어가기 시작한다. 실측하는 동안 계속 띄워 둘 것.
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus

RATE_HZ = 30.0
# 이 속도 밑이면 섰다고 본다. 크립은 1 m/s 안팎이라 충분히 구분된다.
STOPPED_MPS = 0.05


def topics(actor):
    """(제어 토픽, 상태 토픽).

    1번 Ego 의 제어 토픽은 Network Settings 에서 사람이 정한 이름이다. 이 프로젝트는
    /ctrl_cmd 로 잡아 두었다. 두 번째 Ego 부터는 MORAI 가 /ego_N/ 접두사를 붙인
    기본 이름을 쓰는데 오타(dafault)까지 그대로다. 설정이 다르면 --topic 으로 준다.
    """
    if actor == 1:
        return "/ctrl_cmd", "/ego_vehicle_status"
    return "/ego_%d/dafault_topic" % actor, "/ego_%d/ego_vehicle_status" % actor


class Holder(Node):
    def __init__(self, actor, mode, ctrl_topic=None):
        super().__init__("hold_ego")
        self.mode = mode
        self.speed = None
        self.position = None
        default_ctrl, status_topic = topics(actor)
        ctrl_topic = ctrl_topic or default_ctrl
        self.pub = self.create_publisher(CtrlCmd, ctrl_topic, 5)
        self.create_subscription(EgoVehicleStatus, status_topic, self._on_status, 5)
        self.create_timer(1.0 / RATE_HZ, self._tick)
        print("붙잡는 중: %s (%s)" % (ctrl_topic, mode))

    def _on_status(self, msg):
        self.speed = (msg.velocity.x ** 2 + msg.velocity.y ** 2) ** 0.5
        self.position = (msg.position.x, msg.position.y)

    def _tick(self):
        cmd = CtrlCmd()
        if self.mode == "velocity":
            cmd.longl_cmd_type = 2      # 2 = 목표 속도
            cmd.velocity = 0.0
        else:
            cmd.longl_cmd_type = 1      # 1 = throttle/brake
            cmd.accel = 0.0
            cmd.brake = 1.0
        cmd.front_steer = 0.0
        self.pub.publish(cmd)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--actor", type=int, default=2, help="붙잡을 Ego 번호 (기본 2)")
    parser.add_argument("--mode", choices=("brake", "velocity"), default="brake")
    parser.add_argument("--topic", default=None,
                        help="제어 토픽을 직접 지정 (Network Settings 이름이 다를 때)")
    args = parser.parse_args()

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Holder(args.actor, args.mode, args.topic)

    settled_at = None
    last_print = 0.0
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.time()
            if node.speed is not None and node.speed < STOPPED_MPS and settled_at is None:
                settled_at = now
            if now - last_print >= 2.0:
                last_print = now
                if node.speed is None:
                    print("  상태 수신 없음 - Ego %d 가 있는지, External Ctrl 인지 확인" % args.actor)
                else:
                    where = "" if node.position is None else \
                        "  (%.1f, %.1f)" % node.position
                    print("  속도 %.3f m/s%s%s"
                          % (node.speed, where, "  <- 정지" if node.speed < STOPPED_MPS else ""))
    except KeyboardInterrupt:
        print("\n놓았다. 차가 다시 기어가기 시작한다.")
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
