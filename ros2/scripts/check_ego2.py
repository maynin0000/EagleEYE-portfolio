# -*- coding: utf-8 -*-
"""두 번째 Ego 가 ROS2 제어에 실제로 반응하는지 확인한다. WSL 에서 실행한다.

    python3 check_ego2.py            # 2번 Ego 를 4초 가속했다가 제동
    python3 check_ego2.py --accel 0.5 --duration 6

두 Ego 의 속도를 동시에 지켜본다. 판정은 **가속과 제동 양쪽 반응**으로 한다.
가속만 보면 안 되는 이유: 앞뒤로 붙어 있으면 뒤차가 앞차를 밀어서 두 대 다
움직인다. 밀린 차는 brake 1.0 에 안 선다. 그래서 제동 반응이 진짜 판별자다.

시작 전에 두 차가 얼마나 떨어져 있는지 먼저 재고, 가까우면 경고한다.
떨어뜨리려면:  bash ~/place-ego 1 && bash ~/place-ego 1 --actor 2 --offset 80
"""
import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus

EGO1_STATUS = "/ego_vehicle_status"
EGO2_STATUS = "/ego_2/ego_vehicle_status"
EGO2_CTRL = "/ego_2/dafault_topic"   # MORAI 오타 그대로다. /ego_2/ctrl_cmd 는 없다.
SAFE_GAP_M = 15.0


class Probe(Node):
    def __init__(self, ctrl_topic):
        super().__init__("check_ego2")
        self.accel = 0.0
        self.brake = 0.0
        self.sending = False          # False 면 아무것도 발행하지 않는다
        self.speed = {1: None, 2: None}
        self.pos = {1: None, 2: None}

        self.pub = self.create_publisher(CtrlCmd, ctrl_topic, 5)
        self.create_subscription(EgoVehicleStatus, EGO1_STATUS, lambda m: self._on(1, m), 5)
        self.create_subscription(EgoVehicleStatus, EGO2_STATUS, lambda m: self._on(2, m), 5)
        self.create_timer(0.05, self._tick)

    def _on(self, which, msg):
        self.speed[which] = (msg.velocity.x ** 2 + msg.velocity.y ** 2) ** 0.5
        self.pos[which] = (msg.position.x, msg.position.y)

    def _tick(self):
        if not self.sending:
            return
        cmd = CtrlCmd()
        cmd.longl_cmd_type = 1        # 1 = throttle/brake
        cmd.accel = self.accel
        cmd.brake = self.brake
        cmd.front_steer = 0.0
        self.pub.publish(cmd)

    def gap(self):
        a, b = self.pos[1], self.pos[2]
        if a is None or b is None:
            return None
        return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5


def watch(node, seconds, label):
    """seconds 동안 돌면서 두 차의 속도를 기록한다. (최고1, 최고2, 마지막1, 마지막2)"""
    end = time.time() + seconds
    peak = {1: 0.0, 2: 0.0}
    last_print = 0.0
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
        for k in (1, 2):
            if node.speed[k] is not None:
                peak[k] = max(peak[k], node.speed[k])
        now = time.time()
        if now - last_print >= 1.0:
            last_print = now
            g = node.gap()
            # 캐리지리턴은 WSL 콘솔에서 한 줄로 뭉개진다. 그냥 줄바꿈으로 찍는다.
            print("    %-4s  ego1 %s   ego2 %s   간격 %s"
                  % (label, _fmt(node.speed[1]), _fmt(node.speed[2]),
                     "  --  " if g is None else "%5.1f m" % g))
    return peak, {1: node.speed[1] or 0.0, 2: node.speed[2] or 0.0}


def _fmt(v):
    return "  --   " if v is None else "%5.2f m/s" % v


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--accel", type=float, default=0.3, help="스로틀 0~1 (기본 0.3)")
    ap.add_argument("--duration", type=float, default=4.0, help="가속 시간 초 (기본 4)")
    ap.add_argument("--ctrl", default=EGO2_CTRL, help="제어 토픽")
    args = ap.parse_args()

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Probe(args.ctrl)

    print("ego2 제어 확인")
    print("  제어 -> %s" % args.ctrl)
    print("  관측 <- %s , %s" % (EGO1_STATUS, EGO2_STATUS))
    print()

    rc = 3
    try:
        print("  [1/3] 무명령 기준선 3초  (아무것도 안 보낸다)")
        node.sending = False
        base_peak, base_last = watch(node, 3.0, "기준")
        if node.speed[2] is None:
            print("\n  실패: %s 가 안 온다. Ego 가 2대인지 확인할 것" % EGO2_STATUS)
            return 1
        g = node.gap()
        if g is not None and g < SAFE_GAP_M:
            print()
            print("  경고: 두 차 간격이 %.1f m 다. 붙어 있으면 밀림과 명령 반응을" % g)
            print("        구분할 수 없다. 아래로 떨어뜨리고 다시 할 것:")
            print("          bash ~/place-ego 1")
            print("          bash ~/place-ego 1 --actor 2 --offset 80")
            print()

        print("  [2/3] 스로틀 %.2f 로 %.0f초" % (args.accel, args.duration))
        node.accel, node.brake, node.sending = args.accel, 0.0, True
        acc_peak, acc_last = watch(node, args.duration, "가속")

        print("  [3/3] 제동 3초  (brake 1.0)")
        node.accel, node.brake = 0.0, 1.0
        brk_peak, brk_last = watch(node, 3.0, "제동")
        node.sending = False

        print()
        print("            기준선     가속 최고    제동 후")
        for k, name in ((1, "ego1"), (2, "ego2")):
            print("    %-5s  %6.2f     %6.2f     %6.2f  m/s"
                  % (name, base_peak[k], acc_peak[k], brk_last[k]))
        print()

        # 판정: 기준선보다 확실히 빨라졌고(가속 반응), 제동에 섰는가(제동 반응)
        def responded(k):
            sped_up = acc_peak[k] > base_peak[k] + 1.0
            stopped = brk_last[k] < 0.5
            return sped_up, stopped

        s2, b2 = responded(2)
        s1, b1 = responded(1)
        print("    ego2  가속반응 %s  제동반응 %s" % ("O" if s2 else "X", "O" if b2 else "X"))
        print("    ego1  가속반응 %s  제동반응 %s" % ("O" if s1 else "X", "O" if b1 else "X"))
        print()

        if s2 and b2 and not (s1 and b1):
            print("  성공: ego2 만 명령에 반응했다. 제어 토픽이 갈라져 있다.")
            if s1:
                print("        ego1 도 움직였지만 제동에 서지 않았다 -> 밀렸거나 굴러간 것이다.")
            rc = 0
        elif s2 and b2 and s1 and b1:
            print("  실패: 두 대가 똑같이 가속·제동했다. 같은 제어 토픽을 본다.")
            rc = 2
        else:
            print("  실패: ego2 가 명령에 반응하지 않았다.")
            print("        제어 모드가 automode 인지, 기어가 D 인지,")
            print("        %s 가 맞는 토픽인지 확인할 것." % args.ctrl)
            rc = 3
    except KeyboardInterrupt:
        print("\n  중단 - 제동")
        node.accel, node.brake, node.sending = 0.0, 1.0, True
        watch(node, 2.0, "제동")
        node.sending = False

    node.destroy_node()
    rclpy.shutdown()
    return rc


if __name__ == "__main__":
    sys.exit(main())
