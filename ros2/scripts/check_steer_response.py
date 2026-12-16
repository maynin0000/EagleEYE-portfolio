# -*- coding: utf-8 -*-
"""고정 조향을 넣고 차가 어떻게 반응하는지 잰다. 개루프. WSL 에서 실행한다.

    python3 check_steer_response.py --actor 1
    python3 check_steer_response.py --actor 2 --steer 0.3 --speed 8

두 Ego 를 같은 조건으로 재서 비교하는 것이 목적이다. 주행 노드로 비교하면
"제어기가 그렇게 시킨 것"과 "차가 그렇게 반응한 것"을 가를 수 없다. 여기서는
제어기를 빼고 같은 명령을 넣는다.

2026-09-14 실측 배경: 같은 코드로 ego_2 를 달리게 하면 직선에서 사행한다
(주기 2.26 s, 진폭 0.385 m). ego1 은 같은 구간에서 최대 0.08 m 다. 제원·상태
주기·제어 주기·프레임 지터·채널 설정은 모두 같은 것을 확인했다.

재는 것 세 가지
    먹은 조향   상태의 front_steer 가 보낸 값과 같은가 (차마다 다른가)
    이득       정상 상태 요레이트 / 자전거 모델 예측값
    지연       계단 입력 후 정상값의 63% 에 닿는 시간

경로와 무관하게 원을 그리며 도므로 **직선 구간에서 시작할 것**. 끝나면 제동한다.
"""
import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from morai_ros2_msgs.msg import CtrlCmd, EgoVehicleStatus

RATE_HZ = 30.0
WHEELBASE = 2.78
MAX_STEER_RAD = math.radians(30.985079)   # front_steer 1.0 이 내는 각도 (실측)
SPEED_P = 0.35                            # 정속 유지용. 정밀할 필요 없다


def topics(actor):
    if actor == 1:
        return "/ctrl_cmd", "/ego_vehicle_status"
    return "/ego_%d/dafault_topic" % actor, "/ego_%d/ego_vehicle_status" % actor


class Prober(Node):
    def __init__(self, actor, target_speed):
        super().__init__("check_steer_response")
        self.target_speed = target_speed
        self.steer = 0.0
        self.speed = None
        self.reported_steer = None
        self.yaw_rate = None
        self.heading = None
        # (t, steer_cmd, reported_steer, angular_velocity.z, speed, heading)
        # heading 을 같이 남기는 이유: angular_velocity 의 단위와 축을 믿을 수 없다.
        # heading 차분으로 요레이트를 따로 구해 교차 검증한다.
        self.samples = []
        self.recording = False

        self.ctrl_topic, status_topic = topics(actor)
        self.pub = self.create_publisher(CtrlCmd, self.ctrl_topic, 5)
        self.create_subscription(EgoVehicleStatus, status_topic, self._on_status, 5)
        self.create_timer(1.0 / RATE_HZ, self._tick)

    def _on_status(self, msg):
        self.speed = math.hypot(msg.velocity.x, msg.velocity.y)
        self.reported_steer = msg.front_steer
        self.yaw_rate = msg.angular_velocity.z
        self.heading = msg.heading

    def other_publishers(self):
        """우리 말고 이 토픽에 발행하는 노드가 있으면 결과를 믿을 수 없다."""
        try:
            info = self.get_publishers_info_by_topic(self.ctrl_topic)
        except Exception:
            return 0
        return max(0, len(info) - 1)

    def _tick(self):
        if self.speed is None:
            return
        cmd = CtrlCmd()
        cmd.longl_cmd_type = 1
        error = self.target_speed - self.speed
        cmd.accel = max(0.0, min(1.0, error * SPEED_P))
        cmd.brake = max(0.0, min(1.0, -error * SPEED_P))
        cmd.front_steer = self.steer
        self.pub.publish(cmd)
        if self.recording:
            self.samples.append((time.time(), self.steer, self.reported_steer,
                                 self.yaw_rate, self.speed, self.heading))


def spin_for(node, seconds):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.02)


def reach_speed(node, timeout=25.0):
    end = time.time() + timeout
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.02)
        if node.speed is not None and node.speed >= node.target_speed * 0.95:
            return True
    return False


def heading_rate(seg):
    """heading(도) 차분으로 구한 요레이트 [rad/s]. 랩어라운드를 편다."""
    out = []
    for a, b in zip(seg, seg[1:]):
        dt = b[0] - a[0]
        if dt <= 0.001 or a[5] is None or b[5] is None:
            continue
        d = b[5] - a[5]
        while d > 180.0:
            d -= 360.0
        while d < -180.0:
            d += 360.0
        out.append(math.radians(d) / dt)
    return out


def analyse(samples, t0, t1, steer, label):
    """한 계단 구간을 분석한다. t0~t1 사이만 본다."""
    seg = [s for s in samples if t0 <= s[0] <= t1]
    if len(seg) < 15:
        print("  %s: 표본 %d — 부족" % (label, len(seg)))
        return
    half = len(seg) // 2
    tail = seg[half:]                                 # 뒤쪽 절반을 정상 상태로 본다
    steady = sum(s[3] for s in tail) / len(tail)
    speed = sum(s[4] for s in tail) / len(tail)
    applied = sum(s[2] for s in tail) / len(tail)
    predicted = speed * math.tan(steer * MAX_STEER_RAD) / WHEELBASE

    hr = heading_rate(seg)
    hr_steady = sum(hr[len(hr) // 2:]) / max(1, len(hr) - len(hr) // 2) if hr else float('nan')

    base = seg[0][3] or 0.0
    rise = None
    for s in seg:
        if steady != base and abs(s[3] - base) >= abs(steady - base) * 0.63:
            rise = s[0] - seg[0][0]
            break

    print("  %s  명령 %+.2f  (속도 %.2f m/s)" % (label, steer, speed))
    print("     먹은 조향 status.front_steer   %+.4f  (= 명령 x %.3f)"
          % (applied, applied / steer if steer else 0.0))
    print("     요레이트  angular_velocity.z %+.4f   heading 차분 %+.4f rad/s"
          % (steady, hr_steady))
    print("     자전거 모델 예측 %+.4f rad/s   ->  z 대비 %+.2f 배,  heading 대비 %+.2f 배"
          % (predicted,
             (steady / predicted) if predicted else float('nan'),
             (hr_steady / predicted) if predicted else float('nan')))
    print("     63%% 도달 %s" % (("%.2f s" % rise) if rise is not None else "미도달"))

    # 명령 -> status.front_steer 왕복 지연. 폐루프를 불안정하게 만드는 것은
    # 액추에이터 성능이 아니라 이 지연이다.
    target = applied
    base_steer = seg[0][2] or 0.0
    lag = None
    for s in seg:
        if target != base_steer and abs(s[2] - base_steer) >= abs(target - base_steer) * 0.5:
            lag = s[0] - seg[0][0]
            break
    print("     명령이 상태로 되돌아오기까지 %s"
          % (("%.3f s" % lag) if lag is not None else "미확인"))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--actor", type=int, default=1)
    parser.add_argument("--steer", type=float, default=0.3, help="계단 조향 크기 (-1~1)")
    parser.add_argument("--speed", type=float, default=8.0, help="유지할 속도 m/s")
    parser.add_argument("--hold", type=float, default=3.0, help="각 단계 유지 시간 s")
    args = parser.parse_args()

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Prober(args.actor, args.speed)
    print("대상 Ego %d  (%s)" % (args.actor, node.ctrl_topic))

    try:
        spin_for(node, 1.5)
        if node.speed is None:
            print("상태가 오지 않는다. Ego %d 가 있는지 확인할 것" % args.actor)
            return 1
        others = node.other_publishers()
        if others:
            print("경고: 이 토픽에 다른 발행자가 %d 개 있다. 결과를 믿지 말 것" % others)

        print("가속 중 (목표 %.1f m/s)..." % args.speed)
        if not reach_speed(node):
            print("목표 속도에 못 닿았다. 현재 %.2f m/s" % (node.speed or 0))
            return 1
        spin_for(node, 1.5)                          # 정속 안정

        node.recording = True
        print("계단 입력 시작\n")
        # 계단 사이에 직진 구간을 넣어 되돌아온 뒤 반대로 꺾는다. 붙여서 주면
        # 앞 단계의 회전이 남아 있어 상승 시간이 0 으로 나온다.
        phases = []
        for steer in (args.steer, 0.0, -args.steer, 0.0):
            node.steer = steer
            t0 = time.time()
            spin_for(node, args.hold)
            if steer != 0.0:
                phases.append((t0, time.time(), steer))

        node.steer = 0.0
        node.recording = False

        print("결과")
        for t0, t1, steer in phases:
            analyse(node.samples, t0, t1, steer, "우" if steer > 0 else "좌")

        print("\n제동")
        node.target_speed = 0.0
        spin_for(node, 3.0)
    except KeyboardInterrupt:
        print("\n중단")
    finally:
        node.target_speed = 0.0
        node.steer = 0.0
        spin_for(node, 1.0)
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
