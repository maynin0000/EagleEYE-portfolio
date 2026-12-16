#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""시뮬 상태가 몰려서 늦게 올 때 앞으로 굴려 쓰는 처리가 조향 흔들림을 줄이는지 본다.

S15P21A205-127. 시뮬레이터 없이 돈다. WSL 에서 실행한다 (MGeo 경로 생성에 pandas 필요).

    python3 ros2/scripts/check_stale_state.py

**제어 쪽은 실제 코드다** — PurePursuit, PathManager, StaleStatePredictor. 차는 자전거 모델에
조향 반응(주행 기록 맞춤: 명령 1 주기 지연 + 1차 지연 0.10 s)을 넣었다. 속도는 경로 계획 속도를
2.5 m/s^2 안에서 따라간다(신호 정지는 뺐다).

상태 지연은 실측 모양을 흉내 낸다: 주기마다 확률 p 로 1~4 주기짜리 '갱신 없음' 묶음이 시작되고,
그동안 제어기는 마지막으로 받은 상태를 받는다 (run 20260915_145114: 흔들린 창 14~27%, 연속 최대 4).

보는 것
  - 굴리기 자체가 맞다: 직선 12.5 m/s 에서 4 주기 굴린 위치가 실제와 0.05 m 안
  - 서 있는 차는 같은 위치가 계속 와도 lost 가 아니다 (신호 대기에 제동이 걸리면 안 된다)
  - 달리는데 max_hold 넘게 안 오면 lost
  - 상태 지연을 넣었을 때 굴리기를 켜면 끈 것보다 이탈·조향 반전이 크지 않다
"""
import math
import os
import random
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
sys.path.insert(0, os.path.join(REPO, "ros2", "reference", "morai_standard"))
os.environ.setdefault("MORAI_VEHICLE_SPEC", "0")
os.environ.setdefault("MORAI_SCENARIO", os.path.join(REPO, "ros2", "scenarios", "route_b.json"))

from morai_standard.autonomous_driving.autonomous_driving import AutonomousDriving  # noqa: E402
from morai_standard.autonomous_driving.config.config import Config  # noqa: E402
from morai_standard.autonomous_driving.control.pure_pursuit import PurePursuit  # noqa: E402
from morai_standard.autonomous_driving.localization.path_manager import PathManager  # noqa: E402
from morai_standard.autonomous_driving.localization.stale_state import StaleStatePredictor  # noqa: E402
from morai_standard.autonomous_driving.vehicle_state import VehicleState  # noqa: E402
from morai_standard.recording.trace_logger import signed_deviation  # noqa: E402

DT = 1.0 / 30
STEER_DELAY, STEER_TAU = 1, 0.10
failures = []


def check(name, ok, detail):
    print("  [%s] %-46s %s" % ("통과" if ok else "실패", name, detail))
    if not ok:
        failures.append(name)


def unit_checks(wheelbase, max_hold):
    print("굴리기 자체")
    p = StaleStatePredictor(wheelbase, max_hold)
    v = 12.5
    p.update(0.0, 0.0, 0.0, v, 0.0, 0.0)
    for k in range(1, 5):
        x, y, yaw, _ = p.update(0.0, 0.0, 0.0, v, k * DT, 0.0)
    check("직선 4 주기 굴린 위치 오차 0.05 m 이하", abs(x - v * 4 * DT) < 0.05 and abs(y) < 1e-9,
          "%.3f m (실제 %.3f)" % (x, v * 4 * DT))

    p = StaleStatePredictor(wheelbase, max_hold)
    for k in range(60):
        p.update(1.0, 2.0, 0.3, 0.0, k * DT, 0.0)
    check("서 있는 차는 2 초 동안 같은 위치가 와도 lost 아님", not p.lost, "stale %d" % p.stale_frames)

    p = StaleStatePredictor(wheelbase, max_hold)
    lost_at = None
    for k in range(40):
        p.update(1.0, 2.0, 0.3, 10.0, k * DT, 0.0)
        if p.lost and lost_at is None:
            lost_at = k * DT
    check("달리는데 %.1f 초 넘게 안 오면 lost" % max_hold,
          lost_at is not None and max_hold < lost_at <= max_hold + 2 * DT, "%s 초" % lost_at)

    p = StaleStatePredictor(wheelbase, max_hold)
    p.update(0.0, 0.0, 0.0, 10.0, 0.0, 0.0)
    p.update(0.0, 0.0, 0.0, 10.0, DT, 0.0)
    x, _, _, _ = p.update(0.5, 0.0, 0.0, 10.0, 2 * DT, 0.0)
    check("새 상태가 오면 바로 그것을 쓴다", x == 0.5 and p.stale_frames == 0, "x %.2f" % x)


def simulate(path, profile, config, stale_prob, use_predictor, seed, start):
    pp_config = config["control"]["pure_pursuit"]
    wheelbase = config["common"]["wheelbase"]
    max_steer = math.radians(config["common"]["max_steering"])
    control_pm = PathManager(path, True, config["map"]["local_path_size"])
    control_pm.velocity_profile = profile
    truth_pm = PathManager(path, True, config["map"]["local_path_size"])
    truth_pm.velocity_profile = profile
    pursuit = PurePursuit(wheelbase=wheelbase, **pp_config)
    predictor = StaleStatePredictor(wheelbase, config["control"]["stale_state"]["max_hold"])
    rng = random.Random(seed)

    x, y = float(path[start].x), float(path[start].y)
    yaw = math.atan2(path[start + 2].y - path[start].y, path[start + 2].x - path[start].x)
    v = profile[start]
    seen = (x, y, yaw, v)
    burst = 0
    queue, delta, command = [0.0] * STEER_DELAY, 0.0, 0.0
    lag = DT / (STEER_TAU + DT)
    devs, steers, stale = [], [], 0
    travelled, prev_xy = 0.0, (x, y)
    t = 0.0
    while travelled < 760.0:
        if burst == 0 and rng.random() < stale_prob:
            burst = rng.randint(1, 4)
        if burst > 0:
            burst -= 1
            stale += 1
        else:
            seen = (x, y, yaw, v)
        cx, cy, cyaw, cv = seen
        if use_predictor:
            cx, cy, cyaw, cv = predictor.update(cx, cy, cyaw, cv, t, command)
        state = VehicleState(cx, cy, cyaw, cv)
        local, _ = control_pm.get_local_path(state)
        pursuit.path, pursuit.vehicle_state = local, state
        command = max(-max_steer, min(max_steer, pursuit.calculate_steering_angle()))
        queue.append(command)
        delta += lag * (queue.pop(0) - delta)

        truth = VehicleState(x, y, yaw, v)
        truth_pm.get_local_path(truth)
        wp = truth_pm.current_waypoint
        devs.append(signed_deviation(path, wp, x, y))
        steers.append(command / max_steer)
        target = profile[wp]
        v += max(-2.5 * DT, min(2.0 * DT, target - v))
        yaw += v * math.tan(delta) / wheelbase * DT
        x += v * math.cos(yaw) * DT
        y += v * math.sin(yaw) * DT
        travelled += math.hypot(x - prev_xy[0], y - prev_xy[1])
        prev_xy = (x, y)
        t += DT
        if len(devs) > 5 * 60 * 30:
            break

    reversals, last = 0, 0
    for s in steers:
        sign = 1 if s > 0.03 else (-1 if s < -0.03 else 0)
        if sign and last and sign != last:
            reversals += 1
        if sign:
            last = sign
    abs_dev = sorted(abs(d) for d in devs)
    return {"max": abs_dev[-1], "p95": abs_dev[int(len(abs_dev) * 0.95)],
            "reversals_per_min": reversals / (t / 60.0), "stale": 100.0 * stale / len(devs)}


def main():
    driving = AutonomousDriving()
    config = Config()
    stale_config = config["control"]["stale_state"]
    unit_checks(config["common"]["wheelbase"], stale_config["max_hold"])

    print()
    print("ROUTE_B 한 바퀴 (wp 600 출발, 실제 PurePursuit + 조향 반응 지연 %d 주기 / 1차 %.2f s)" % (
        STEER_DELAY, STEER_TAU))
    print("  %-30s %8s %8s %12s %8s" % ("경우", "최대|dev|", "95%", "조향반전/분", "갱신없음"))
    path, profile = driving.path, driving.path_manager.velocity_profile
    rows = {}
    for label, prob, use in (("상태 지연 없음", 0.0, False),
                             ("상태 지연 20%, 굴리기 끔", 0.08, False),
                             ("상태 지연 20%, 굴리기 켬", 0.08, True),
                             ("상태 지연 30%, 굴리기 끔", 0.13, False),
                             ("상태 지연 30%, 굴리기 켬", 0.13, True)):
        worst = None
        for seed in (1, 2, 3):
            r = simulate(path, profile, config, prob, use, seed, 600)
            worst = r if worst is None or r["max"] > worst["max"] else worst
        rows[label] = worst
        print("  %-30s %8.2f %8.2f %12.1f %7.1f%%" % (
            label, worst["max"], worst["p95"], worst["reversals_per_min"], worst["stale"]))
    base = rows["상태 지연 없음"]
    for pct in ("20", "30"):
        off, on = rows["상태 지연 %s%%, 굴리기 끔" % pct], rows["상태 지연 %s%%, 굴리기 켬" % pct]
        check("지연 %s%%: 굴리기 켜면 최대 이탈이 끈 것보다 크지 않다" % pct, on["max"] <= off["max"] + 0.01,
              "%.2f -> %.2f m (지연 없음 %.2f)" % (off["max"], on["max"], base["max"]))
        check("지연 %s%%: 굴리기 켜면 조향 반전이 끈 것보다 많지 않다" % pct,
              on["reversals_per_min"] <= off["reversals_per_min"] + 0.5,
              "%.1f -> %.1f /분 (지연 없음 %.1f)" % (off["reversals_per_min"], on["reversals_per_min"],
                                                base["reversals_per_min"]))

    print()
    if failures:
        print("결과: 실패 %d 건 - %s" % (len(failures), ", ".join(failures)))
        return 1
    print("결과: 전부 통과")
    return 0


if __name__ == "__main__":
    sys.exit(main())
