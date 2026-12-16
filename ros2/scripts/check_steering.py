#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""회전 조향이 매끄러운지, 조향이 끝까지 감기지 않는지 횡방향 모의로 본다.

S15P21A205-139. 시뮬레이터 없이 돈다. WSL 에서 실행한다 (MGeo 경로 생성에 pandas 필요).

    python3 ros2/scripts/check_steering.py

**제어 쪽은 실제 코드다** — AutonomousDriving 이 만든 경로(경로 옆 여유·급한 꺾임 펴기 포함),
설정의 PurePursuit 파라미터, SteeringRateLimiter. 차는 자전거 모델에 조향 반응을 넣었다
(주행 기록 맞춤: 명령 1 주기 지연 + 1차 지연 0.10 s). 속도는 경로 계획 속도를 가·감속 한계 안에서
따라간다 (신호 정지는 뺀다).

보는 것
  - 조향 끝까지 감김(포화) 프레임
  - 회전 중(|조향| >= 0.3) 조향 명령 변화율 95% — 기준 run 20260915_102436 실측 3.27/s 의 절반 이하
  - 실제 궤적·방향으로 잰 차체 모서리 선 침범
  - 느린 반응(지연 4 주기 + 1차 0.20 s)에서도 포화·이탈이 예전 조향보다 나빠지지 않는다
    (저역통과 필터는 여기서 발산해 뺐다 — control/steering_filter.py)
"""
import json
import os
import subprocess
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
PACKAGE = os.path.join(REPO, "ros2", "reference", "morai_standard")
ROUTE_B = os.path.join(REPO, "ros2", "scenarios", "route_b.json")
TARGET_RATE_P95 = 3.27 / 2.0

PROBE = r"""
import json, math, os, sys
sys.path.insert(0, %r)
from morai_standard.autonomous_driving.autonomous_driving import AutonomousDriving
from morai_standard.autonomous_driving.config.config import Config
from morai_standard.autonomous_driving.control.pure_pursuit import PurePursuit
from morai_standard.autonomous_driving.control.steering_filter import SteeringRateLimiter
from morai_standard.autonomous_driving.localization.path_manager import PathManager
from morai_standard.autonomous_driving.mgeo.path_clearance import BodyShape, LaneLines, PathClearance
from morai_standard.autonomous_driving.vehicle_state import VehicleState
from morai_standard.recording.trace_logger import signed_deviation
import morai_standard.autonomous_driving.mgeo.calc_mgeo_path as calc_mgeo_path
a = json.loads(sys.argv[1])
DT = 1.0 / 30
d = AutonomousDriving(); c = Config()
path, profile = d.path, d.path_manager.velocity_profile
n = len(path)
common = c["common"]
L, MAXS = common["wheelbase"], math.radians(common["max_steering"])
front = common["wheelbase"] + common["front_overhang"]
body = BodyShape(front, common["vehicle_length"] - front, common["vehicle_width"])
folder = os.path.join(os.path.dirname(calc_mgeo_path.__file__), "lib", "mgeo_data", c["map"]["name"])
checker = PathClearance(LaneLines.from_folder(folder), body, 0.2, 1.0, 6.0)
pp_config = dict(c["control"]["pure_pursuit"])
max_rate = (c["control"].get("steering") or {}).get("max_rate")
if a["legacy"]:                     # 139 이전 조향: 최소 주시 거리 2 m, 변화율 상한 없음
    pp_config["min_lfd"], max_rate = 2, None
limiter = SteeringRateLimiter(max_rate, MAXS, DT)
pm = PathManager(path, True, c["map"]["local_path_size"]); pm.velocity_profile = profile
pp = PurePursuit(wheelbase=L, **pp_config)
start = a["start"]
x, y = float(path[start].x), float(path[start].y)
yaw = math.atan2(path[start + 2].y - path[start].y, path[start + 2].x - path[start].x)
v = profile[start]
queue, delta, prev_cmd = [0.0] * a["delay"], 0.0, 0.0
lag = DT / (a["tau"] + DT)
sat, rates, devs, cross, depth_max = 0, [], [], 0, 0.0
travelled, px, py, wp = 0.0, x, y, start
length = sum(math.hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y) for i in range(1, n))
while travelled < length and len(devs) < 30 * 600:
    st = VehicleState(x, y, yaw, v)
    local, _ = pm.get_local_path(st); wp = pm.current_waypoint
    pp.path, pp.vehicle_state = local, st
    cmd = max(-MAXS, min(MAXS, limiter.update(pp.calculate_steering_angle())))
    rate = abs(cmd - prev_cmd) / MAXS / DT
    prev_cmd = cmd
    if abs(cmd) >= MAXS * 0.999:
        sat += 1
    if abs(cmd) >= 0.3 * MAXS:
        rates.append(rate)
    queue.append(cmd); delta += lag * (queue.pop(0) - delta)
    v += max(-2.5 * DT, min(2.0 * DT, profile[wp] - v))
    yaw += v * math.tan(delta) / L * DT
    x += v * math.cos(yaw) * DT; y += v * math.sin(yaw) * DT
    travelled += math.hypot(x - px, y - py); px, py = x, y
    if travelled > 20.0:          # 출발 직후 정착은 뺀다
        devs.append(abs(signed_deviation(path, wp, x, y)))
        left, right = checker.depths_at(x, y, yaw)
        depth = max([e[3] for e in left + right] + [0.0])
        if depth >= 0.03:
            cross += 1; depth_max = max(depth_max, depth)
rates.sort()
p95 = rates[int(len(rates) * 0.95)] if rates else 0.0
print(json.dumps({"route": c.config_source["route"], "min_lfd": pp_config["min_lfd"], "max_rate": max_rate,
                  "sat": sat, "p95": p95, "rate_max": rates[-1] if rates else 0.0,
                  "dev": max(devs), "cross": cross, "depth": depth_max}))
""" % PACKAGE

failures = []


def probe(scenario, **kwargs):
    env = dict(os.environ)
    env["MORAI_VEHICLE_SPEC"] = "0"
    env.pop("MORAI_CONFIG", None)
    if scenario:
        env["MORAI_SCENARIO"] = scenario
    else:
        env.pop("MORAI_SCENARIO", None)
    out = subprocess.run([sys.executable, "-c", PROBE, json.dumps(kwargs)], env=env,
                         capture_output=True, text=True, timeout=1800)
    lines = [line for line in out.stdout.splitlines() if line.startswith("{")]
    if not lines:
        raise RuntimeError((out.stderr.strip().splitlines() or ["출력 없음"])[-1])
    return json.loads(lines[-1])


def check(name, ok, detail):
    print("  [%s] %-50s %s" % ("통과" if ok else "실패", name, detail))
    if not ok:
        failures.append(name)


def show(label, r):
    print("  %-34s 포화 %3d | 회전 중 변화율 95%% %.2f 최대 %.2f | 최대 이탈 %.2f m | 선 침범 %d 프레임 %.2f m"
          % (label, r["sat"], r["p95"], r["rate_max"], r["dev"], r["cross"], r["depth"]))


JUMP_PROBE = r"""
import json, math, sys
sys.path.insert(0, %r)
from morai_standard.autonomous_driving.autonomous_driving import AutonomousDriving
from morai_standard.autonomous_driving.vehicle_state import VehicleState
d = AutonomousDriving()
path = d.path
# 경로 위에서 방향만 70 도 틀어 몇 주기 돌려 조향을 한쪽으로 끝까지 감아 둔다
# (경로에서 멀리 떨어뜨리면 앞에 경로점이 없어 조향이 0 이 되므로 감기지 않는다)
i0 = 300
h0 = math.atan2(path[i0 + 2].y - path[i0].y, path[i0 + 2].x - path[i0].x)
twisted = VehicleState(path[i0].x, path[i0].y, h0 + 1.2, 5.0)
for _ in range(60):
    held = d.execute(twisted, [], [])[0].steering_angle
# 경로 위 직선으로 옮긴다 (텔레포트). 첫 주기 조향이 이전 값에 끌려가면 안 된다
i = 700
yaw = math.atan2(path[i + 2].y - path[i].y, path[i + 2].x - path[i].x)
on = VehicleState(path[i].x, path[i].y, yaw, 5.0)
first = d.execute(on, [], [])[0].steering_angle
print(json.dumps({"held": held, "first": first}))
""" % PACKAGE


def jump_check():
    env = dict(os.environ, MORAI_VEHICLE_SPEC="0", MORAI_SCENARIO=ROUTE_B)
    env.pop("MORAI_CONFIG", None)
    out = subprocess.run([sys.executable, "-c", JUMP_PROBE], env=env,
                         capture_output=True, text=True, timeout=600)
    lines = [line for line in out.stdout.splitlines() if line.startswith("{")]
    if not lines:
        raise RuntimeError((out.stderr.strip().splitlines() or ["출력 없음"])[-1])
    r = json.loads(lines[-1])
    print("차가 경로로 튀었을 때 (텔레포트)")
    check("옮기기 전 조향이 크게 감겨 있었다 (시험 조건)", abs(r["held"]) >= 0.3, "%+.3f rad" % r["held"])
    check("옮긴 첫 주기 조향이 이전 조향에 끌려가지 않는다", abs(r["first"]) < 0.5 * abs(r["held"]),
          "옮기기 전 %+.3f rad -> 옮긴 뒤 %+.3f rad" % (r["held"], r["first"]))
    print()


def main():
    jump_check()
    for scenario, name, start in ((ROUTE_B, "ROUTE_B", 700), (None, "ROUTE_A", 887)):
        print("%s 한 바퀴 (wp %d 출발)" % (name, start))
        old = probe(scenario, legacy=True, start=start, delay=1, tau=0.10)
        new = probe(scenario, legacy=False, start=start, delay=1, tau=0.10)
        slow_old = probe(scenario, legacy=True, start=start, delay=4, tau=0.20)
        slow_new = probe(scenario, legacy=False, start=start, delay=4, tau=0.20)
        show("예전 조향 (주시 2 m, 상한 없음)", old)
        show("지금 조향 (주시 %s m, 상한 %s/s)" % (new["min_lfd"], new["max_rate"]), new)
        show("[느린 반응] 예전 조향", slow_old)
        show("[느린 반응] 지금 조향", slow_new)
        check("%s 조향 끝까지 감김 0" % name, new["sat"] == 0, "%d 프레임" % new["sat"])
        check("%s 회전 중 조향 변화율 95%% %.2f/s 이하" % (name, TARGET_RATE_P95),
              new["p95"] <= TARGET_RATE_P95, "%.2f (예전 %.2f)" % (new["p95"], old["p95"]))
        check("%s 차체 선 침범 0" % name, new["cross"] == 0, "%d 프레임" % new["cross"])
        check("%s 최대 이탈이 예전보다 0.05 m 넘게 나빠지지 않는다" % name,
              new["dev"] <= old["dev"] + 0.05, "%.2f -> %.2f m" % (old["dev"], new["dev"]))
        check("%s 느린 반응에서 포화가 예전보다 많지 않다" % name,
              slow_new["sat"] <= slow_old["sat"], "%d -> %d 프레임" % (slow_old["sat"], slow_new["sat"]))
        check("%s 느린 반응에서 이탈이 예전보다 0.05 m 넘게 나빠지지 않는다" % name,
              slow_new["dev"] <= slow_old["dev"] + 0.05,
              "%.2f -> %.2f m" % (slow_old["dev"], slow_new["dev"]))
        print()
    if failures:
        print("결과: 실패 %d 건 - %s" % (len(failures), ", ".join(failures)))
        return 1
    print("결과: 전부 통과")
    return 0


if __name__ == "__main__":
    sys.exit(main())
