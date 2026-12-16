#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""속도 제어기가 바퀴마다 누적되지 않는지, 주행 기록으로 맞춘 차량 모델 위에서 확인한다.

S15P21A205-125. 시뮬레이터 없이 돈다. WSL 에서 실행한다 (MGeo 경로 생성에 pandas 필요).

    python3 ros2/scripts/check_speed_controller.py

**실제 코드를 그대로 쓴다** — 경로와 속도 프로파일은 AutonomousDriving, 목표 감속률은
PathManager.profile_slope, 제어는 control/pid.py 의 Pid. 차만 모델로 바꿨다.

차량 모델 (2026-09-15, 2017_Kia_Sorento 주행 기록 2개로 맞춤, R^2 0.93):
    dv/dt = 5.1 * throttle - 9.4 * brake - 0.05 * v - 0.29   [m/s^2], 명령 반영 지연 100 ms
이 모델에 예전 PID 를 넣으면 로그의 누적을 재현한다(회전 진입 속도가 바퀴마다 +0.7~1 km/h,
실제 로그 30.9 -> 35.4 km/h). 그래서 개선 여부를 이 틀에서 먼저 볼 수 있다.

신호는 로그에서 매 바퀴 선 wp(776, 1017)에서 20초 선다고 둔다. 정지 방식은
S15P21A205-126 범위라 여기서는 누적만 본다.
"""
import json
import os
import subprocess
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
PACKAGE = os.path.join(REPO, "ros2", "reference", "morai_standard")
ROUTE_B = os.path.join(REPO, "ros2", "scenarios", "route_b.json")

PROBE = r"""
import json, math, sys
sys.path.insert(0, %r)
from morai_standard.autonomous_driving.autonomous_driving import AutonomousDriving
from morai_standard.autonomous_driving.config.config import Config
from morai_standard.autonomous_driving.control.pid import Pid
KT, KB, CV, CD, DELAY = 5.1, 9.4, 0.05, 0.29, 3
WAIT, COMFORT = 20.0, 3.5
args = json.loads(sys.argv[1])
d = AutonomousDriving(); pm = d.path_manager; c = Config()
path, prof, n = pm.path, pm.velocity_profile, len(pm.path)
cum = [0.0]
for i in range(n - 1):
    cum.append(cum[-1] + math.hypot(path[i + 1].x - path[i].x, path[i + 1].y - path[i].y))
L = cum[-1] + math.hypot(path[0].x - path[-1].x, path[0].y - path[-1].y)
dt = 1.0 / c["common"]["sampling_rate"]
gains = dict(c["control"]["pid"])
if args["legacy"]:
    gains = {k: gains[k] for k in ("p_gain", "i_gain", "d_gain")}
pid = Pid(sampling_time=dt, **gains)
pmax = max(prof)
prev_cmd, prev_tgt, dec_time, flips = 0.0, None, 0.0, 0
import bisect
def wp_of(s):
    return min(n - 1, bisect.bisect_right(cum, s %% L) - 1)
s, v, t = cum[args["start"]], 0.0, 0.0
q = [0.0] * DELAY
lap, prev = 1, args["start"]
state = {w: "armed" for w in args["stops"]}
until = None
laps = {1: {"move": 0.0, "st": [], "err": []}}
while True:
    wp = wp_of(s)
    if wp < prev - n // 2:
        lap += 1
        if lap > args["laps"]:
            break
        laps[lap] = {"move": 0.0, "st": [], "err": []}
        state = {w: "armed" for w in args["stops"]}
    prev = wp
    pm.current_waypoint = wp
    tgt = prof[wp]
    waiting = False
    for w in args["stops"]:
        dist = (cum[w] - s %% L) %% L
        if state[w] == "armed" and dist < 60:
            tgt = min(tgt, math.sqrt(2 * COMFORT * max(0.0, dist - 1.0)))
            if dist < 1.5 and v < 0.1:
                state[w] = "waiting"; until = t + WAIT
        if state[w] == "waiting":
            tgt, waiting = 0.0, True
            if t >= until:
                state[w] = "done"
    rate = v * pm.profile_slope(wp)
    cmd = pid.get_output(tgt, v, rate) if not args["legacy"] else pid.get_output(tgt, v)
    # 목표를 따라 감속하는 동안 스로틀과 제동이 뒤바뀌는 횟수 (울컥거림)
    if prev_tgt is not None and tgt < prev_tgt - 0.005 and tgt < pmax - 0.1 and v > 1.0:
        dec_time += dt
        if (prev_cmd > 0.02 and cmd < -0.02) or (prev_cmd < -0.02 and cmd > 0.02):
            flips += 1
    prev_cmd, prev_tgt = cmd, tgt
    if round(tgt) == 0:
        cmd = -1.0
    q.append(cmd); a_cmd = q.pop(0)
    thr, brk = (a_cmd, 0.0) if a_cmd > 0 else (0.0, -a_cmd)
    v = max(0.0, v + (KT * thr - KB * brk - CV * v - CD) * dt)
    s += v * dt; t += dt
    r = laps[lap]
    if not waiting:
        r["move"] += dt
    if tgt > 0.5:
        r["err"].append(abs(v - tgt))
    if prof[wp] >= pmax - 0.01:
        r["st"].append(v)
    if args["entry_wp"] is not None and "entry" not in r and args["entry_wp"] <= wp < args["entry_wp"] + 5:
        r["entry"] = v; r["planned"] = prof[wp]
out = []
for k in sorted(laps):
    r = laps[k]
    out.append({"lap": k, "move": r["move"],
                "straight": sum(r["st"]) / len(r["st"]) if r["st"] else None,
                "err": sum(r["err"]) / len(r["err"]) if r["err"] else None,
                "entry": r.get("entry"), "planned": r.get("planned")})
vmax = c["planning"]["velocity_profile"]["max_velocity"]
flips_rate = flips / dec_time if dec_time else 0.0
print(json.dumps({"route": c.config_source["route"], "max_velocity": vmax,
                  "flips_per_s": flips_rate, "laps": out}))
""" % PACKAGE

failures = []


def simulate(scenario, legacy, start, laps, stops, entry_wp):
    env = dict(os.environ)
    env["MORAI_VEHICLE_SPEC"] = "0"
    env.pop("MORAI_CONFIG", None)
    if scenario:
        env["MORAI_SCENARIO"] = scenario
    else:
        env.pop("MORAI_SCENARIO", None)
    arg = json.dumps({"legacy": legacy, "start": start, "laps": laps, "stops": stops, "entry_wp": entry_wp})
    out = subprocess.run([sys.executable, "-c", PROBE, arg], env=env,
                         capture_output=True, text=True, timeout=900)
    lines = [line for line in out.stdout.splitlines() if line.startswith("{")]
    if not lines:
        raise RuntimeError((out.stderr.strip().splitlines() or ["출력 없음"])[-1])
    return json.loads(lines[-1])


def check(name, ok, detail):
    print("  [%s] %-40s %s" % ("통과" if ok else "실패", name, detail))
    if not ok:
        failures.append(name)


def kmh(x):
    return x * 3.6


def main():
    print("ROUTE_B 7바퀴 (신호 wp 776·1017, 출발 wp 1300)")
    old = simulate(ROUTE_B, True, 1300, 7, [776, 1017], 1530)
    new = simulate(ROUTE_B, False, 1300, 7, [776, 1017], 1530)
    oe = [kmh(r["entry"]) for r in old["laps"] if r["entry"] is not None]
    ne = [kmh(r["entry"]) for r in new["laps"] if r["entry"] is not None]
    planned = kmh(next(r["planned"] for r in new["laps"] if r["planned"] is not None))
    print("  회전 진입 wp 1530 (계획 %.1f km/h)" % planned)
    print("    예전  " + " ".join("%5.1f" % x for x in oe))
    print("    지금  " + " ".join("%5.1f" % x for x in ne))
    check("예전 제어기는 누적을 재현한다 (모델 확인)", oe[-1] - oe[1] >= 2.0, "마지막-2회차 %+.1f km/h" % (oe[-1] - oe[1]))
    check("바퀴마다 진입 속도가 늘지 않는다", abs(ne[-1] - ne[1]) <= 1.0, "마지막-2회차 %+.1f km/h" % (ne[-1] - ne[1]))
    check("계획 속도 가까이로 들어간다", max(ne[1:]) <= planned + 5.0, "최대 %.1f km/h (계획 +5 이내)" % max(ne[1:]))
    ns = [kmh(r["straight"]) for r in new["laps"][1:] if r["straight"]]
    check("직선 속도가 바퀴마다 올라가지 않는다", ns[-1] - ns[0] <= 0.5, "%.1f -> %.1f km/h" % (ns[0], ns[-1]))
    check("감속 중 스로틀·제동이 뒤바뀌지 않는다", new["flips_per_s"] < 0.5,
          "초당 %.2f 회 (예전 제어기 %.2f)" % (new["flips_per_s"], old["flips_per_s"]))

    print()
    print("ROUTE_A 3바퀴 (신호 없음, 출발 wp 887, 최고속도 설정 %.0f km/h)" % new["max_velocity"])
    old = simulate(None, True, 887, 3, [], None)
    new = simulate(None, False, 887, 3, [], None)
    om = sum(r["move"] for r in old["laps"][1:]) / len(old["laps"][1:])
    nm = sum(r["move"] for r in new["laps"][1:]) / len(new["laps"][1:])
    oerr = sum(r["err"] for r in old["laps"][1:]) / len(old["laps"][1:])
    nerr = sum(r["err"] for r in new["laps"][1:]) / len(new["laps"][1:])
    print("  한 바퀴 %.1f -> %.1f s (%+.1f%%), 직선 %.1f -> %.1f km/h, 목표 추종 오차 %.2f -> %.2f m/s" % (
        om, nm, (nm - om) / om * 100,
        kmh(old["laps"][1]["straight"]), kmh(new["laps"][1]["straight"]), oerr, nerr))
    check("목표 추종 오차가 줄어든다", nerr < oerr, "%.2f -> %.2f m/s" % (oerr, nerr))

    print()
    if failures:
        print("결과: 실패 %d 건 - %s" % (len(failures), ", ".join(failures)))
        return 1
    print("결과: 전부 통과")
    return 0


if __name__ == "__main__":
    sys.exit(main())
