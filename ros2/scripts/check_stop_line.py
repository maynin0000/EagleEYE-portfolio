#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""신호 정지가 정지선 앞에서 부드럽게 서는지, 차량 모델 위에서 확인한다.

S15P21A205-126. 시뮬레이터 없이 돈다. WSL 에서 실행한다 (MGeo 경로 생성에 pandas 필요).

    python3 ros2/scripts/check_stop_line.py

**실제 코드를 그대로 쓴다** — AutonomousDriving.execute() 를 매 주기 부르고, 차만 모델로
바꿨다. 모델은 check_speed_controller.py 와 같다 (주행 기록 적합, R^2 0.93):
    dv/dt = 5.1 * throttle - 9.4 * brake - 0.05 * v - 0.29   [m/s^2], 명령 반영 지연 100 ms
명령이 없으면 External Ctrl 차는 1.8 m/s 까지 굴러가므로(실측) 그것도 넣었다.
차는 경로 위에 그대로 있다고 둔다 (횡방향은 보지 않는다).

경우
  먼 빨간불   정지선 150 m 앞에서 계획 속도로 출발, 내내 빨간불 -> 서고, 초록에 다시 간다
  늦은 신호   초록으로 다가가다 앞범퍼→정지선 D m 에서 황색(4) 또는 빨간불(1)
              서기로 했으면 정지선을 넘지 않아야 하고, 지나가기로 했으면 급제동이 없어야 한다.
              빨간불이 황색 없이 코앞에서 켜지는 것은 실제 신호 순서에는 없지만, 시뮬레이터가
              신호를 늦게 주는 경우를 대신한다.
"""
import json
import os
import subprocess
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
PACKAGE = os.path.join(REPO, "ros2", "reference", "morai_standard")
ROUTE_B = os.path.join(REPO, "ros2", "scenarios", "route_b.json")

PROBE = r"""
import bisect, json, math, sys
sys.path.insert(0, %r)
from morai_standard.autonomous_driving.autonomous_driving import AutonomousDriving
from morai_standard.autonomous_driving.vehicle_state import VehicleState
KT, KB, CV, CD, DELAY = 5.1, 9.4, 0.05, 0.29, 3
CREEP_SPEED, CREEP_ACCEL = 1.8, 1.0
GREEN, DT = 16, 1.0 / 30
d = AutonomousDriving()
planner = d.stop_line_planner
m = planner.stop_line_map
pts, cum, L = m.points, m.cumulative, m.length

def pose(s):
    s %%= L
    i = min(len(pts) - 2, bisect.bisect_right(cum, s) - 1)
    (x0, y0), (x1, y1) = pts[i], pts[i + 1]
    seg = math.hypot(x1 - x0, y1 - y0) or 1.0
    r = (s - cum[i]) / seg
    return x0 + (x1 - x0) * r, y0 + (y1 - y0) * r, math.atan2(y1 - y0, x1 - x0)

def run(case):
    line = next(l for l in m.stop_lines if l.idx == case["line"])
    light = line.light_ids[0]
    front = planner.front_length
    s = (line.s - front - case["start_before"]) %% L
    # 순환로라 s 는 감긴다. 정지선까지 거리는 감지 않은 누적 거리로 잰다.
    line_ahead, travelled = front + case["start_before"], 0.0
    wp0 = bisect.bisect_right(cum, s) - 1
    v = d.path_manager.velocity_profile[wp0]
    d.path_manager.current_waypoint = None
    planner._decisions.clear()
    d.pid.integral_error, d.pid.previous_value = 0.0, None
    q = [0.0] * DELAY
    status = case["status"] if case["switch_at"] is None else GREEN
    t, stopped_at, green_at = 0.0, None, None
    out = {"brake_max": 0.0, "full_brake": 0, "decel_max": 0.0, "decision": None,
           "stop_front": None, "passed": False, "min_front": 1e9, "departed": False}
    hist = []
    while t < case["duration"]:
        gap_front = line_ahead - travelled - front      # 앞범퍼 -> 정지선
        if case["switch_at"] is not None and status == GREEN and gap_front <= case["switch_at"]:
            status = case["status"]
        x, y, yaw = pose(s)
        ctrl, _ = d.execute(VehicleState(x, y, yaw, v), [], [light, status])
        if planner.state and planner.state != "go" and out["decision"] is None:
            out["decision"] = planner.state if planner.state == "pass" else "stop"
        q.append(ctrl.accel - ctrl.brake)
        cmd = q.pop(0)
        thr, brk = (cmd, 0.0) if cmd > 0 else (0.0, -cmd)
        out["brake_max"] = max(out["brake_max"], ctrl.brake)
        out["full_brake"] += ctrl.brake > 0.9
        acc = KT * thr - KB * brk - CV * v - CD
        if thr == 0.0 and brk < 0.05 and v < CREEP_SPEED:
            acc = max(acc, CREEP_ACCEL)
        v = max(0.0, v + acc * DT)
        s = (s + v * DT) %% L
        travelled += v * DT
        t += DT
        hist.append(v)
        if len(hist) > 9:
            out["decel_max"] = max(out["decel_max"], (hist[-10] - hist[-1]) / (9 * DT))
        if status != GREEN:
            out["min_front"] = min(out["min_front"], gap_front)
            if gap_front < -front - 1.0:
                out["passed"] = True
        if v < 0.05 and status != GREEN and stopped_at is None and gap_front < 30:
            stopped_at = t
        if stopped_at is not None and green_at is None and t - stopped_at > case["wait"]:
            out["stop_front"] = gap_front
            status, green_at = GREEN, t
        if green_at is not None and v > 3.0:
            out["departed"] = True
            break
    if out["stop_front"] is None and stopped_at is not None:
        out["stop_front"] = gap_front
    return out

cases = json.loads(sys.argv[1])
print(json.dumps({"front": planner.front_length, "margin": planner.stop_margin,
                  "comfort": planner.comfort_decel, "max": planner.max_decel,
                  "results": [dict(c, **run(c)) for c in cases]}))
""" % PACKAGE

LINES = [("B219AR140383", "wp 792"), ("B219AR140402", "wp 1027"), ("B219AR140380", "wp 1278")]
failures = []


def simulate(cases):
    env = dict(os.environ)
    env["MORAI_VEHICLE_SPEC"] = "0"
    env["MORAI_SCENARIO"] = ROUTE_B
    env.pop("MORAI_CONFIG", None)
    out = subprocess.run([sys.executable, "-c", PROBE, json.dumps(cases)], env=env,
                         capture_output=True, text=True, timeout=900)
    lines = [line for line in out.stdout.splitlines() if line.startswith("{")]
    if not lines:
        raise RuntimeError((out.stderr.strip().splitlines() or ["출력 없음"])[-1])
    return json.loads(lines[-1])


def check(name, ok, detail):
    print("  [%s] %-44s %s" % ("통과" if ok else "실패", name, detail))
    if not ok:
        failures.append(name)


def main():
    far = [{"line": idx, "start_before": 150.0, "status": 1, "switch_at": None,
            "wait": 5.0, "duration": 90.0} for idx, _ in LINES]
    late = [{"line": idx, "start_before": 150.0, "status": status, "switch_at": dist,
             "wait": 3.0, "duration": 60.0}
            for idx, _ in LINES for status in (4, 1) for dist in (40.0, 20.0, 10.0, 4.0)]
    res = simulate(far + late)
    print("앞범퍼 = 뒤축 + %.3f m, 정지 여유 %.1f m, 감속 %.1f (황색 통과 기준 %.1f) m/s^2" % (
        res["front"], res["margin"], res["comfort"], res["max"]))

    print()
    print("먼 빨간불 (150 m 앞 출발, 내내 빨간불 -> 선 뒤 5초에 초록)")
    for (idx, name), r in zip(LINES, res["results"][:len(far)]):
        print("  %-8s 선 위치 앞범퍼→정지선 %s m, 최대 감속 %.2f m/s^2, 최대 제동 %.2f, 풀브레이크 %d 프레임, 재출발 %s" % (
            name, "-" if r["stop_front"] is None else "%.2f" % r["stop_front"], r["decel_max"],
            r["brake_max"], r["full_brake"], "O" if r["departed"] else "X"))
        stop = r["stop_front"]
        check("%s 앞범퍼가 정지선 뒤 0.5~2.0 m 에 선다" % name,
              stop is not None and 0.5 <= stop <= 2.0, "%s m" % ("-" if stop is None else "%.2f" % stop))
        check("%s 풀브레이크 없이 선다" % name, r["full_brake"] == 0, "%d 프레임" % r["full_brake"])
        check("%s 감속이 3.0 m/s^2 이하" % name, r["decel_max"] <= 3.0, "%.2f" % r["decel_max"])
        check("%s 초록에 다시 출발한다" % name, r["departed"], "")

    print()
    print("늦은 신호 (초록으로 다가가다 앞범퍼→정지선 D m 에서 바뀜)")
    print("  %-8s %-4s %5s | %-5s %8s %8s %6s %6s" % ("정지선", "신호", "D", "결정", "선 위치", "최소거리", "감속", "풀브"))
    for r in res["results"][len(far):]:
        name = dict(LINES)[r["line"]]
        stop = r["stop_front"]
        print("  %-8s %-4s %5.0f | %-5s %8s %8.2f %6.2f %6d" % (
            name, "황색" if r["status"] == 4 else "빨강", r["switch_at"], r["decision"] or "-",
            "-" if stop is None or r["decision"] == "pass" else "%.2f" % stop,
            r["min_front"], r["decel_max"], r["full_brake"]))
        label = "%s %s D=%.0f" % (name, "황색" if r["status"] == 4 else "빨강", r["switch_at"])
        if r["decision"] == "stop":
            check(label + " 서기로 했으면 정지선을 넘지 않고 선다", stop is not None and stop >= 0.0,
                  "%s m" % ("-" if stop is None else "%.2f" % stop))
        else:
            check(label + " 지나가기로 했으면 급제동 없이 지나간다", r["passed"] and r["full_brake"] == 0,
                  "풀브레이크 %d" % r["full_brake"])

    print()
    if failures:
        print("결과: 실패 %d 건 - %s" % (len(failures), ", ".join(failures)))
        return 1
    print("결과: 전부 통과")
    return 0


if __name__ == "__main__":
    sys.exit(main())
