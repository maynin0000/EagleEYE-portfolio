#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""경로를 완벽히 따라갈 때 차체가 차선에 걸리지 않는지, 옮기기 전과 비교한다.

S15P21A205-127. 시뮬레이터 없이 돈다. WSL 에서 실행한다 (MGeo 경로 생성에 pandas 필요).

    python3 ros2/scripts/check_path_clearance.py

차는 경로를 완벽히 따라간다고 둔다 (뒤축 = 경로점, 차 방향 = 경로 방향). 이 가정의 계산은
실주행 check_center_line.py 가 짚은 ROUTE_B 네 곳을 같은 크기로 짚었다
(wp 23~26 왼쪽 0.21 / 769~777 노란선 0.14 / 800~813 오른쪽 0.78 m, 실주행 0.15 / 0.10 / 0.85).

보는 것
  - 옮긴 경로에서 차체 모서리가 노란선·흰선을 넘는 곳이 없다
  - 경로가 잘게 꺾이지 않는다: 이동 기울기, 옮겨서 생긴 곡률 변화, 이동량 오르내림
    (첫 판 22871ac 은 교차로에서 이동량이 오르내려 곡률이 한 점에서 뒤집혔다)
  - 선에서 멀쩡한 ROUTE_A 는 옮기지 않는다
  - 계획 속도로 한 바퀴 도는 시간이 크게 바뀌지 않는다 (옮긴 경로의 곡률로 다시 계산)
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
from morai_standard.autonomous_driving.localization.path_manager import PathManager
from morai_standard.autonomous_driving.mgeo.calc_mgeo_path import mgeo_dijkstra_path
from morai_standard.autonomous_driving.mgeo.path_clearance import BodyShape, LaneLines, PathClearance
from morai_standard.autonomous_driving.mgeo.path_curvature import min_radius
d = AutonomousDriving()
c = Config()
m, common = c["map"], c["common"]
g = m["mgeo"]
cl = g["clearance"]
front = common["wheelbase"] + common["front_overhang"]
body = BodyShape(front, common["vehicle_length"] - front, common["vehicle_width"])
base_builder = mgeo_dijkstra_path(m["name"])
base = base_builder.calc_dijkstra_path(g["start_node"], g["end_node"],
                                       close_loop=g.get("close_loop", False),
                                       point_spacing=g.get("point_spacing"))
closed = m["is_closed_path"]
checker = PathClearance(LaneLines.from_folder(base_builder.load_path), body,
                        cl["margin"], cl["max_shift"], cl["smooth_window"])
before = checker.crossings([(p.x, p.y) for p in base], closed)
after = checker.crossings([(p.x, p.y) for p in d.path], closed)
off = d.path_offsets
n = len(off)
steps = [math.hypot(base[i].x - base[i - 1].x, base[i].y - base[i - 1].y) for i in range(n)]
slope = max([abs(off[i] - off[i - 1]) / steps[i] for i in range(1, n) if steps[i] > 0] + [0.0])
segs, start = [], None
for i in range(n + 1):
    on = i < n and abs(off[i]) > 0.01
    if on and start is None:
        start = i
    if not on and start is not None:
        k = max(range(start, i), key=lambda j: abs(off[j]))
        segs.append({"wp0": start, "wp1": i - 1, "peak": off[k], "at": k})
        start = None
def curvature(path, i, k=4):
    size = len(path)
    a, b, c = path[(i - k) %% size], path[i], path[(i + k) %% size]
    h1 = math.atan2(b.y - a.y, b.x - a.x)
    h2 = math.atan2(c.y - b.y, c.x - b.x)
    turn = (h2 - h1 + math.pi) %% (2 * math.pi) - math.pi
    arc = (math.hypot(b.x - a.x, b.y - a.y) + math.hypot(c.x - b.x, c.y - b.y)) / 2
    return turn / max(arc, 1e-6)
# 경로 옆 여유가 **더 꺾은** 양. 이동량이 들쭉날쭉하면 여기서 튄다.
# 곡률이 줄어든 것은 세지 않는다. 급한 꺾임 펴기(path_curvature.py)는 여기서 빼고 보고
# 아래 최소 반경으로 따로 본다 - 펴면 꺾임이 앞뒤로 퍼져 이웃 점 곡률이 올라가는 것이 정상이다
# (ROUTE_B 이음매 wp 0~2 반경 9.9 -> 6.4 m, 2026-09-15).
turn_radius = g.get("min_turn_radius") or 0.0
clearance_only = base_builder.calc_dijkstra_path(
    g["start_node"], g["end_node"], close_loop=g.get("close_loop", False),
    point_spacing=g.get("point_spacing"), clearance=dict(cl, body=body))


def sharpened(i):
    before, after = curvature(base, i), curvature(clearance_only, i)
    if before * after < 0.0:
        return abs(after - before)
    return max(0.0, abs(after) - abs(before))


curv_change = max(sharpened(i) for i in range(n))
path_min_radius = min_radius([(p.x, p.y) for p in d.path], closed)
# 이동량이 오르내리는가: 이동 부호가 같은 구간 안에서 증가·감소가 몇 번 바뀌나
wiggles = 0
for i in range(2, n):
    a1, a2 = off[i - 1] - off[i - 2], off[i] - off[i - 1]
    if abs(a1) > 0.002 and abs(a2) > 0.002 and (a1 > 0) != (a2 > 0):
        wiggles += 1
def lap_time(path):
    pm = PathManager(path, closed, m["local_path_size"])
    pm.set_velocity_profile(**c["planning"]["velocity_profile"])
    t = 0.0
    for i in range(1, len(path)):
        ds = math.hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y)
        t += ds / max(0.5, (pm.velocity_profile[i] + pm.velocity_profile[i - 1]) / 2)
    return t
print(json.dumps({"route": c.config_source["route"], "margin": cl["margin"], "window": cl["smooth_window"],
                  "before": before, "after": after, "segments": segs, "slope": slope,
                  "curv_change": curv_change, "wiggles": wiggles,
                  "min_radius": path_min_radius, "turn_radius": turn_radius,
                  "shortfall": checker.shortfall([(p.x, p.y) for p in d.path], closed),
                  "lap_before": lap_time(base), "lap_after": lap_time(d.path)}))
""" % PACKAGE

failures = []
# ROUTE_B wp 786~798 은 정지선 앞 노란선(왼쪽)과 정지선 뒤 유도선(오른쪽)이 6 m 안에서 맞붙어
# 오른쪽 -0.28 m 에서 왼쪽 +0.28 m 로 넘어가야 한다(기울기 0.13). 신호에 섰다 출발하는 7~15 km/h
# 구간이고 조향이 보는 곡률 변화는 아래 CURV_LIMIT 안이라 여기서는 기울기를 0.15 까지 둔다.
SLOPE_LIMIT = 0.15
# 첫 판(22871ac)은 교차로에서 0.09 1/m 가 튀었다. 원래 경로 급커브 곡률은 0.26 1/m 안팎
CURV_LIMIT = 0.05
# 옮기는 구간 하나에 오르고 내리는 것(2 번) × 구간 수 정도는 정상. 첫 판은 잘게 오르내렸다
WIGGLE_LIMIT = 12


def probe(scenario):
    env = dict(os.environ)
    env["MORAI_VEHICLE_SPEC"] = "0"
    env.pop("MORAI_CONFIG", None)
    if scenario:
        env["MORAI_SCENARIO"] = scenario
    else:
        env.pop("MORAI_SCENARIO", None)
    out = subprocess.run([sys.executable, "-c", PROBE], env=env, capture_output=True, text=True, timeout=600)
    lines = [line for line in out.stdout.splitlines() if line.startswith("{")]
    if not lines:
        raise RuntimeError((out.stderr.strip().splitlines() or ["출력 없음"])[-1])
    return json.loads(lines[-1])


def check(name, ok, detail):
    print("  [%s] %-40s %s" % ("통과" if ok else "실패", name, detail))
    if not ok:
        failures.append(name)


def show(title, groups):
    print("  %s: %d 구간" % (title, len(groups)))
    side = {"left": "왼쪽", "right": "오른쪽"}
    for g in groups:
        print("      wp %5d~%5d  %-6s %-6s 선이 %s  %.2f m 넘음  (%s)" % (
            g["wp0"], g["wp1"], g["color"], g["shape"], side[g["side"]], g["depth"], g["line"]))


def main():
    for scenario, name in ((ROUTE_B, "ROUTE_B"), (None, "ROUTE_A")):
        r = probe(scenario)
        print("%s (여유 %.2f m, 평활 창 %.0f m)" % (r["route"], r["margin"], r["window"]))
        show("옮기기 전 차체 선 침범", r["before"])
        show("옮긴 뒤 차체 선 침범", r["after"])
        print("  옮긴 구간 (+ 왼쪽):")
        for s in r["segments"]:
            print("      wp %5d~%5d  최대 %+.2f m (wp %d)" % (s["wp0"], s["wp1"], s["peak"], s["at"]))
        change = (r["lap_after"] - r["lap_before"]) / r["lap_before"] * 100
        print("  계획 속도 한 바퀴 %.1f -> %.1f s (%+.2f%%), 남은 여유 부족 %.2f m" % (
            r["lap_before"], r["lap_after"], change, r["shortfall"]))
        check("%s 옮긴 뒤 차체 선 침범 0" % name, not r["after"], "%d 구간" % len(r["after"]))
        check("%s 이동 기울기 %.2f 이하" % (name, SLOPE_LIMIT), r["slope"] <= SLOPE_LIMIT, "%.3f" % r["slope"])
        check("%s 경로 옆 여유가 더 꺾은 곡률 %.2f 1/m 이하" % (name, CURV_LIMIT), r["curv_change"] <= CURV_LIMIT,
              "%.3f 1/m" % r["curv_change"])
        check("%s 이동량이 오르내리지 않는다" % name, r["wiggles"] <= WIGGLE_LIMIT,
              "증감 뒤바뀜 %d 번" % r["wiggles"])
        if r["turn_radius"]:
            check("%s 경로 최소 반경이 %.1f m 이상 (차 최소 4.63 m)" % (name, r["turn_radius"]),
                  r["min_radius"] >= r["turn_radius"] - 0.05, "%.2f m" % r["min_radius"])
        check("%s 한 바퀴 계획 시간 변화 2%% 이내" % name, abs(change) <= 2.0, "%+.2f%%" % change)
        if name == "ROUTE_A":
            check("ROUTE_A 는 옮기지 않는다 (옮기기 전에도 침범 0)",
                  not r["before"] and not r["segments"], "%d 구간 옮김" % len(r["segments"]))
        print()
    if failures:
        print("결과: 실패 %d 건 - %s" % (len(failures), ", ".join(failures)))
        return 1
    print("결과: 전부 통과")
    return 0


if __name__ == "__main__":
    sys.exit(main())
