#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""주행 기록에서 차체가 중앙선(노란선)·차선(흰선)을 넘은 순간을 찾는다.

S15P21A205-124. 횡이탈(dev)은 경로 기준이라 "선을 넘었나"를 직접 말해 주지 않는다.
MGeo 차선 경계(lane_boundary_set.json)와 차체 네 모서리를 직접 비교한다.

    python3 ros2/scripts/check_center_line.py                   # 가장 최근 run
    python3 ros2/scripts/check_center_line.py 20260915_095832

판정에 쓰는 가정 — 셋 다 실측으로 정했다 (2026-09-15)
    기준점   MORAI 가 주는 위치는 **뒤축**이다. 저속 회전에서 이동 방향과 차 방향의
             차이가 +1.5도(뒤축이면 0, 차 중심이면 약 13도)였고, 기준점 위치를
             역산하면 뒤축에서 -0.17 m 였다.
    치수     Actor/GetVehicleSpec (2017 Sorento): 휠베이스 2.78, 앞 오버행 0.945,
             뒤 오버행 1.075, 폭 1.89 m. 뒤축에서 앞끝 3.725 m, 뒤끝 1.075 m.
    선 방향  차와 30도 넘게 틀어진 선(정지선·횡단보도·교차로 진입선)은 뺀다.
             밟고 지나가는 것이 정상인 선이다. 빼지 않으면 직선에서 이탈 0 인데도
             "2.4 m 넘음"(=차 길이 절반)이 매 바퀴 나온다.

처음 판은 차를 "폭만 있는 점"으로 봤다. 회전 중에는 차 모서리가 중심보다 바깥으로
나가서, 중앙선을 13 cm 걸친 것을 "침범 없음"으로 판정했다. 그래서 모서리로 바꿨다.

종료 코드는 노란선을 넘었으면 1, 아니면 0 이다. 흰선은 참고로만 보고한다 —
경로 자체가 교차로 안에서 차로를 바꾸면 차선을 잘 따라가도 흰선을 넘는다.
"""
import argparse
import csv
import io
import json
import math
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.realpath(__file__))))
RUNS = os.path.join(REPO, "ros2", "runs")
MGEO = os.path.join(REPO, "morai", "MGeoData")
CELL = 10.0


def _cells(seg):
    """선분이 걸치는 격자 칸."""
    x0, x1 = sorted((seg[0], seg[2]))
    y0, y1 = sorted((seg[1], seg[3]))
    for gx in range(int(math.floor(x0 / CELL)), int(math.floor(x1 / CELL)) + 1):
        for gy in range(int(math.floor(y0 / CELL)), int(math.floor(y1 / CELL)) + 1):
            yield gx, gy


def load_boundaries(map_name):
    with io.open(os.path.join(MGEO, map_name, "lane_boundary_set.json"), encoding="utf-8") as f:
        boundaries = json.load(f)
    grid = {}
    for b in boundaries:
        color = (b.get("lane_color") or ["?"])[0]
        if color not in ("yellow", "white"):
            continue
        shape = (b.get("lane_shape") or ["?"])[0]
        p = b["points"]
        for i in range(len(p) - 1):
            seg = (p[i][0], p[i][1], p[i + 1][0], p[i + 1][1], color, shape, b["idx"])
            for cell in _cells(seg):
                grid.setdefault(cell, []).append(seg)
    return grid


def nearby(grid, x, y):
    gx, gy = int(math.floor(x / CELL)), int(math.floor(y / CELL))
    out = set()
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            out.update(grid.get((gx + dx, gy + dy), ()))
    return out


def _orient(ax, ay, bx, by, cx, cy):
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def crosses(p, q, s):
    d1 = _orient(s[0], s[1], s[2], s[3], p[0], p[1])
    d2 = _orient(s[0], s[1], s[2], s[3], q[0], q[1])
    d3 = _orient(p[0], p[1], q[0], q[1], s[0], s[1])
    d4 = _orient(p[0], p[1], q[0], q[1], s[2], s[3])
    return (d1 > 0) != (d2 > 0) and (d3 > 0) != (d4 > 0)


def body(x, y, yaw, front, rear, half_width):
    c, s = math.cos(yaw), math.sin(yaw)
    local = [(front, half_width), (front, -half_width), (-rear, -half_width), (-rear, half_width)]
    corners = [(x + lx * c - ly * s, y + lx * s + ly * c) for lx, ly in local]
    mid = (front - rear) / 2.0
    return corners, (x + mid * c, y + mid * s)


def depth_past(corners, center, seg):
    """차 중심 반대편으로 나간 모서리가 선분에서 떨어진 최대 거리.

    선분 옆(수선의 발이 선분 안)에 있는 모서리만 센다. 예전에는 선분을 무한 직선으로 늘려
    쟀는데, 짧게 휘는 선(교차로 유도선 B219AR140272, 13.7 m 에 50 도 휨)에서는 선분 끝 너머
    모서리까지 세서 0.8 m 로 나왔다. 모서리에서 선까지 실제 거리는 0.04~0.16 m 였다
    (S15P21A205-127, 2026-09-15).
    """
    length = math.hypot(seg[2] - seg[0], seg[3] - seg[1]) or 1.0
    ux, uy = (seg[2] - seg[0]) / length, (seg[3] - seg[1]) / length
    nx, ny = -uy, ux
    side = (center[0] - seg[0]) * nx + (center[1] - seg[1]) * ny
    worst = 0.0
    for px, py in corners:
        along = (px - seg[0]) * ux + (py - seg[1]) * uy
        if along < 0.0 or along > length:
            continue
        d = (px - seg[0]) * nx + (py - seg[1]) * ny
        if (d > 0) != (side > 0):
            worst = max(worst, abs(d))
    return worst


def clearance(corners, seg):
    """모서리에서 선분까지 최소 거리 (넘지 않았을 때의 여유)."""
    ax, ay, bx, by = seg[0], seg[1], seg[2], seg[3]
    vx, vy = bx - ax, by - ay
    length2 = vx * vx + vy * vy
    best = float("inf")
    for px, py in corners:
        t = 0.0 if length2 == 0 else max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / length2))
        best = min(best, math.hypot(px - ax - t * vx, py - ay - t * vy))
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", nargs="?", help="ros2/runs 아래 폴더 이름. 없으면 가장 최근")
    ap.add_argument("--front", type=float, default=3.725, help="기준점(뒤축)에서 차 앞끝까지 m")
    ap.add_argument("--rear", type=float, default=1.075, help="기준점(뒤축)에서 차 뒤끝까지 m")
    ap.add_argument("--width", type=float, default=1.89, help="차 폭 m")
    ap.add_argument("--max-angle", type=float, default=30.0, help="차와 이 각도(도) 안으로 나란한 선만 본다")
    ap.add_argument("--min-depth", type=float, default=0.03, help="이보다 얕게 넘은 구간은 보고하지 않는다 m")
    args = ap.parse_args()

    run = args.run or sorted(d for d in os.listdir(RUNS) if os.path.isdir(os.path.join(RUNS, d)))[-1]
    run_dir = os.path.join(RUNS, run)
    with io.open(os.path.join(run_dir, "meta.json"), encoding="utf-8") as f:
        meta = json.load(f)
    with io.open(os.path.join(run_dir, "trace.csv"), encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    grid = load_boundaries(meta["map"])
    max_angle = math.radians(args.max_angle)
    route = (meta.get("config_source") or {}).get("route")
    print("run %s  (%s%s, %d 프레임)" % (run, meta["map"], " / " + route if route else "", len(rows)))
    print("차체 앞 %.3f / 뒤 %.3f / 폭 %.2f m (뒤축 기준), 차와 %.0f도 안으로 나란한 선만"
          % (args.front, args.rear, args.width, args.max_angle))

    events = []
    closest_yellow = (float("inf"), None)
    for r in rows:
        x, y, yaw = float(r["x"]), float(r["y"]), float(r["yaw"])
        corners, center = body(x, y, yaw, args.front, args.rear, args.width / 2.0)
        edges = list(zip(corners, corners[1:] + corners[:1]))
        for seg in nearby(grid, x, y):
            angle = abs(math.atan2(seg[3] - seg[1], seg[2] - seg[0]) - yaw) % math.pi
            if min(angle, math.pi - angle) > max_angle:
                continue
            if any(crosses(p, q, seg) for p, q in edges):
                events.append((float(r["t"]), int(r["wp_idx"] or -1), seg[4], seg[5],
                               depth_past(corners, center, seg), float(r["dev"]), seg[6]))
            elif seg[4] == "yellow":
                c = clearance(corners, seg)
                if c < closest_yellow[0]:
                    closest_yellow = (c, r)

    groups = []
    for e in sorted(events):
        if groups and groups[-1]["color"] == e[2] and e[0] - groups[-1]["t1"] < 1.0:
            g = groups[-1]
            g["t1"], g["wp1"] = e[0], e[1]
            if e[4] > g["depth"]:
                g["depth"], g["dev"], g["idx"], g["shape"] = e[4], e[5], e[6], e[3]
        else:
            groups.append({"color": e[2], "shape": e[3], "t0": e[0], "t1": e[0], "wp0": e[1],
                           "wp1": e[1], "depth": e[4], "dev": e[5], "idx": e[6]})
    groups = [g for g in groups if g["depth"] >= args.min_depth]

    for color, label in (("yellow", "노란선(중앙선)"), ("white", "흰선(차선, 참고)")):
        mine = [g for g in groups if g["color"] == color]
        print()
        print("%s — %d 구간%s" % (label, len(mine),
              ", 최대 %.2f m" % max(g["depth"] for g in mine) if mine else ""))
        for g in mine:
            print("  t %7.1f~%7.1f  wp %5d~%5d  %.2f m 넘음  dev %+.2f  (%s %s)"
                  % (g["t0"], g["t1"], g["wp0"], g["wp1"], g["depth"], g["dev"], g["shape"], g["idx"]))
    yellow = [g for g in groups if g["color"] == "yellow"]
    if not yellow and closest_yellow[1] is not None:
        r = closest_yellow[1]
        print("  (노란선에 가장 가까웠던 순간 t %s wp %s, 차체 모서리에서 %.2f m)"
              % (r["t"], r["wp_idx"], closest_yellow[0]))

    print()
    if yellow:
        summary = "중앙선 침범 %d 구간, 최대 %.2f m" % (len(yellow), max(g["depth"] for g in yellow))
    else:
        summary = "중앙선 침범 없음"
    print("결과: %s" % summary)
    return 1 if yellow else 0


if __name__ == "__main__":
    sys.exit(main())
