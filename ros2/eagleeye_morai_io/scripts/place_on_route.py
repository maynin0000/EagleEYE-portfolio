# -*- coding: utf-8 -*-
"""차량을 **우리 순환 코스** 위 출발 지점으로 옮긴다 (gRPC). WSL 에서 실행한다.

    python3 place_on_route.py                 # 후보 코스와 출발 지점을 보여준다
    python3 place_on_route.py --go            # 가장 좋은 지점으로 옮긴다
    python3 place_on_route.py --go --link A219AR140260
    python3 place_on_route.py --go --link A219BS010323 --at-m 3760   # 경로 위 3760 m 에 둔다

`ros2/scripts/place_ego.py` 와 목적은 같지만 기준 경로가 다르다. 그쪽은
`reference/morai_standard` 의 config(start_node/end_node)를 보고, 이쪽은
우리 `eagleeye_common.route.build_circuit` 이 실제로 만드는 코스를 본다. 제어 노드가
따라갈 경로와 출발 지점이 어긋나면 기동 즉시 판단 노드가 이탈 ABORT 를 건다.

**morai_io_node 를 띄우기 전에 옮긴다.** 옮긴 차는 기어 P 로 서고, 기어 D 는 morai_io_node 가
뜰 때 건다.

**직선 구간에서 출발시킨다.** 커브 한가운데에 놓으면 텔레포트 직후 물리가
초기화된 상태에서 이미 돌고 있는 상황이 되어 지그재그로 나간다.

**방향이 뒤집히는 순환은 후보에서 뺀다.** MGeo 에는 반대 차선 링크를 후속으로
무는 순환이 섞여 있다(KIAPI 실측 175.9°). 곡률 반경이 0 이라 따라갈 수 없다.
"""
import argparse
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.normpath(os.path.join(HERE, ".."))                       # eagleeye_morai_io/
COMMON_PKG = os.path.normpath(os.path.join(PKG, "..", "eagleeye_common"))
# 소스 트리에서 바로 돈다. 경로는 제어 노드와 같은 코드(eagleeye_common.route)로 만들고, 배치는
# 이 패키지의 gRPC(sim_bootstrap — vendor 스텁을 스스로 sys.path 에 넣는다)로 한다. 별도
# Windows venv(tools/morai-grpc-tester)가 없어도 WSL 에서 그대로 된다.
sys.path.insert(0, COMMON_PKG)
sys.path.insert(0, PKG)

from eagleeye_common.route import (  # noqa: E402
    MAX_SEAM_TURN_DEG, LinkMap, build_circuit)

# 직선 진입 후 이만큼 들어간 곳에서 출발한다. 진입 직후는 앞선 커브의 영향이
# 남아 있고, 끝에 붙이면 출발하자마자 커브를 만난다.
ENTRY_OFFSET_M = 30.0
# 코스를 이보다 짧게 만드는 링크는 "1바퀴" 로 삼을 것이 못 된다.
MIN_LOOP_M = 500.0


def ground_z(lm, x, y):
    """MGeo 링크 점 중 가장 가까운 곳의 고도.

    이전 위치의 z 를 그대로 쓰면 지형과 안 맞아 차가 떨어지거나 파묻힌다.
    """
    best = None
    for link in lm.L.values():
        for pt in link["points"]:
            d = math.hypot(pt[0] - x, pt[1] - y)
            if best is None or d < best[0]:
                best = (d, pt[2] if len(pt) > 2 else 0.0)
    return best[1] if best else 0.0


def longest_straight(points, tol_deg=3.0):
    """진행 방향이 거의 안 바뀌는 가장 긴 구간 → (시작 인덱스, 끝 인덱스).

    속도 프로파일 대신 점의 방향 변화를 직접 본다. 프로파일은 window_size 에
    묶여 있어 짧은 직선을 놓친다.
    """
    n = len(points)
    if n < 3:
        return 0, n - 1

    def heading(i):
        a, b = points[i], points[(i + 1) % n]
        return math.atan2(b[1] - a[1], b[0] - a[0])

    best = (0, 0, 0)          # (길이, 시작, 끝)
    start, prev = 0, heading(0)
    for i in range(1, n - 1):
        h = heading(i)
        d = abs(math.degrees(math.atan2(math.sin(h - prev), math.cos(h - prev))))
        if d > tol_deg:
            if i - start > best[0]:
                best = (i - start, start, i)
            start = i
        prev = h
    if n - 1 - start > best[0]:
        best = (n - 1 - start, start, n - 1)
    return best[1], best[2]


def candidates(map_name, mgeo_dir=None):
    """따라갈 수 있는 순환 코스들. 코스마다 대표 링크 하나씩."""
    lm = LinkMap(map_name, mgeo_dir)
    seen = {}
    for lid in lm.L:
        try:
            pts, meta = build_circuit(lid, map_name=map_name, mgeo_dir=mgeo_dir)
        except Exception:
            continue
        if not meta["closed"] or meta["meters"] < MIN_LOOP_M:
            continue
        if meta["max_turn_deg"] > MAX_SEAM_TURN_DEG:
            continue        # 못 도는 코스
        key = (meta["links"], round(meta["meters"]))
        if key not in seen:
            seen[key] = (lid, pts, meta)
    return lm, [seen[k] for k in sorted(seen, key=lambda k: -k[1])]


def spawn_point(pts):
    """가장 긴 직선 안쪽의 출발 지점 → (x, y, yaw_deg)."""
    i0, i1 = longest_straight(pts)
    span = i1 - i0
    # 점 간격이 0.5 m 이므로 인덱스 = 미터 × 2
    step = min(span - 1, int(ENTRY_OFFSET_M * 2)) if span > 2 else 0
    i = i0 + max(0, step)
    a, b = pts[i], pts[min(i + 1, len(pts) - 1)]
    yaw = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
    return a[0], a[1], yaw, (i1 - i0) * 0.5


def point_at(pts, meters):
    """경로 위 거리(m)의 지점 → (x, y, yaw_deg, 앞뒤 20 m 진행 방향 변화 deg). 순환 코스라 한 바퀴로 감는다.

    직선이 아닌 곳에 두면 텔레포트 직후 지그재그로 나간다 — 방향 변화를 같이 찍어 보고 고른다.
    """
    n = len(pts)
    i = int(round(meters * 2)) % n            # 점 간격 0.5 m

    def yaw_at(k):
        a, b = pts[k % n], pts[(k + 1) % n]
        return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))

    turn = abs((yaw_at(i + 40) - yaw_at(i - 40) + 180.0) % 360.0 - 180.0)
    return pts[i][0], pts[i][1], yaw_at(i), turn


def main():
    ap = argparse.ArgumentParser(description="차량을 순환 코스 출발점으로 옮긴다")
    ap.add_argument("--map", default="R_KR_PG_KIAPI")
    ap.add_argument("--mgeo-dir", default=None)
    ap.add_argument("--link", default=None, help="쓸 코스의 시작 링크")
    ap.add_argument("--actor", default="Ego")
    # 시뮬레이터가 다른 기계면 여기로 준다. 비우면 EAGLEEYE_MORAI_GRPC, 그것도 없으면 로컬.
    ap.add_argument("--endpoint", default="")
    ap.add_argument("--go", action="store_true", help="실제로 옮긴다")
    ap.add_argument("--lateral", type=float, default=0.0,
                    help="진행 방향 왼쪽(+) · 오른쪽(-)으로 비켜 둔다 (m) — 경로 복귀(RETURN) 시험용")
    ap.add_argument("--at-m", type=float, default=None,
                    help="가장 긴 직선 대신 코스 위 이 거리(m)에 둔다 — 차선 변경 구간 앞 등 자리를 정한 시험용")
    a = ap.parse_args()

    if a.link:
        # 링크를 줬으면 그 코스 하나만 만든다. 후보를 전부 훑으면 링크마다 순환 탐색을 해서
        # K-City(257 링크)에서 8 분 넘게 걸렸다 — 코스 하나는 1.9 s 다(2026-09-14 실측).
        lm = LinkMap(a.map, a.mgeo_dir)
        pts, meta = build_circuit(a.link, map_name=a.map, mgeo_dir=a.mgeo_dir)
        if not meta["closed"] or meta["max_turn_deg"] > MAX_SEAM_TURN_DEG:
            print("주의 — 링크 %s 의 코스는 순환 %s · 최대 꺾임 %.0f° 다. 한 바퀴 검증에는 못 쓴다"
                  % (a.link, meta["closed"], meta["max_turn_deg"]))
        pick = (a.link, pts, meta)
    else:
        lm, cands = candidates(a.map, a.mgeo_dir)
        if not cands:
            print("따라갈 수 있는 순환 코스를 못 찾았다: %s" % a.map)
            return 1
        pick = cands[0]
        print("코스 후보 (길이순)")
        print("  %-18s %6s %8s %9s" % ("시작 링크", "링크수", "길이", "최대꺾임"))
        for lid, _p, m in cands[:5]:
            mark = "*" if lid == pick[0] else " "
            print(" %s%-18s %5d %7.0fm %8.1f°"
                  % (mark, lid, m["links"], m["meters"], m["max_turn_deg"]))

    lid, pts, meta = pick
    if a.at_m is None:
        x, y, yaw, straight_m = spawn_point(pts)
        where = "직선 구간 %.0f m" % straight_m
    else:
        x, y, yaw, turn = point_at(pts, a.at_m)
        where = "코스 위 %.0f m · 앞뒤 20 m 방향 변화 %.1f°" % (a.at_m, turn)
    if a.lateral:
        # 복귀 시험 — 출발점에서 옆으로 비켜 둔다. 판단 노드가 이탈을 보고 ABORT → RETURN 한다.
        rad = math.radians(yaw)
        x, y = x - a.lateral * math.sin(rad), y + a.lateral * math.cos(rad)
        print("옆으로 %+.1f m 비켜 둔다 (왼쪽 +)" % a.lateral)
    z = ground_z(lm, x, y) + 0.3

    print()
    print("출발 지점 — 코스 %s (%.0f m, %d링크)" % (lid, meta["meters"], meta["links"]))
    print("  x %.2f  y %.2f  z %.2f  heading %.1f°   (%s)" % (x, y, z, yaw, where))

    if not a.go:
        print()
        print("옮기려면 --go 를 붙인다. 옮긴 차는 기어 P 로 서 있고, morai_io_node 가 뜰 때 D 로 바꾼다.")
        return 0

    from eagleeye_morai_io.sim_bootstrap import SimBootstrap
    boot = (SimBootstrap(vehicle_id=a.actor, endpoint=a.endpoint) if a.endpoint
            else SimBootstrap(vehicle_id=a.actor))
    if not boot.place(x, y, z, yaw):
        return 1
    print("옮겼다 — 기어 P. 이어서 morai_io.sh 를 띄운다(이미 떠 있으면 다시 띄운다).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
