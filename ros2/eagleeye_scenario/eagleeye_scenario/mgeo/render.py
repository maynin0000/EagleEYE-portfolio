# -*- coding: utf-8 -*-
"""브라우저로 보낼 지도 데이터를 만든다.

관리 페이지는 지도를 **한 번 받아서 캐시한다.** 클릭 해석(스냅·경로 탐색)은
전부 서버에서 하므로, 브라우저가 받는 것은 그리기용 기하뿐이다. 그래서 점을
줄여도 경로 정확도에 영향이 없다.

KIAPI 원본은 링크 점 12,332개다. 그대로 보내면 좌표 문자열만 300 KB 가 넘는다.
Douglas-Peucker 로 0.3 m 허용오차를 주면 화면에서 구분이 안 갈 만큼만 줄면서
절반 이하가 된다. 허용오차는 차선 폭(3.5 m)의 10 분의 1 이라 굽은 길의 모양이
뭉개지지 않는다.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

from .graph import DEFAULT_MAP, LinkGraph, MGeoError, default_mgeo_dir


def simplify(points, tolerance=0.3):
    """Douglas-Peucker. 끝점은 항상 남는다."""
    if len(points) < 3 or tolerance <= 0:
        return [list(p) for p in points]

    keep = [False] * len(points)
    keep[0] = keep[-1] = True
    stack = [(0, len(points) - 1)]
    while stack:
        lo, hi = stack.pop()
        if hi <= lo + 1:
            continue
        ax, ay = points[lo]
        bx, by = points[hi]
        dx, dy = bx - ax, by - ay
        seg = math.hypot(dx, dy)
        worst, worst_i = -1.0, -1
        for i in range(lo + 1, hi):
            px, py = points[i]
            if seg < 1e-9:
                d = math.hypot(px - ax, py - ay)
            else:
                # 선분까지의 수직 거리
                d = abs(dy * px - dx * py + bx * ay - by * ax) / seg
            if d > worst:
                worst, worst_i = d, i
        if worst > tolerance:
            keep[worst_i] = True
            stack.append((lo, worst_i))
            stack.append((worst_i, hi))
    return [list(points[i]) for i in range(len(points)) if keep[i]]


def thin_points(points, limit=1500, precision=2):
    """점열을 **고르게** 솎는다. 끝점은 반드시 남긴다.

    `simplify` 와 달리 모양이 아니라 간격을 기준으로 줄인다. 경로 점열은
    화면이 **차례**로도 쓰기 때문이다 — 주입 구간을 그릴 때 시작·끝 좌표에서
    가장 가까운 점의 인덱스를 찾아 그 사이만 덧칠한다. Douglas-Peucker 로
    줄이면 곧은 구간에서 점이 통째로 사라져, 그 위에 놓인 구간의 경계가
    수십 미터씩 밀린다.

    `points[::step]` 만 쓰면 길이가 step 의 배수가 아닐 때 마지막 점이 빠져
    경로가 도착점 못 미쳐 끊긴 것처럼 보인다. 그래서 끝점을 따로 붙인다.
    """
    step = max(1, len(points) // max(1, limit))
    out = [[round(p[0], precision), round(p[1], precision)]
           for p in points[::step]]
    if points and (len(points) - 1) % step:
        last = points[-1]
        out.append([round(last[0], precision), round(last[1], precision)])
    return out


def _load_optional(map_dir, name):
    path = os.path.join(map_dir, name)
    if not os.path.isfile(path):
        return []
    with open(path, encoding='utf-8') as stream:
        return json.load(stream)


def map_payload(graph, tolerance=0.3, precision=2, mgeo_dir=None):
    """관리 페이지가 그리기에 쓰는 지도 JSON."""
    def r(v):
        return round(float(v), precision)

    links = []
    for link in graph.links.values():
        pts = simplify(link['points'], tolerance)
        item = {
            'i': link['idx'],
            'f': link['from'],
            't': link['to'],
            'v': link['max_speed'],
            'p': [[r(x), r(y)] for x, y in pts],
        }
        # 차로와 차로를 잇는 연결선. **도로처럼 그리면 안 된다** — 상암은
        # 이것이 전체 링크의 45%(1,937개)라 차선마다 사선이 부챗살처럼 뻗어
        # 나가고, 화면만 보면 길이 여러 갈래로 갈라지는 것처럼 보인다.
        # MGeo 가 자동 생성한 점 2개짜리 직선이고 지나다니는 길이 아니다.
        if link.get('is_lane_change'):
            item['lc'] = 1
        links.append(item)
    links.sort(key=lambda d: d['i'])

    map_dir = os.path.join(mgeo_dir or default_mgeo_dir(), graph.map_name)
    lanes = []
    for lane in _load_optional(map_dir, 'lane_boundary_set.json'):
        points = [[point[0], point[1]] for point in lane.get('points', [])]
        if len(points) < 2:
            continue
        lanes.append({
            'i': lane.get('idx'),
            'c': (lane.get('lane_color') or ['white'])[0].lower(),
            's': (lane.get('lane_shape') or ['Solid'])[0].lower(),
            'w': lane.get('lane_width') or 0.15,
            'p': [[r(x), r(y)] for x, y in simplify(points, tolerance)],
        })

    crosswalks = []
    for crosswalk in _load_optional(map_dir, 'singlecrosswalk_set.json'):
        points = [[point[0], point[1]] for point in crosswalk.get('points', [])]
        if len(points) >= 3:
            crosswalks.append({
                'i': crosswalk.get('idx'),
                'p': [[r(x), r(y)] for x, y in points],
            })

    minx, miny, maxx, maxy = graph.bounds()
    return {
        'map': graph.map_name,
        'bounds': [r(minx), r(miny), r(maxx), r(maxy)],
        'links': links,
        'lanes': lanes,
        'crosswalks': crosswalks,
        'signals': [
            {'i': s['idx'], 'p': [r(s['position'][0]), r(s['position'][1])]}
            for s in graph.signals(car_only=True)
        ],
        'stats': {
            'links': len(links),
            'nodes': len(graph.nodes),
            'points_raw': sum(len(l['points']) for l in graph.links.values()),
            'points_drawn': sum(len(l['p']) for l in links),
        },
    }


def main(argv=None):
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, 'reconfigure'):
            stream.reconfigure(encoding='utf-8', errors='replace')

    ap = argparse.ArgumentParser(description='브라우저용 지도 JSON 생성')
    ap.add_argument('--map', default=DEFAULT_MAP)
    ap.add_argument('--mgeo-dir', default=None)
    ap.add_argument('--tolerance', type=float, default=0.3)
    ap.add_argument('--out', default=None, help='파일로 저장 (없으면 요약만)')
    args = ap.parse_args(argv)

    try:
        graph = LinkGraph(args.map, args.mgeo_dir)
    except MGeoError as exc:
        print('실패: %s' % exc)
        return 1

    payload = map_payload(graph, args.tolerance, mgeo_dir=args.mgeo_dir)
    body = json.dumps(payload, ensure_ascii=False, separators=(',', ':'))
    st = payload['stats']
    print('%s — 링크 %d · 노드 %d · 신호(차량) %d'
          % (payload['map'], st['links'], st['nodes'], len(payload['signals'])))
    print('점 %d -> %d (%.0f%% 로 줄임, 허용오차 %.2f m)'
          % (st['points_raw'], st['points_drawn'],
             100.0 * st['points_drawn'] / max(1, st['points_raw']), args.tolerance))
    print('JSON %.1f KB' % (len(body.encode('utf-8')) / 1024.0))

    if args.out:
        with open(args.out, 'w', encoding='utf-8') as f:
            f.write(body)
        print('저장 %s' % os.path.abspath(args.out))
    return 0


if __name__ == '__main__':
    sys.exit(main())
