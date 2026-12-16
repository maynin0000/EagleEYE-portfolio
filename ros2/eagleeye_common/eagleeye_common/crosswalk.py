# -*- coding: utf-8 -*-
"""순찰 경로의 횡단보도 — MGeo 횡단보도 폴리곤을 경로 위 거리(s)로 옮긴다. ROS 없이 돈다(S15P21A205-165).

  자료         singlecrosswalk_set.json 의 폴리곤(점 5개 사각형) 57개와, 그것을 묶는 crosswalk_set.json 25개.
               묶음에 ref_traffic_light_list 가 있으면 신호 있는 횡단보도다(K-City 25 중 19).
  링크가 없다   **singlecrosswalk 의 link_id_list 는 전부 비어 있다**(K-City 57개 전수). 신호 정지선처럼
               링크로 찾을 수 없어서, 경로 웨이포인트가 폴리곤 안에 드는 구간을 기하로 찾는다.
  구간          경로가 폴리곤을 지나는 **이어진 웨이포인트 묶음** 하나가 한 번의 통과다. 순환 코스는 같은
               횡단보도를 두 번 지나므로 최솟값 · 최댓값으로 묶으면 300 m 짜리 구간이 나온다 — 이어진
               묶음으로 끊어야 한다. 한 횡단보도가 줄무늬 폴리곤 2~3개로 나뉘어 있어 붙은 것끼리 합친다
               (K-City 순찰 코스 3893 m 실측 — 줄무늬 70개 → 횡단보도 27곳, 한 곳 3.5~6 m).

경로를 만들 때 한 번 계산해 둔다(route.build_chain → info['crosswalks']). 감속 · 정지 판정은 제어 노드
(eagleeye_control.driving.crosswalk_gate)가 한다.
"""

import collections
import json
import math
import os

# s — 경로 위 거리(m, 첫 웨이포인트가 0). s 는 경로가 횡단보도에 드는 곳, end 는 나오는 곳이다.
# polys — 맵 좌표 (x, y) 목록들. 보행자가 횡단보도 위에 있는지 볼 때 쓴다. 한 횡단보도가 줄무늬
#         폴리곤 여러 개로 나뉘어 있어서 목록이다.
# signal — 이 횡단보도에 보행자 신호가 달려 있는가(하나라도 달렸으면 참).
Crosswalk = collections.namedtuple('Crosswalk', 's end idx signal polys')

# 이만큼 안에서 이어지는 줄무늬는 한 횡단보도로 본다 (m). K-City 는 한 횡단보도가 폴리곤 2~3개로
# 나뉘고 사이가 1 m 안팎이다 — 합치지 않으면 한 번 건널 때마다 정지선이 세 개 생긴다.
MERGE_GAP_M = 3.0


def load_polygons(map_dir):
    """<맵 폴더> → [(idx, [(x, y), ...], 신호 있음)]. 파일이 없으면 빈 목록."""
    singles = _load(map_dir, 'singlecrosswalk_set.json')
    if not singles:
        return []
    signalled = set()
    for group in _load(map_dir, 'crosswalk_set.json') or ():
        if not group.get('ref_traffic_light_list'):
            continue
        signalled.update(group.get('single_crosswalk_list') or ())
    out = []
    for one in singles:
        pts = [(float(p[0]), float(p[1])) for p in (one.get('points') or ())]
        if len(pts) >= 3:
            out.append((one.get('idx', ''), pts, one.get('idx') in signalled))
    return out


def crosswalks(points, spacing, closed, map_dir, merge_gap_m=MERGE_GAP_M):
    """경로 웨이포인트 → 지나는 횡단보도 목록(s 순). 같은 횡단보도를 두 번 지나면 두 건이다.

    **웨이포인트를 격자에 넣어 두고 폴리곤 근처 칸만 본다.** 폴리곤마다 경로 전체를 훑으면 상암(폴리곤 수천 개 ·
    코스 7465 점)에서 점 검사가 400만 번이라 코스 하나 만드는 데 2~3 s 가 들었다 — 판단 · 제어는 경로를 바꿀
    때마다 이것을 틱 안에서 부른다(2026-09-26). 찾는 점은 예전과 같다.
    """
    found = []
    grid = _grid(points)
    for idx, poly, signal in load_polygons(map_dir):
        xs = [p[0] for p in poly]
        ys = [p[1] for p in poly]
        box = (min(xs), min(ys), max(xs), max(ys))
        hits = sorted(i for i in _near_box(grid, box)
                      if _in_box(box, points[i][0], points[i][1]) and inside(poly, points[i][0], points[i][1]))
        for lo, hi in _runs(hits, len(points), closed):
            found.append(Crosswalk(lo * spacing, hi * spacing, idx, signal, [poly]))
    found.sort(key=lambda c: c.s)
    return _merge(found, merge_gap_m)


def _merge(found, gap_m):
    """붙어 있는 줄무늬를 한 횡단보도로 합친다."""
    out = []
    for c in found:
        last = out[-1] if out else None
        if last is not None and c.s - last.end <= gap_m:
            out[-1] = Crosswalk(last.s, max(last.end, c.end), last.idx,
                                last.signal or c.signal, last.polys + c.polys)
            continue
        out.append(c)
    return out


def inside(poly, x, y):
    """점이 폴리곤 안인가 — ray casting."""
    n, hit = len(poly), False
    for i in range(n):
        ax, ay = poly[i]
        bx, by = poly[(i + 1) % n]
        if (ay > y) != (by > y) and x < ax + (y - ay) * (bx - ax) / (by - ay):
            hit = not hit
    return hit


def near(polys, x, y, margin):
    """어느 폴리곤 안이거나 변에서 margin 안인가 — 횡단보도에 막 들어서려는 보행자까지 본다."""
    for poly in polys:
        if inside(poly, x, y):
            return True
        if any(_point_to_segment(x, y, poly[i], poly[(i + 1) % len(poly)]) <= margin
               for i in range(len(poly))):
            return True
    return False


# 파일 → (수정 시각, 읽은 값). 경로를 바꿀 때마다 같은 MGeo 파일을 다시 읽지 않는다. 수정 시각이 바뀌면 다시 읽는다.
_LOADED = {}

# 웨이포인트 격자 한 칸(m). 횡단보도 폴리곤은 몇 m 라 1~4 칸만 본다.
GRID_M = 10.0


def _load(map_dir, name):
    """읽은 값은 **읽기만** 한다 — 캐시를 같이 쓴다."""
    path = os.path.join(map_dir, name)
    if not os.path.exists(path):
        return None
    stamp = os.stat(path).st_mtime_ns
    cached = _LOADED.get(path)
    if cached is not None and cached[0] == stamp:
        return cached[1]
    with open(path, encoding='utf-8') as f:
        value = json.load(f)
    _LOADED[path] = (stamp, value)
    return value


def _grid(points, cell=GRID_M):
    """웨이포인트 → {(칸 x, 칸 y): [인덱스]}."""
    grid = collections.defaultdict(list)
    for i, p in enumerate(points):
        grid[(math.floor(p[0] / cell), math.floor(p[1] / cell))].append(i)
    return grid


def _near_box(grid, box, cell=GRID_M):
    """상자에 걸친 칸들의 웨이포인트 인덱스."""
    for gx in range(math.floor(box[0] / cell), math.floor(box[2] / cell) + 1):
        for gy in range(math.floor(box[1] / cell), math.floor(box[3] / cell) + 1):
            yield from grid.get((gx, gy), ())


def _in_box(box, x, y):
    return box[0] <= x <= box[2] and box[1] <= y <= box[3]


def _runs(hits, n, closed):
    """정렬된 인덱스 목록 → 이어진 묶음 [(처음, 끝)]. 순환 코스면 끝과 처음이 붙은 묶음을 잇는다."""
    if not hits:
        return []
    runs, start, prev = [], hits[0], hits[0]
    for i in hits[1:]:
        if i == prev + 1:
            prev = i
            continue
        runs.append((start, prev))
        start = prev = i
    runs.append((start, prev))
    if closed and len(runs) > 1 and runs[0][0] == 0 and runs[-1][1] == n - 1:
        # 코스 이음매를 걸친 한 번의 통과다 — 두 묶음이 아니라 하나로 본다.
        runs[0] = (runs[-1][0] - n, runs[0][1])
        runs.pop()
    return runs


def _point_to_segment(x, y, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = dx * dx + dy * dy
    if length < 1e-12:
        return math.hypot(x - a[0], y - a[1])
    t = max(0.0, min(1.0, ((x - a[0]) * dx + (y - a[1]) * dy) / length))
    return math.hypot(x - (a[0] + t * dx), y - (a[1] + t * dy))


def summarize(spots):
    """로그 한 줄 — 앞에서 몇 곳만."""
    if not spots:
        return ''
    head = ' · '.join(f'{c.s:.0f} m{"(신호)" if c.signal else ""}' for c in spots[:4])
    return head + (f' 외 {len(spots) - 4}곳' if len(spots) > 4 else '')
