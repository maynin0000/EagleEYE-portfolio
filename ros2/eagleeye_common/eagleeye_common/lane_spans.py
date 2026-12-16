# -*- coding: utf-8 -*-
"""순찰 경로의 차선 변경 가능 구간 — 어디서 옆 차로로 옮길 수 있고, 옮기면 옆으로 몇 m 인지. ROS 없이 돈다(S15P21A205-129).

경로를 만들 때 한 번 계산해 둔다(route.build_circuit → info['lane_spans']). 제어 노드의 차선 변경 기동이 쓴다.

  옆 차로    링크의 can_move_left_lane / can_move_right_lane 이 참이고 left/right_lane_change_dst_link_idx 가 맵에 있다
  차선 표시   그쪽 경계(lane_mark_left / lane_mark_right → lane_boundary_set.json)가 모두 흰색 점선이다 — 실선 · 황색 ·
             청색(버스전용) · 복선은 넘지 않는다. K-City 순찰 코스에서 표시 때문에 뺀 곳이 왼쪽 460 m 다
  옆 거리    웨이포인트마다 옆 차로 링크 중심선까지 수직 거리를 잰다. MIN_OFFSET_M ~ MAX_OFFSET_M 인 곳만 쓴다 — 옆 차로가
             갈라지거나 합쳐지는 링크는 한 링크 안에서도 0~4.3 m 로 흔들린다(K-City A219BS010323 · 010428 등). 평균 한 값으로
             옮기면 합류부에서 차로 밖으로 나간다. 상한은 판단 노드 경로 이탈 ABORT(6 m)에 1.5 m 여유를 남긴 값이다

이어진 웨이포인트는 한 구간으로 합친다. 순환 경로면 끝과 처음에 걸친 구간을 하나로 두고 start 를 음수로 둔다(turn_signal 과
같은 규칙). 위치 s 는 웨이포인트 번호 × 간격이다 — 제어 노드가 path_hint × 간격으로 재는 것과 같다.

**경계 참조가 빈 링크는 옆 차로 이동 플래그를 믿는다**(TRUST_MOVE_FLAG · S15P21A205-238). 상암 MGeo 는 옆 차로로 옮겨도 되는
(can_move_*_lane · dst 가 있는) 링크 936 개 가운데 경계 참조가 있는 것이 263 개(28 %)뿐이다 — K-City 는 54 개 중 52 개. 비었을 때
넘지 않던 탓에 ROUTE_A 3.26 km 에 오른쪽 차선 변경 구간이 하나도 없어, 추적 중 SUSPECT 가 오른쪽 차로로 가도 따라 옮기지
못했다(2026-09-27 sc_test6 — 「150 m 안에 오른쪽 차선 변경 구간이 없다」). 참조가 있으면 지금처럼 흰색 점선만 넘고, 참조한
경계를 경계 파일에서 못 찾으면 넘지 않는다. 옆 거리 검사(MIN_OFFSET_M ~ MAX_OFFSET_M)는 그대로다.
"""

import collections
import json
import math
import os

TRUST_MOVE_FLAG = True             # 경계 참조가 비었으면 can_move_*_lane 을 믿는다(머리말)
MIN_OFFSET_M = 2.5
MAX_OFFSET_M = 4.5
# 수선의 발이 진행 방향으로 이만큼 넘게 비껴 있으면 나란한 차로로 보지 않는다 — 옆 차로 링크 끝 너머다.
MAX_ALONG_M = 1.0
# 이보다 짧은 조각은 버린다 — 링크 경계에서 한두 점만 걸린 것이라(K-City 2049.5 m 에 0 m 조각) 옮기는 데만 12 m 넘게 드는
# 기동이 쓸 수 없다.
MIN_SPAN_M = 10.0
SIDES = ('left', 'right')
SIDE_NAMES = {'left': '왼쪽', 'right': '오른쪽'}


class LaneSpan(collections.namedtuple('LaneSpan', 'start end side offsets spacing links')):
    """경로 위 [start, end] (m) 에서 side 차로로 옮길 수 있다.

    offsets[k] — start + k × spacing 자리에서 옆 차로 중심까지 옆 거리(m, 왼쪽 +). links — 구간에 든 순찰 경로 링크.
    """

    __slots__ = ()

    @property
    def length(self):
        return self.end - self.start

    def offset_at(self, s):
        """구간 안 거리 s 의 옆 거리(m). 구간 밖이면 None. 순환 경로의 감기는 부르는 쪽이 한다."""
        k = int(round((s - self.start) / self.spacing))
        return self.offsets[k] if 0 <= k < len(self.offsets) else None


# 파일 → (수정 시각, 경계 사전). 경로를 바꿀 때마다 다시 읽지 않는다 — 상암은 한 번에 0.6 s 였다(2026-09-26).
_LOADED = {}


def boundaries(map_dir):
    """<맵 폴더>/lane_boundary_set.json → {경계 idx: 경계}. 파일이 없으면 빈 사전.

    돌려준 사전은 **읽기만** 한다 — 캐시를 같이 쓴다. 파일 수정 시각이 바뀌면 다시 읽는다.
    """
    path = os.path.join(map_dir, 'lane_boundary_set.json')
    if not os.path.exists(path):
        return {}
    stamp = os.stat(path).st_mtime_ns
    cached = _LOADED.get(path)
    if cached is not None and cached[0] == stamp:
        return cached[1]
    with open(path, encoding='utf-8') as f:
        value = {b['idx']: b for b in json.load(f)}
    _LOADED[path] = (stamp, value)
    return value


def crossable(bounds, ids, missing_ok=False):
    """경계 idx 목록이 모두 흰색 점선인가. 모르는 경계가 있으면 넘지 않는다. 목록이 비었으면 missing_ok(기본 넘지 않는다)."""
    ids = ids if isinstance(ids, list) else [ids] if ids else []
    if not ids:
        return bool(missing_ok)
    for idx in ids:
        b = bounds.get(idx)
        if b is None or b.get('lane_shape') != ['Broken'] or b.get('lane_color') != ['white']:
            return False
    return True


def _heading(points, i, closed):
    """웨이포인트 i 의 진행 방향 단위 벡터 — 앞뒤 점으로 잰다. 잴 수 없으면 None."""
    n = len(points)
    a = points[(i - 1) % n] if closed else points[max(i - 1, 0)]
    b = points[(i + 1) % n] if closed else points[min(i + 1, n - 1)]
    dx, dy = b[0] - a[0], b[1] - a[1]
    d = math.hypot(dx, dy)
    return (dx / d, dy / d) if d > 1e-9 else None


class _Polyline:
    """옆 차로 링크 중심선. 두 중심선은 같은 방향으로 나아가므로 수선의 발을 직전 선분 근처에서 찾는다."""

    BACK, AHEAD = 4, 24             # 직전 선분 앞뒤로 볼 선분 수

    def __init__(self, points):
        self.p = [(float(q[0]), float(q[1])) for q in points]
        self.j = None               # 직전에 수선의 발이 떨어진 선분

    def foot(self, x, y):
        """(x, y) 에서 가장 가까운 중심선 위 점. 점이 둘 미만이면 None."""
        segs = len(self.p) - 1
        if segs < 1:
            return None
        rng = (range(segs) if self.j is None
               else range(max(0, self.j - self.BACK), min(segs, self.j + self.AHEAD)))
        best = None
        for j in rng:
            (ax, ay), (bx, by) = self.p[j], self.p[j + 1]
            vx, vy = bx - ax, by - ay
            vv = vx * vx + vy * vy
            t = 0.0 if vv < 1e-12 else max(0.0, min(1.0, ((x - ax) * vx + (y - ay) * vy) / vv))
            qx, qy = ax + t * vx, ay + t * vy
            d2 = (qx - x) ** 2 + (qy - y) ** 2
            if best is None or d2 < best[0]:
                best = (d2, j, qx, qy)
        self.j = best[1]
        return best[2], best[3]


def signed_offsets(points, indices, dst_points, closed):
    """웨이포인트 번호들 → 옆 차로 중심선까지 옆 거리(m, 왼쪽 +) 목록. 나란히 붙어 있지 않은 자리는 None."""
    line = _Polyline(dst_points)
    out = []
    for i in indices:
        h = _heading(points, i, closed)
        q = line.foot(points[i][0], points[i][1]) if h is not None else None
        if q is None:
            out.append(None)
            continue
        dx, dy = q[0] - points[i][0], q[1] - points[i][1]
        if abs(h[0] * dx + h[1] * dy) > MAX_ALONG_M:
            out.append(None)
            continue
        out.append(h[0] * dy - h[1] * dx)
    return out


def lane_spans(links, chain, points, spacing, closed, map_dir,
               min_offset=MIN_OFFSET_M, max_offset=MAX_OFFSET_M, trust_move_flag=TRUST_MOVE_FLAG):
    """링크 체인 · 등간격 웨이포인트 → 차선 변경 가능 구간 목록(start 순). links 는 route.LinkMap(L · length 를 쓴다).

    trust_move_flag — 경계 참조가 빈 링크는 can_move_*_lane · dst 만 보고 넘는다(머리말).
    """
    bounds = boundaries(map_dir)
    n = len(points)
    if not bounds or n < 2 or spacing <= 0.0:
        return []
    marks = {side: [None] * n for side in SIDES}        # 웨이포인트별 (옆 거리, 링크)
    s = 0.0
    for k, lid in enumerate(chain):
        length = links.length(lid)
        first = int(math.ceil(s / spacing - 1e-6))
        last = n if k == len(chain) - 1 else min(n, int(math.ceil((s + length) / spacing - 1e-6)))
        s += length
        link = links.L[lid]
        for side in SIDES:
            dst = link.get(f'{side}_lane_change_dst_link_idx')
            if (not link.get(f'can_move_{side}_lane') or dst not in links.L
                    or not crossable(bounds, link.get(f'lane_mark_{side}'), missing_ok=trust_move_flag)):
                continue
            sign = 1.0 if side == 'left' else -1.0
            idx = range(first, last)
            for i, d in zip(idx, signed_offsets(points, idx, links.L[dst]['points'], closed)):
                if d is not None and min_offset <= sign * d <= max_offset:
                    marks[side][i] = (d, lid)
    spans = []
    for side in SIDES:
        spans.extend(span for span in _runs(marks[side], side, spacing, closed) if span.length >= MIN_SPAN_M)
    return sorted(spans, key=lambda span: (span.start, span.side))


def _runs(marks, side, spacing, closed):
    """웨이포인트별 표시 → 이어진 구간들. 순환이면 빈 자리에서 훑기 시작해 끝 · 처음에 걸친 구간을 한 번에 잡는다."""
    n = len(marks)
    if all(m is None for m in marks):
        return []
    if closed and all(m is not None for m in marks):
        return [_span(marks, 0, n, side, spacing, n)]
    begin = next(i for i, m in enumerate(marks) if m is None) if closed else 0
    out, start = [], None
    for u in range(begin, begin + n + 1):               # 끝에 빈 자리를 하나 더 봐서 마지막 구간을 닫는다
        m = marks[u % n] if u < begin + n else None
        if m is not None and start is None:
            start = u
        elif m is None and start is not None:
            out.append(_span(marks, start, u, side, spacing, n))
            start = None
    return out


def _span(marks, a, b, side, spacing, n):
    """펼친 번호 [a, b) → LaneSpan. 한 바퀴를 넘긴 번호면 한 바퀴 당겨서 start 가 음수가 된다."""
    items = [marks[u % n] for u in range(a, b)]
    shift = n if b > n else 0
    return LaneSpan((a - shift) * spacing, (b - 1 - shift) * spacing, side,
                    tuple(d for d, _ in items), spacing, tuple(dict.fromkeys(lid for _, lid in items)))


def summarize(spans):
    """'왼쪽 2곳 245 m · 오른쪽 5곳 361 m' — 경로를 만들 때 로그에 찍는다."""
    parts = []
    for side in SIDES:
        mine = [span for span in spans if span.side == side]
        parts.append(f'{SIDE_NAMES[side]} {len(mine)}곳 {sum(span.length for span in mine):.0f} m')
    return ' · '.join(parts)
