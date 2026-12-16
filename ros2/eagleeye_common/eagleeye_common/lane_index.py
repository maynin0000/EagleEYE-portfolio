# -*- coding: utf-8 -*-
"""맵 위 한 점의 차로 — 가까운 같은 방향 차로 중심선까지 옆 거리 · 좌우 차선까지 반폭 · 넘어도 되는 차선인지 · 제한속도.
ROS 없이 돈다(S15P21A205-101).

판단 노드의 위험도(LANE_TOUCH · LANE_CROSS · SWERVE)가 주변 차량 트랙마다 부른다. 순찰 경로만 보는 lane_spans 와 달리
맵의 모든 링크를 본다 — 옆 차로에 있는 차도 재야 한다.

  후보      점에서 max_lateral_m 안에 중심선이 지나고 진행 방향이 max_heading_deg 안인 링크마다 가장 가까운 자리 하나.
            |옆 거리| 순으로 낸다. 링크 끝 너머로 MAX_ALONG_M 넘게 비껴 있으면 그 링크는 빼고 이어진 링크가 후보가 된다
  옆 거리   링크 진행 방향 기준 왼쪽 +
  반폭      중심선에서 좌우로 나란한(PARALLEL_DEG 안) 차선까지 수직 거리 — 링크를 처음 볼 때 SAMPLE_M 마다 재 두고 가까운
            표본을 쓴다. 링크에 적힌 차선(lane_mark_left / right)을 먼저 쓰고, 그 자리에 없으면 둘레에서 가장 가까운 나란한
            차선을 쓴다 — K-City 순찰 코스 표본의 56 % 는 링크에 적힌 차선만으로 반폭을 몰랐다(목록이 비었거나 차선이 그
            자리까지 이어지지 않는다). MIN_HALF_M ~ MAX_HALF_M 밖이면 모른다(None). 링크의 width_start · width_end 는
            K-City 257 링크 모두 3.5 기본값이라 쓰지 않는다
  넘어도 됨  그 차선이 흰색(또는 색 미정) 점선 한 줄이다 — 실선 · 황색 · 청색 · 복선은 차로 변경으로 넘는 선이 아니다.
            자차 차선 변경(lane_spans.crossable)은 흰색만 넘는다. 여기는 남의 차로 변경을 사건으로 세지 않으려는 쪽이라 넓게 본다
  제한속도   링크 max_speed(km/h) → m/s. 없거나 0 이면 None
"""

import collections
import json
import math
import os

from .lane_spans import boundaries

CELL_M = 10.0               # 격자 한 변
MAX_LATERAL_M = 3.5         # 이보다 먼 중심선은 후보가 아니다 — 차로 폭(K-City 3.6~4.2 m) 안팎
MAX_HEADING_DEG = 45.0
MAX_ALONG_M = 1.0           # 링크 끝 · 차선 끝 너머로 이만큼 넘게 비껴 있으면 나란히 붙은 것이 아니다
SAMPLE_M = 2.0              # 반폭을 재는 간격
MIN_HALF_M = 1.0            # 반폭이 이 범위 밖이면 그 차선은 이 차로의 차선이 아니다
MAX_HALF_M = 3.0
PARALLEL_DEG = 30.0         # 차선 선분이 링크와 이만큼 넘게 틀어져 있으면 보지 않는다 — 정지선 등


class LanePoint(collections.namedtuple(
        'LanePoint', 'link s lateral heading left_half right_half left_crossable right_crossable limit')):
    """링크 link 의 s (m) 자리.

    lateral — 중심선에서 옆 거리(m, 왼쪽 +). heading — 그 자리 진행 방향(rad). left_half · right_half — 중심선에서 좌우
    차선까지(m), 모르면 None. left_crossable · right_crossable — 그 차선이 흰 점선인가. limit — 제한속도(m/s) 또는 None.
    """

    __slots__ = ()

    @property
    def marked(self):
        """좌우 차선을 다 안다 — 차선 사건을 볼 수 있다."""
        return self.left_half is not None and self.right_half is not None

    def half(self, side):
        """side > 0 이면 왼쪽, 아니면 오른쪽 반폭."""
        return self.left_half if side > 0 else self.right_half

    def crossable(self, side):
        return self.left_crossable if side > 0 else self.right_crossable


def lane_crossable(boundary):
    """차로 변경으로 넘는 차선인가 — 흰색(또는 색 미정) 점선 한 줄."""
    return (boundary.get('lane_shape') == ['Broken']
            and boundary.get('lane_color') in (['white'], ['undefined']))


def _ids(value):
    if isinstance(value, list):
        return {v for v in value if v}
    return {value} if value else set()


def _limit(value):
    """max_speed(km/h, 문자열일 수 있다) → m/s. 모르거나 0 이면 None."""
    try:
        kmh = float(value)
    except (TypeError, ValueError):
        return None
    return kmh / 3.6 if kmh > 0.0 else None


class _Link:

    __slots__ = ('idx', 'points', 'cum', 'from_node', 'to_node', 'marks', 'limit', 'samples')

    def __init__(self, raw):
        self.idx = raw['idx']
        self.points = [(float(p[0]), float(p[1])) for p in raw['points']]
        self.cum = [0.0]
        for (ax, ay), (bx, by) in zip(self.points, self.points[1:]):
            self.cum.append(self.cum[-1] + math.hypot(bx - ax, by - ay))
        self.from_node = raw.get('from_node_idx')
        self.to_node = raw.get('to_node_idx')
        # 링크에 적힌 차선 — +1 왼쪽 · −1 오른쪽
        self.marks = {1.0: _ids(raw.get('lane_mark_left')), -1.0: _ids(raw.get('lane_mark_right'))}
        self.limit = _limit(raw.get('max_speed'))
        # SAMPLE_M 마다 (왼쪽 반폭, 오른쪽 반폭, 왼쪽 넘어도 됨, 오른쪽 넘어도 됨) — 처음 볼 때 잰다
        self.samples = None


class LaneIndex:
    """<맵 폴더>의 link_set.json · lane_boundary_set.json → 위치로 차로 후보를 찾는 격자 색인."""

    def __init__(self, map_dir, cell_m=CELL_M):
        with open(os.path.join(map_dir, 'link_set.json'), encoding='utf-8') as f:
            raw = json.load(f)
        self.bounds = boundaries(map_dir)
        self.cell = float(cell_m)
        self.links = {}
        self.grid = collections.defaultdict(list)           # 링크 선분
        for r in raw:
            if len(r.get('points') or []) < 2:
                continue
            link = self.links[r['idx']] = _Link(r)
            for k, ((ax, ay), (bx, by)) in enumerate(zip(link.points, link.points[1:])):
                for key in self._cells(min(ax, bx), min(ay, by), max(ax, bx), max(ay, by)):
                    self.grid[key].append((link, k))
        self.line_grid = collections.defaultdict(list)      # 차선 선분 (차선 idx, 시작 x, y, 끝 x, y)
        for idx, b in self.bounds.items():
            pts = [(float(p[0]), float(p[1])) for p in b.get('points') or []]
            for (ax, ay), (bx, by) in zip(pts, pts[1:]):
                for key in self._cells(min(ax, bx), min(ay, by), max(ax, bx), max(ay, by)):
                    self.line_grid[key].append((idx, ax, ay, bx, by))
        starts = collections.defaultdict(list)
        for link in self.links.values():
            if link.from_node is not None:
                starts[link.from_node].append(link.idx)
        self.next = {link.idx: {n for n in starts.get(link.to_node, ()) if n != link.idx}
                     for link in self.links.values() if link.to_node is not None}

    def curve_points(self, link_id, s, span=12.0):
        """링크 `link_id` 의 s 자리 앞뒤 `span` 중심선 점 셋. 곡률을 재는 데 쓴다.

        링크가 짧아 앞뒤를 다 못 잡으면 **양 끝으로 당긴다** — 그래도 세 점이 안 되면 None.
        이어지는 링크까지 따라가지는 않는다. 링크 경계의 곡률은 그 자리에서 잠깐 무뎌지는데,
        AI 피처에서 곡률은 도로 조건을 알려 주는 보조값이라(복원 오차에 직접 안 들어간다)
        그 정도로 충분하다.
        """
        link = self.links.get(str(link_id))
        if link is None or len(link.points) < 3:
            return None
        total = link.cum[-1]
        if total < 1e-6:
            return None
        mid = min(max(float(s), 0.0), total)
        back = max(0.0, mid - float(span))
        fore = min(total, mid + float(span))
        if fore - back < 1e-6:
            return None
        return tuple(self._point_at(link, d) for d in (back, mid, fore))

    @staticmethod
    def _point_at(link, s):
        """링크 중심선 위 s (m) 자리의 (x, y)."""
        import bisect

        k = max(0, min(bisect.bisect_right(link.cum, s) - 1, len(link.points) - 2))
        seg = link.cum[k + 1] - link.cum[k]
        t = 0.0 if seg < 1e-9 else (s - link.cum[k]) / seg
        (ax, ay), (bx, by) = link.points[k], link.points[k + 1]
        return (ax + (bx - ax) * t, ay + (by - ay) * t)

    def candidates(self, x, y, heading=None, max_lateral_m=MAX_LATERAL_M, max_heading_deg=MAX_HEADING_DEG):
        """(x, y) 둘레 차로 후보 — LanePoint 목록(|옆 거리| 순). heading(rad)을 주면 진행 방향이 그 안인 링크만."""
        r = float(max_lateral_m)
        best = {}
        for key in self._cells(x - r, y - r, x + r, y + r):
            for link, k in self.grid.get(key, ()):
                seg = link.cum[k + 1] - link.cum[k]
                if seg < 1e-9:
                    continue
                (ax, ay), (bx, by) = link.points[k], link.points[k + 1]
                hx, hy = (bx - ax) / seg, (by - ay) / seg
                along = (x - ax) * hx + (y - ay) * hy
                if (k == 0 and along < -MAX_ALONG_M) or (k == len(link.points) - 2 and along > seg + MAX_ALONG_M):
                    continue
                t = min(seg, max(0.0, along))
                d2 = (ax + hx * t - x) ** 2 + (ay + hy * t - y) ** 2
                if d2 <= r * r and (link.idx not in best or d2 < best[link.idx][0]):
                    best[link.idx] = (d2, link, k, t, hx, hy, hx * (y - ay) - hy * (x - ax))
        cos_max = math.cos(math.radians(max_heading_deg))
        out = []
        for _, link, k, t, hx, hy, lateral in best.values():
            if heading is not None and hx * math.cos(heading) + hy * math.sin(heading) < cos_max:
                continue
            s = link.cum[k] + t
            left, right, left_cross, right_cross = self._halves(link, s)
            out.append(LanePoint(link.idx, s, lateral, math.atan2(hy, hx),
                                 left, right, left_cross, right_cross, link.limit))
        out.sort(key=lambda p: abs(p.lateral))
        return out

    def connected(self, a, b, hops=2):
        """두 링크가 한 차로로 이어지는가 — 같은 링크이거나 앞뒤로 hops 개 링크 안에서 이어진다."""
        return a == b or self._reaches(a, b, hops) or self._reaches(b, a, hops)

    def _reaches(self, a, b, hops):
        frontier = {a}
        for _ in range(hops):
            frontier = {n for f in frontier for n in self.next.get(f, ())}
            if b in frontier:
                return True
        return False

    def _cells(self, x0, y0, x1, y1):
        c = self.cell
        for i in range(math.floor(x0 / c), math.floor(x1 / c) + 1):
            for j in range(math.floor(y0 / c), math.floor(y1 / c) + 1):
                yield i, j

    def _halves(self, link, s):
        if link.samples is None:
            link.samples = [self._measure(link, i * SAMPLE_M) for i in range(int(link.cum[-1] // SAMPLE_M) + 1)]
        return link.samples[min(len(link.samples) - 1, max(0, int(round(s / SAMPLE_M))))]

    def _measure(self, link, s):
        """링크 s 자리의 (왼쪽 반폭, 오른쪽 반폭, 왼쪽 넘어도 됨, 오른쪽 넘어도 됨). 적힌 차선을 먼저, 없으면 나란한 차선."""
        k = 0
        while k < len(link.points) - 2 and link.cum[k + 1] < s:
            k += 1
        seg = link.cum[k + 1] - link.cum[k]
        if seg < 1e-9:
            return None, None, False, False
        (ax, ay), (bx, by) = link.points[k], link.points[k + 1]
        hx, hy = (bx - ax) / seg, (by - ay) / seg
        px, py = ax + hx * (s - link.cum[k]), ay + hy * (s - link.cum[k])
        cos_par = math.cos(math.radians(PARALLEL_DEG))
        best = {}                                           # (쪽, 적혔나) → (반폭, 차선 idx)
        for key in self._cells(px - MAX_HALF_M, py - MAX_HALF_M, px + MAX_HALF_M, py + MAX_HALF_M):
            for idx, qx0, qy0, qx1, qy1 in self.line_grid.get(key, ()):
                vx, vy = qx1 - qx0, qy1 - qy0
                vv = vx * vx + vy * vy
                if vv < 1e-12 or abs(vx * hx + vy * hy) < cos_par * math.sqrt(vv):
                    continue
                t = max(0.0, min(1.0, ((px - qx0) * vx + (py - qy0) * vy) / vv))
                dx, dy = qx0 + t * vx - px, qy0 + t * vy - py
                if abs(hx * dx + hy * dy) > MAX_ALONG_M:
                    continue
                cross = hx * dy - hy * dx
                d, side = abs(cross), (1.0 if cross > 0.0 else -1.0)
                if not MIN_HALF_M <= d <= MAX_HALF_M:
                    continue
                slot = (side, idx in link.marks[side])
                if slot not in best or d < best[slot][0]:
                    best[slot] = (d, idx)
        row = []
        for side in (1.0, -1.0):
            pick = best.get((side, True)) or best.get((side, False))
            row.append((pick[0], lane_crossable(self.bounds[pick[1]])) if pick else (None, False))
        (left, left_cross), (right, right_cross) = row
        return left, right, left_cross, right_cross
