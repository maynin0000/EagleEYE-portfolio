"""경로 좌표 — 맵 위 점을 순찰 경로 기준 (앞뒤 거리, 옆 거리)로 옮기고, 경로를 옆으로 민 점을 낸다. ROS 없이 돈다(S15P21A205-129).

차선 변경 기동이 쓴다. 옆 차로 물체가 자차 앞 · 옆 · 뒤 어디에 있는지(lane_change.occupancy)와 옆 차로로 민 경로
(Driver.execute lateral_offset)를 같은 좌표로 본다. 경로는 등간격 웨이포인트이고 경로 위 위치는 번호 × 간격이다 —
제어 노드가 path_hint × 간격으로 재는 것과 같다.
"""

import math

# project 가 먼저 성기게 훑는 간격(웨이포인트 수). 창 안 점을 모두 재면 트랙 하나에 수백 번이라 30 Hz 제어 틱에서 무겁다.
COARSE_STEP = 4


class PathFrame:

    def __init__(self, points, closed, spacing):
        self.points = [(float(p[0]), float(p[1])) for p in points]
        self.closed = bool(closed)
        self.spacing = float(spacing)
        self.headings = self._headings()

    @property
    def length(self):
        """한 바퀴 길이(m) — 번호 × 간격으로 감으므로 웨이포인트 수 × 간격이다."""
        return len(self.points) * self.spacing

    def _headings(self):
        """웨이포인트마다 진행 방향 단위 벡터 — 앞뒤 점으로 잰다. 잴 수 없는 점은 앞 점 방향을 물려받는다."""
        n = len(self.points)
        out, last = [], (1.0, 0.0)
        for i in range(n):
            a = self.points[(i - 1) % n] if self.closed else self.points[max(i - 1, 0)]
            b = self.points[(i + 1) % n] if self.closed else self.points[min(i + 1, n - 1)]
            dx, dy = b[0] - a[0], b[1] - a[1]
            d = math.hypot(dx, dy)
            if d > 1e-9:
                last = (dx / d, dy / d)
            out.append(last)
        return out

    def index(self, k):
        """펼친 번호 → 실제 번호. 순환이면 감고, 아니면 경로 밖이 None."""
        n = len(self.points)
        if self.closed:
            return k % n
        return k if 0 <= k < n else None

    def shifted(self, i, offset):
        """웨이포인트 i 를 왼쪽으로 offset(m) 민 점 (x, y). 오른쪽은 음수."""
        (x, y), (hx, hy) = self.points[i], self.headings[i]
        return x - hy * offset, y + hx * offset

    def project(self, x, y, hint, back_m=60.0, ahead_m=120.0):
        """(x, y) → (rel, lateral, heading). 창(웨이포인트 hint 뒤 back_m ~ 앞 ahead_m) 밖이면 None.

        rel      hint 자리에서 경로를 따라 잰 앞뒤 거리(m, 앞 +)
        lateral  경로에서 옆 거리(m, 왼쪽 +)
        heading  가장 가까운 웨이포인트의 진행 방향 단위 벡터 — 물체 속도를 경로 방향으로 나눌 때 쓴다
        """
        if not self.points:
            return None
        lo = hint - int(math.ceil(back_m / self.spacing))
        hi = hint + int(math.ceil(ahead_m / self.spacing))
        best = self._nearest(x, y, range(lo, hi + 1, COARSE_STEP))
        if best is None:
            return None
        best = self._nearest(x, y, range(max(lo, best - COARSE_STEP), min(hi, best + COARSE_STEP) + 1))
        if best is None or best in (lo, hi):
            return None                             # 창 끝에 걸렸다 — 창 밖에 있는 물체다
        i = self.index(best)
        (px, py), (hx, hy) = self.points[i], self.headings[i]
        dx, dy = x - px, y - py
        along = hx * dx + hy * dy
        if not self.closed and ((i == 0 and along < -self.spacing)
                                or (i == len(self.points) - 1 and along > self.spacing)):
            return None                             # 단방향 경로의 시작 앞 · 끝 너머
        return (best - hint) * self.spacing + along, hx * dy - hy * dx, (hx, hy)

    def _nearest(self, x, y, ks):
        """펼친 번호들 가운데 (x, y) 에 가장 가까운 것. 경로 밖 번호뿐이면 None."""
        best, best_d2 = None, float('inf')
        for k in ks:
            i = self.index(k)
            if i is None:
                continue
            px, py = self.points[i]
            d2 = (px - x) ** 2 + (py - y) ** 2
            if d2 < best_d2:
                best, best_d2 = k, d2
        return best

    def sharp_turns(self, window_m=20.0, turn_deg=20.0, step_m=2.0):
        """급곡선이 시작되는 경로 위 거리(m) 목록 — window_m 앞뒤 진행 방향이 turn_deg 넘게 다른 곳. 이어진 곳은 하나로.

        추월처럼 옆 차로로 한참 나가 있는 기동을 시작하지 않을 곳을 찾는다. 20 m 에 20° 는 반경 약 57 m 다.
        순환 경로면 이음매를 감고, 시작점이 음수일 수 있다(부르는 쪽이 한 바퀴로 감는다).
        """
        n = len(self.points)
        half = max(1, int(round(window_m / 2.0 / self.spacing)))
        step = max(1, int(round(step_m / self.spacing)))
        limit = math.cos(math.radians(turn_deg))
        out, inside = [], False
        for i in range(0 if self.closed else half, n if self.closed else n - half, step):
            (ax, ay), (bx, by) = self.headings[self.index(i - half)], self.headings[self.index(i + half)]
            sharp = ax * bx + ay * by < limit
            if sharp and not inside:
                out.append((i - half) * self.spacing)
            inside = sharp
        return out
