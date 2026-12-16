"""주행 기록기의 계산부 — ROS 없이 돈다. lap_recorder 가 표본마다 부른다.

  Series        표본 모음 — 평균 · 최대 · 백분위
  Odometer      기준 위치의 이동거리 적분 — 순간이동은 더하지 않는다
  RouteTracker  기준 위치를 경로에 대 본다 — 최근접 웨이포인트 · 선분 횡오차 · 진행(바퀴) · 완주

완료 조건("경로 횡오차 <= 0.5 m, 참값 대비, 구간 전체")을 재는 식이 전부 여기 있다. 노드(lap_recorder.py)는
ROS 배선 · 참값 출처 · CSV · 요약표만 맡는다. 식이 틀리면 합격 · 불합격이 뒤집히므로 테스트가 있어야 하고,
그러려면 ROS 없이 불러야 한다(S15P21A205-112).
"""

import math

import numpy as np

# 최근접 웨이포인트 탐색 창(점 개수). 창 안의 최근접이 이 거리보다 멀면 창을
# 벗어난 것으로 보고 전역 재탐색한다. route.nearest_offset 과 같은 20 m 기준.
SEARCH_BACK = 50
SEARCH_FWD = 250
RESEARCH_M = 20.0

# 표본 사이 이동거리가 이보다 크면 주행이 아니라 순간이동(리스폰·측위 점프)으로
# 보고 주행거리에 더하지 않는다. 20 Hz · 40 km/h 라도 한 표본에 0.6 m 다.
MAX_STEP_M = 5.0

# 완료 조건 2 (티켓 S15P21A205-71) — 경로 횡오차 상한(m). 요약표의 판정 한 줄에 쓴다.
CRITERION_CROSS_TRACK_M = 0.5


def segment_distance(px, py, ax, ay, bx, by):
    """점 (px, py) 에서 선분 AB 까지의 최단거리."""
    vx, vy = bx - ax, by - ay
    seg2 = vx * vx + vy * vy
    if seg2 < 1e-12:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * vx + (py - ay) * vy) / seg2
    t = max(0.0, min(1.0, t))           # 선분 밖이면 끝점까지의 거리
    return math.hypot(px - (ax + t * vx), py - (ay + t * vy))


class Series:
    """표본 모음. 요약에 필요한 평균·최대·백분위만 낸다."""

    def __init__(self):
        self.values = []

    def add(self, value):
        self.values.append(float(value))

    def __len__(self):
        return len(self.values)

    @property
    def mean(self):
        return sum(self.values) / len(self.values) if self.values else None

    @property
    def max(self):
        return max(self.values) if self.values else None

    def percentile(self, q):
        """선형보간 백분위. 표본이 적을 때 nearest-rank 는 최대값과 같아져
        분포를 보여주지 못한다."""
        if not self.values:
            return None
        s = sorted(self.values)
        if len(s) == 1:
            return s[0]
        pos = (len(s) - 1) * q
        lo = int(math.floor(pos))
        hi = min(lo + 1, len(s) - 1)
        return s[lo] + (s[hi] - s[lo]) * (pos - lo)


class Odometer:
    """기준 위치의 이동거리를 적분한다. 경로가 없어도 잰다.

    기준이 인지 pose 일 때는 측위 흔들림이 그대로 더해져 조금 부풀 수 있다.
    참값이 올 때는 그 문제가 없다.
    """

    def __init__(self, max_step_m=MAX_STEP_M):
        self.max_step = max_step_m
        self.distance = 0.0
        self._last = None

    def advance(self, x, y):
        if self._last is not None:
            step = math.hypot(x - self._last[0], y - self._last[1])
            if 1e-3 < step < self.max_step:
                self.distance += step
        self._last = (x, y)
        return self.distance


class RouteTracker:
    """기준 위치를 경로에 대 본다. points 는 등간격 웨이포인트 [(x, y), ...].

    closed 는 순환 코스인지. 완주는 순환 코스에서만 판정하고, 단방향 코스의 끝은 이어지지 않는다.
    """

    def __init__(self, points, closed, lap_radius_m=5.0):
        self.points = points
        self.pxy = np.asarray(points, dtype=float)
        self.closed = bool(closed)
        # 완주 판정에 쓰는 시작점 반경. 경로 인덱스가 한 바퀴를 돌았어도 위치가
        # 시작점 근처가 아니면 완주로 세지 않는다.
        self.lap_radius = float(lap_radius_m)
        self.window = np.arange(-SEARCH_BACK, SEARCH_FWD)
        self.hint = 0
        self.last_idx = None
        self.start_pos = None
        self.progress = 0.0             # 시작 인덱스 기준 누적 이동(점 개수). 역주행이면 음수
        self.laps_done = 0

    @property
    def n(self):
        return len(self.points)

    @property
    def progress_laps(self):
        return self.progress / self.n if self.n else 0.0

    def track(self, x, y):
        """기준 위치 한 표본 → (최근접 인덱스, 횡오차 m, 이번 표본에서 완주했나)."""
        idx = self.nearest(x, y)
        self.hint = idx
        cross = self.cross_track(idx, x, y)
        completed = self._advance_progress(idx, x, y)
        return idx, cross, completed

    def nearest(self, x, y):
        """hint 주변 창에서 최근접 웨이포인트. 창을 벗어나면 전역 재탐색한다.

        인덱스를 modulo 로 감싼다 — 순환 코스는 끝점과 시작점이 이어져 있어서
        창을 잘라 버리면 한 바퀴를 돌 때마다 최근접을 놓친다. 단방향 코스에서는
        감싸인 쪽이 물리적으로 멀어 최근접으로 뽑히지 않으므로 해가 없다.
        """
        n = self.n
        idx = (self.hint + self.window) % n
        near = self.pxy[idx]
        d2 = (near[:, 0] - x) ** 2 + (near[:, 1] - y) ** 2
        k = int(np.argmin(d2))
        best_i, best_d2 = int(idx[k]), float(d2[k])
        if best_d2 > RESEARCH_M * RESEARCH_M:
            all_d2 = (self.pxy[:, 0] - x) ** 2 + (self.pxy[:, 1] - y) ** 2
            j = int(np.argmin(all_d2))
            if float(all_d2[j]) < best_d2:
                best_i, best_d2 = j, float(all_d2[j])
        return best_i

    def cross_track(self, i, x, y):
        """경로까지의 최단거리. 웨이포인트가 아니라 **선분**까지 잰다.

        간격 1 m 경로에서 최근접 웨이포인트까지의 거리는 종방향 성분을 최대
        0.5 m 섞는다. 횡으로 0.3 m 벗어난 차가 0.58 m 로 기록되어 0.5 m 기준을
        넘겨 버리므로, 판정에 쓰려면 수직거리여야 한다.
        """
        n = self.n
        best = math.hypot(float(self.pxy[i, 0]) - x, float(self.pxy[i, 1]) - y)
        for a, b in ((i - 1, i), (i, i + 1)):
            if not self.closed and (a < 0 or b >= n):
                continue                # 단방향 코스의 끝은 이어지지 않는다
            pa, pb = self.pxy[a % n], self.pxy[b % n]
            best = min(best, segment_distance(
                x, y, float(pa[0]), float(pa[1]), float(pb[0]), float(pb[1])))
        return best

    def _advance_progress(self, idx, x, y):
        """경로 인덱스의 누적 이동을 센다. 역주행은 음수로 쌓인다. 새로 완주하면 True."""
        n = self.n
        if self.last_idx is None:
            self.last_idx = idx
            self.start_pos = (x, y)
            return False

        step = idx - self.last_idx
        # 끝점과 시작점이 이어져 있으므로 한 바퀴의 절반을 넘는 변화는 실제
        # 이동이 아니라 되감김이다. 부호를 살려 되돌려 놓는다.
        if step > n / 2:
            step -= n
        elif step < -n / 2:
            step += n
        self.progress += step
        self.last_idx = idx

        if not self.closed:
            return False                # 단방향 코스에는 완주가 없다
        # 완주는 두 조건을 **모두** 요구한다. 인덱스만 보면 경로가 스스로
        # 교차하는 지점에서 인덱스가 건너뛰어 완주로 오인되고, 위치만 보면
        # 시작점 근처에서 앞뒤로 움직이기만 해도 완주가 된다. progress 가 양수로
        # n 을 넘어야 하므로 경로를 거꾸로 타고 돌아온 것은 세지 않는다.
        laps = int(self.progress // n)
        if laps > self.laps_done and self._near_start(x, y):
            self.laps_done = laps
            return True
        return False

    def _near_start(self, x, y):
        if self.start_pos is None:
            return False
        return math.hypot(x - self.start_pos[0], y - self.start_pos[1]) <= self.lap_radius
