"""주변 차량 위험도 — 트랙마다 이상 주행 사건을 세고 시간 감쇠로 누적한다(룰 베이스 v1). ROS 없이 돈다(S15P21A205-101).

  risk = min(100, Σ w · 0.5^(Δt / 20 s))   최근 20 s 사건만 · 사건 하나가 n 하나 (명세 08 §3.7-(2))

입력은 인지 트랙(번호 · 위치 · 속도)과 MGeo 차로 후보(eagleeye_common.lane_index)뿐이다 — 카메라 없이 먼저(2026-09-15 결정).
판단 노드가 트랙 메시지마다 번호별 Sample 을 넣는다. 옆 거리는 그 트랙이 붙어 있는 차로의 중심선 기준이다.

  코드        명세 판정                                 세는 방법 — 명세에 없어 정한 것
  LANE_TOUCH  |옆 거리| > 반폭 − 0.9 m 가 0.3 s         한 번 다가갈 때 1 — 차로 안으로 돌아올 때 · 4 s 넘게 머물 때 센다
  LANE_CROSS  |옆 거리| > 반폭                          한 번 넘을 때 1 — 넘지 않는 선(실선 · 황색)은 넘는 순간, 흰 점선은
                                                        돌아올 때 · 4 s 넘게 걸칠 때 센다
  (차로 변경)  흰 점선을 넘어 옆 차로 안쪽에 0.5 s       그 넘음의 TOUCH · CROSS 는 세지 않는다 — 방향지시등을 못 봐 정상 변경과 못 가른다
  SWERVE      부호 반전 + 진폭 > 0.3 m, 2 s 안         +0.3 m 너머에서 −0.3 m 너머로(또는 반대로) 2 s 안에 건너갈 때 1
  ZIGZAG      SWERVE 3회 / 6 s                          SWERVE 와 따로 더한다 · 센 뒤에는 SWERVE 를 새로 3번 모아야 한다
  HARD_BRAKE  a_x < −3 m/s²                             1 s 창 속력 기울기(최소제곱)가 0.5 s 이어지면 1 · 2 m/s² 안으로 풀려야 다시 센다
  HARD_ACCEL  a_x > +3 m/s²                             같다
  FLOW_DEV    |속도 − 흐름 속도| > 5.5 m/s              2 s 이어지면 1 · 계속되면 10 s 마다 1

흐름 속도 — 같은 방향(45° 안)으로 움직이는 트랙이 3대 이상이면 차로 방향 속도의 중앙값(자기 포함), 모자라면 링크 제한속도다.
제한속도로 물러섰을 때는 그보다 빠를 때만 센다 — 정체 · 신호 대기로 느린 차를 흐름 이탈로 세지 않는다(명세 10 SC-04).

**오탐을 먼저 막는다**(명세 08 "정확도보다 오탐률"). 사건은 이런 트랙에서만 센다.
  - 속도를 믿고(번호 나이 — 노드가 가린다) 2 m/s 넘게 움직여 처음 자리에서 3 m 넘게 갔다
  - 차선을 아는 차로 안쪽(|옆 거리| < 반폭 − 0.9 m)에 1 s 머문 적이 있다 — 가드레일 · 벽 클러스터는 자차를 따라 움직여
    달리는 차처럼 보여도 차로 밖에 있다. 이어진 차로(앞뒤 링크)를 잃으면 다시 채운다
옆 거리는 0.6 s 시정수로 부드럽게 한다 — LiDAR 클러스터 중심 · 레이더 반사점이 프레임마다 흔들린다.
"""

import collections
import dataclasses
import math
import statistics

CODES = ('LANE_TOUCH', 'LANE_CROSS', 'SWERVE', 'ZIGZAG', 'HARD_BRAKE', 'HARD_ACCEL', 'FLOW_DEV')

# t — 시각(s). x · y — 맵 위치(m). speed — 속력(m/s). heading — 속도 방향(rad).
# lanes — 차로 후보(lane_index.LanePoint, |옆 거리| 순 · 없으면 빈 목록). known — 속도를 믿는가(번호 나이).
Sample = collections.namedtuple('Sample', 't x y speed heading lanes known')


@dataclasses.dataclass(frozen=True)
class RiskWeights:
    """사건 가중치 w — 명세 08 §3.7-(2) 표."""

    lane_touch: float = 12.0
    lane_cross: float = 22.0
    swerve: float = 12.0
    zigzag: float = 25.0
    hard_brake: float = 10.0
    hard_accel: float = 8.0
    flow_dev: float = 10.0

    def of(self, code):
        return getattr(self, code.lower())


@dataclasses.dataclass(frozen=True)
class RiskConfig:
    """판정 수치. 명세 값은 그대로 두고, 명세에 없는 것은 모듈 머리 표의 결정이다."""

    half_life_sec: float = 20.0         # 감쇠 반감기 T_half
    window_sec: float = 20.0            # 관측 창 — 이보다 오래된 사건은 버린다
    touch_margin_m: float = 0.9         # 반폭 − 이만큼 넘으면 차선에 닿았다
    touch_sec: float = 0.3              # 그 상태가 이만큼 이어지면 TOUCH
    rearm_m: float = 0.3                # 닿는 선에서 이만큼 더 안으로 들어와야 돌아온 것
    straddle_sec: float = 4.0           # 차선에 이만큼 넘게 머물면 돌아오기 전에 센다
    settle_sec: float = 0.5             # 옆 차로 안쪽에 이만큼 머물면 차로 변경을 마친 것
    swerve_amp_m: float = 0.3           # 진폭 — 중심에서 이만큼 너머끼리 건너가야 반전
    swerve_sec: float = 2.0
    zigzag_count: int = 3
    zigzag_sec: float = 6.0
    accel_mps2: float = 3.0
    accel_rearm_mps2: float = 2.0       # 기울기가 이 안으로 풀려야 다시 센다
    accel_window_sec: float = 1.0       # 속력 기울기를 재는 창
    accel_sec: float = 0.5              # 기울기가 문턱을 넘은 채 이만큼 이어지면 센다
    flow_dev_mps: float = 5.5
    flow_sec: float = 2.0
    flow_repeat_sec: float = 10.0
    flow_min_tracks: int = 3            # 같은 방향 트랙이 이만큼 안 되면 제한속도로 물러선다
    flow_heading_deg: float = 45.0
    flow_fresh_sec: float = 0.5         # 흐름 속도에 넣는 트랙 — 이 안에 표본이 들어온 것
    min_speed_mps: float = 2.0          # 이보다 느리면 움직이는 차로 보지 않는다
    min_travel_m: float = 3.0           # 움직이기 시작한 자리에서 이만큼 가야 차로 본다
    acquire_sec: float = 1.0            # 차로 안쪽에 이만큼 머물러야 사건을 센다
    smooth_sec: float = 0.6             # 옆 거리 저역통과 시정수
    forget_sec: float = 3.0             # 이만큼 표본이 없으면 트랙을 잊는다
    # 노드가 차로 후보를 찾는 옆 거리. 옆 차로에 자리 잡을(settle_sec) 때까지 원래 차로가 후보에 남아야 차로 변경으로 센다 —
    # 3.5 m 면 옆 차로 중심(K-City 3.4~4.2 m)에 닿기 전에 원래 차로가 빠져 차로를 잃은 것으로 다시 붙었다
    lane_search_m: float = 5.0


class _Excursion:
    """차선 쪽으로 한 번 다가간 것. side +1 왼쪽 · −1 오른쪽."""

    __slots__ = ('side', 'since', 'touch_at', 'cross_at', 'peak', 'counted')

    def __init__(self, side, t):
        self.side, self.since = side, t
        self.touch_at = self.cross_at = None
        self.peak = 0.0
        self.counted = set()


class TrackRisk:
    """트랙 하나 — 차로에 붙이고 사건을 세어 누적한다."""

    def __init__(self, cfg, weights, connected):
        self.cfg, self.weights, self.connected = cfg, weights, connected
        self.events = collections.deque()           # (시각, 코드)
        self.seen = None                            # 마지막 표본 시각
        self.anchor = None                          # 움직이기 시작한 자리
        self.moving = False
        self.heading = 0.0
        self.along = 0.0                            # 차로 방향 속도
        self.limit = None
        self.lane_changes = 0                       # 옆 차로로 옮겨 붙은 수 — 판단이 대상 차로 변경(SAFE-06)을 센다
        self.lane_change_side = 0                   # 마지막으로 옮긴 쪽 +1 왼쪽 · −1 오른쪽
        self.swerves = collections.deque()          # 센 SWERVE 시각
        self._reset_lane()
        self.speeds = collections.deque()           # (시각, 속력) — 기울기 창
        self.accel_since = dict.fromkeys(('HARD_BRAKE', 'HARD_ACCEL'))
        self.accel_armed = dict.fromkeys(('HARD_BRAKE', 'HARD_ACCEL'), True)
        self.flow_since = self.flow_last = None

    def observe(self, s):
        """움직임 · 차로 방향 속도 · 제한속도를 갱신한다. 흐름 속도를 모으기 전에 부른다."""
        c = self.cfg
        self.seen, self.heading = s.t, s.heading
        lane = s.lanes[0] if s.lanes else None
        if lane is not None:
            self.limit = lane.limit
            self.along = s.speed * max(0.0, math.cos(s.heading - lane.heading))
        else:
            self.along = s.speed
        if not s.known or s.speed < c.min_speed_mps:
            self.anchor, self.moving = None, False
            return
        if self.anchor is None:
            self.anchor = (s.x, s.y)
        if not self.moving:
            self.moving = math.hypot(s.x - self.anchor[0], s.y - self.anchor[1]) >= c.min_travel_m

    def update(self, s, flow, over_only):
        """사건 판정 → [(코드, 근거)]. observe 뒤에 부른다."""
        if not self.moving:
            self._reset_motion()
            return []
        found = self._lane(s)
        found += self._accel(s)
        found += self._flow(s, flow, over_only)
        for code, _ in found:
            self.events.append((s.t, code))
        return found

    def risk(self, now):
        c = self.cfg
        while self.events and now - self.events[0][0] > c.window_sec:
            self.events.popleft()
        total = sum(self.weights.of(code) * 0.5 ** (max(0.0, now - t) / c.half_life_sec)
                    for t, code in self.events)
        return min(100.0, total)

    def codes(self, now):
        """관측 창 안 근거 코드 — 서로 다른 것만, 처음 나온 순."""
        self.risk(now)
        return list(dict.fromkeys(code for _, code in self.events))

    def contributions(self, now):
        """관측 창 안 근거 코드별 위험도 기여분(감쇠 뒤) — [(코드, 값)], 처음 나온 순. 관제 사건 evidence_values 로 싣는다."""
        self.risk(now)
        out = {}
        for t, code in self.events:
            out[code] = out.get(code, 0.0) + self.weights.of(code) * 0.5 ** (max(0.0, now - t) / self.cfg.half_life_sec)
        return list(out.items())

    # ── 차로 ────────────────────────────────────────────────
    def _lane(self, s):
        own = self._own(s.lanes)
        if own is None:
            self._reset_lane()
            if not s.lanes:
                return []
            own = s.lanes[0]
        c = self.cfg
        if self.lat is None:
            self.lat = own.lateral
        else:
            dt = max(0.0, s.t - self.lat_t)
            self.lat += (own.lateral - self.lat) * dt / (c.smooth_sec + dt)
        self.ref, self.lat_t = own, s.t
        if not own.marked:
            # 차선을 모르는 곳(교차로 안 등) — 차로에는 붙어 있되 차선 사건은 보지 않는다
            self.excursion = self.switch = None
            self._reset_swerve()
            return []
        if self._lane_change(s, own):
            return []
        if not self.acquired:
            self._acquire(s, own)
            return []
        return self._touch_cross(s, own) + self._swerve(s)

    def _own(self, lanes):
        """지난번 차로와 이어진 후보 가운데 옆 거리가 가장 덜 바뀐 것. 처음이거나 이어진 후보가 없으면 None."""
        if self.ref is None:
            return None
        mine = [p for p in lanes if self.connected(self.ref.link, p.link)]
        if not mine:
            return None
        return min(mine, key=lambda p: abs(p.lateral - self.ref.lateral))

    def _lane_change(self, s, own):
        """차선을 넘어 옆 차로 안쪽에 settle_sec 머물면 그 차로로 옮겨 붙는다. 옮겼으면 True.

        넘은 차선이 흰 점선이었으면 그 넘음은 세지 않고 버린다(차로 변경). 넘지 않는 선이었으면 넘는 순간 이미 셌다.
        """
        c = self.cfg
        side = 1 if self.lat >= 0.0 else -1
        target = None
        if abs(self.lat) > own.half(side):
            bias = self.lat - own.lateral
            for p in s.lanes:
                if not p.marked or self.connected(own.link, p.link) or (own.lateral - p.lateral) * side <= 0.0:
                    continue
                est = p.lateral + bias
                if abs(est) < p.half(1 if est >= 0.0 else -1) - c.touch_margin_m:
                    target = (p, est)
                    break
        if target is None:
            self.switch = None
            return False
        p, est = target
        if self.switch is None or self.switch[0] != p.link:
            self.switch = (p.link, s.t)
        if s.t - self.switch[1] < c.settle_sec:
            return False
        self.ref, self.lat = p, est
        self.excursion = self.switch = None
        self._reset_swerve()
        self.lane_changes += 1
        self.lane_change_side = side
        return True

    def _acquire(self, s, own):
        """차로 안쪽에 acquire_sec 머물면 사건을 세기 시작한다."""
        c = self.cfg
        if abs(self.lat) < own.half(1 if self.lat >= 0.0 else -1) - c.touch_margin_m:
            if self.inside_since is None:
                self.inside_since = s.t
            self.acquired = s.t - self.inside_since >= c.acquire_sec
        else:
            self.inside_since = None

    def _touch_cross(self, s, own):
        c = self.cfg
        side = 1 if self.lat >= 0.0 else -1
        half = own.half(side)
        zone = half - c.touch_margin_m
        a = abs(self.lat)
        ex = self.excursion
        found = []
        if ex is not None and ex.side != side and a > zone:
            found += self._count(ex, own, '반대쪽 차선으로 넘어감')
            ex = self.excursion = None
        if a > zone:
            if ex is None:
                ex = self.excursion = _Excursion(side, s.t)
            ex.peak = max(ex.peak, a)
            if ex.touch_at is None and s.t - ex.since >= c.touch_sec:
                ex.touch_at = s.t
            if a > half and ex.cross_at is None:
                ex.cross_at = s.t
                if not own.crossable(side):
                    found += self._count(ex, own, '넘는 순간')
            start = ex.cross_at if ex.cross_at is not None else ex.touch_at
            if start is not None and s.t - start >= c.straddle_sec:
                found += self._count(ex, own, f'{c.straddle_sec:g} s 넘게 걸침')
        elif ex is not None:
            if ex.touch_at is None and ex.cross_at is None:
                self.excursion = None               # touch_sec 이 못 되게 닿았다 — 세지 않는다
            elif a < zone - c.rearm_m:
                found += self._count(ex, own, '차로 안으로 돌아옴')
                self.excursion = None
        return found

    def _count(self, ex, own, why):
        line = '흰 점선' if own.crossable(ex.side) else '넘지 않는 선'
        where = (f"{'왼쪽' if ex.side > 0 else '오른쪽'} {line} · 최대 옆 {ex.peak:.2f} m / 반폭 "
                 f'{own.half(ex.side):.2f} m · {why}')
        found = []
        for code, at in (('LANE_TOUCH', ex.touch_at), ('LANE_CROSS', ex.cross_at)):
            if at is not None and code not in ex.counted:
                ex.counted.add(code)
                found.append((code, where))
        return found

    def _swerve(self, s):
        c = self.cfg
        zone = 1 if self.lat > c.swerve_amp_m else -1 if self.lat < -c.swerve_amp_m else 0
        found = []
        if zone:
            if zone != self.swerve_side:
                other = self.neg_at if zone > 0 else self.pos_at
                if other is not None and s.t - other <= c.swerve_sec:
                    way = '오른쪽 → 왼쪽' if zone > 0 else '왼쪽 → 오른쪽'
                    found.append(('SWERVE', f'{way} {s.t - other:.1f} s · 진폭 {c.swerve_amp_m:g} m 너머'))
                    self.swerves.append(s.t)
                    if zone > 0:
                        self.neg_at = None
                    else:
                        self.pos_at = None
                self.swerve_side = zone
            if zone > 0:
                self.pos_at = s.t
            else:
                self.neg_at = s.t
        while self.swerves and s.t - self.swerves[0] > c.zigzag_sec:
            self.swerves.popleft()
        if found and len(self.swerves) >= c.zigzag_count:
            found.append(('ZIGZAG', f'SWERVE {len(self.swerves)}회 / {c.zigzag_sec:g} s'))
            self.swerves.clear()
        return found

    def _reset_swerve(self):
        self.swerve_side, self.pos_at, self.neg_at = 0, None, None

    def _reset_lane(self):
        self.ref = None                             # 붙어 있는 차로(LanePoint)
        self.lat = self.lat_t = None                # 그 차로 기준 부드럽게 한 옆 거리
        self.acquired = False
        self.inside_since = None
        self.excursion = None
        self.switch = None                          # (옮겨 갈 링크, 옆 차로 안쪽에 든 시각)
        self._reset_swerve()
        self.swerves.clear()

    # ── 가감속 · 흐름 ───────────────────────────────────────
    def _accel(self, s):
        c = self.cfg
        self.speeds.append((s.t, s.speed))
        while s.t - self.speeds[0][0] > c.accel_window_sec:
            self.speeds.popleft()
        if len(self.speeds) < 4 or s.t - self.speeds[0][0] < 0.8 * c.accel_window_sec:
            return []
        slope = _slope(self.speeds)
        found = []
        for code, sign in (('HARD_BRAKE', -1.0), ('HARD_ACCEL', 1.0)):
            a = sign * slope
            if a > c.accel_mps2:
                if self.accel_since[code] is None:
                    self.accel_since[code] = s.t
                if self.acquired and self.accel_armed[code] and s.t - self.accel_since[code] >= c.accel_sec:
                    self.accel_armed[code] = False
                    found.append((code, f'{slope:+.1f} m/s² · {s.speed:.1f} m/s'))
            else:
                self.accel_since[code] = None
                if a < c.accel_rearm_mps2:
                    self.accel_armed[code] = True
        return found

    def _flow(self, s, flow, over_only):
        c = self.cfg
        dev = None if flow is None else self.along - flow
        hit = (self.acquired and dev is not None
               and (dev > c.flow_dev_mps if over_only else abs(dev) > c.flow_dev_mps))
        if not hit:
            self.flow_since = self.flow_last = None
            return []
        if self.flow_since is None:
            self.flow_since = s.t
        if s.t - self.flow_since < c.flow_sec or (
                self.flow_last is not None and s.t - self.flow_last < c.flow_repeat_sec):
            return []
        self.flow_last = s.t
        basis = '제한속도' if over_only else '흐름'
        return [('FLOW_DEV', f'{self.along:.1f} m/s · {basis} {flow:.1f} m/s')]

    def _reset_motion(self):
        self.speeds.clear()
        for code in self.accel_since:
            self.accel_since[code] = None
            self.accel_armed[code] = True
        self.flow_since = self.flow_last = None


def _slope(points):
    """[(t, v)] 최소제곱 기울기."""
    n = len(points)
    mt = sum(t for t, _ in points) / n
    mv = sum(v for _, v in points) / n
    den = sum((t - mt) ** 2 for t, _ in points)
    return sum((t - mt) * (v - mv) for t, v in points) / den if den > 1e-9 else 0.0


class RiskScorer:
    """번호별 TrackRisk 묶음. 한 메시지의 표본으로 흐름 속도를 내고 사건을 센다."""

    def __init__(self, cfg=None, weights=None, connected=None):
        self.cfg = cfg or RiskConfig()
        self.weights = weights or RiskWeights()
        # 두 링크가 한 차로로 이어지는가(lane_index.LaneIndex.connected). 없으면 같은 링크만 같은 차로다.
        self.connected = connected or (lambda a, b: a == b)
        self.tracks = {}

    def update(self, now, samples):
        """samples — {번호: Sample}. → {번호: [(코드, 근거)]} — 이번에 센 것만. 오래 표본이 없는 트랙은 잊는다."""
        for number, s in samples.items():
            if number not in self.tracks:
                self.tracks[number] = TrackRisk(self.cfg, self.weights, self.connected)
            self.tracks[number].observe(s)
        found = {}
        for number, s in samples.items():
            track = self.tracks[number]
            events = track.update(s, *self.flow_speed(track, now))
            if events:
                found[number] = events
        for number in [n for n, t in self.tracks.items() if now - t.seen > self.cfg.forget_sec]:
            del self.tracks[number]
        return found

    def flow_speed(self, track, now):
        """(흐름 속도 m/s, 제한속도로 물러섰나). 같은 방향으로 움직이는 트랙이 모자라면 그 트랙의 제한속도(모르면 None)."""
        c = self.cfg
        cos_max = math.cos(math.radians(c.flow_heading_deg))
        speeds = [t.along for t in self.tracks.values()
                  if t.moving and t.acquired and now - t.seen <= c.flow_fresh_sec
                  and math.cos(t.heading - track.heading) >= cos_max]
        if len(speeds) >= c.flow_min_tracks:
            return statistics.median(speeds), False
        return track.limit, True

    def risk(self, number, now):
        track = self.tracks.get(number)
        return 0.0 if track is None else track.risk(now)

    def inherit(self, new, old):
        """인지가 같은 차를 새 번호로 낼 때(대상 번호 다시 잇기) 옛 번호의 사건 · 차로 변경 수를 새 번호로 옮긴다."""
        before = self.tracks.pop(old, None)
        if before is None:
            return
        after = self.tracks.get(new)
        if after is None:
            self.tracks[new] = before
            return
        after.events = collections.deque(sorted(list(before.events) + list(after.events), key=lambda e: e[0]))
        after.lane_changes += before.lane_changes
        after.lane_change_side = after.lane_change_side or before.lane_change_side

    def top(self, now):
        """(번호, 위험도, 근거 코드) — 위험도가 가장 높은 트랙. 0 보다 큰 트랙이 없으면 (0, 0.0, [])."""
        best = (0, 0.0, [])
        for number, track in self.tracks.items():
            risk = track.risk(now)
            if risk > best[1]:
                best = (number, risk, track.codes(now))
        return best
