"""추종 대상 — 경로 앞 추종 범위 안인지 재고, 인지 번호가 바뀌면 같은 차를 다시 잇는다. ROS 없이 돈다(S15P21A205-102).

  따라갈 수 있다  순찰 경로에서 max_offset_m 안 · 진행 방향이 경로와 max_heading_deg 안 · 앞범퍼에서 경로를 따라 잰 갭이
                 0 < gap ≤ range_m. 제어 노드 FOLLOW 는 순찰 경로를 따라 갭을 잰다(control_node._follow_step) — 경로를
                 벗어나거나 뒤에 있거나 마주 오는 차는 따라갈 수 없다
  번호 다시 잇기  대상 번호가 메시지에 없으면 마지막으로 본 자리에서 속도로 민 곳에서 reattach_m 안 · 진행 방향 45° 안인 가장
                 가까운 트랙을 같은 차로 본다(마지막으로 본 뒤 reattach_sec 안). 레이더 추적기는 한 프레임만 놓쳐도 새 번호를
                 준다(point_tracker hold_sec 0) · 레이더와 LiDAR 가 번갈아 잡으면 번호가 바뀐다(radar_tracker.fuse)
속도가 min_speed_mps 보다 느린 트랙은 진행 방향을 보지 않는다 — 갓 잡힌 트랙은 속도가 0 이다.
"""

import collections
import dataclasses
import math

TrackState = collections.namedtuple('TrackState', 'x y vx vy')
# gap — 앞범퍼에서 경로를 따라 잰 갭(m). offset — 경로에서 옆 거리(m). along_speed — 경로 방향 속도(m/s).
Follow = collections.namedtuple('Follow', 'gap offset along_speed')


@dataclasses.dataclass(frozen=True)
class TargetConfig:
    range_m: float = 80.0           # 앞범퍼에서 이만큼 안 — LiDAR 앞 60 m 와 레이더 100 m 사이
    max_offset_m: float = 5.0       # 순찰 경로 차로와 옆 차로까지
    max_heading_deg: float = 45.0
    ego_front_m: float = 3.7        # 제어 follow.ego_front_m 과 같다
    back_m: float = 10.0            # 경로 최근접점을 자차 자리 뒤로 이만큼부터 찾는다
    reattach_m: float = 3.0         # 옆 차로 중심(약 3.5 m)보다 가깝게 — 막 놓쳤을 때 기준
    # **오래 못 봤으면 창을 넓힌다** (S15P21A205-204). 예측 오차는 시간에 비례하는데 3 m 로
    # 고정해 두면 1 초만 놓쳐도 못 찾는다 — 2026-09-18 실측에서 대상 보유 96 틱 중 41 틱이
    # '대상 안 보임' 이었다. 반경 = reattach_m + growth × 못 본 시간, 상한 reattach_max_m.
    reattach_growth_m_per_sec: float = 3.0
    reattach_max_m: float = 8.0
    reattach_sec: float = 2.0
    # 번호가 빠진 뒤 이만큼은 갈아타지 않고 예측 자리를 지킨다. LiDAR 가 한 프레임 놓치면 같은 차 옆에
    # 막 생긴 레이더 번호(속도 0)로 갈아탔다가 다음 프레임에 돌아오는데, 그때마다 제어가 '앞차 속도 0'
    # 으로 상한을 내려 브레이크를 밟았다(2026-09-22 KIAPI — 118 s 추적 동안 33 회, 자차 속도 톱니).
    reattach_after_sec: float = 0.5
    min_speed_mps: float = 2.0
    # 둘 다 움직이면 속력이 이만큼 넘게 다른 트랙으로는 잇지 않는다 — 대상이 옆 차로의 느린 차를 지나칠 때 둘이
    # 재연결 반경 안에 든다(2026-09-26 시연 교통 40 km/h · 대상 70 km/h, 차로 간격 3.8 m). 방향만 보면 이어 버린다.
    speed_tol_mps: float = 6.0
    # 움직이던 대상을 속도 0(막 생겨 속도를 모르는) 후보에 잇는 것을 허락하는가. 움직이는 후보가 없을 때만 받는데, 옆 차로
    # 느린 차 곁에서 대상 번호가 끊기면 그 차의 새 번호가 잡혔다(2026-09-26 KIAPI 시연 교통 #145 → #163). 시연은 끈다.
    allow_still: bool = True
    # 예측에 쓰는 속도의 프레임 간 변화 상한(가속도, m/s²). 인지 속도가 한 프레임에 15.5 → 21.4 m/s 로 튀어
    # (2026-09-23 KIAPI 10회차 — 앞차 상한은 16.7) 예측 자리가 실제보다 앞으로 밀려 재연결 반경을 벗어났다.
    # 승용차 가속 한계 안으로 묶으면 튄 값이 예측을 끌고 가지 못한다.
    max_accel_mps2: float = 5.0
    # ── 위험한 트랙에는 창을 넓힌다 (`relaxed=True`) ─────────────────────
    #
    # **이상주행일수록 추종 범위에서 빠지는 것이 원래 문제였다.** 사행하는 차는 옆으로 밀려
    # 나가고 속도 벡터가 경로 방향에서 크게 틀어지는데, 그게 바로 「따라갈 수 없다」 판정에
    # 걸린다 — 2026-09-25 KIAPI 실측에서 룰이 위험도를 **100(최대)** 까지 올린 트랙이
    # `추종범위 밖` 으로 후보에서 빠져 관찰이 한 번도 안 열렸다.
    #
    # 그래서 위험도가 관찰 문턱을 넘은 트랙에만 옆 거리와 방향 관문을 넓힌다. 앞 거리
    # (`range_m`)와 갭은 그대로다 — 그건 인지 사거리와 SAFE 판정의 근거라 건드리면 안 된다.
    # **낡은 값을 들고 있는 방식은 쓰지 않는다** — 갭이 옛것이면 SAFE-02 가 잘못 판정한다.
    risky_max_offset_m: float = 8.0     # 5.0 → 8.0. 옆 차로 하나 더까지(3.5 m × 2 + 여유)
    risky_max_heading_deg: float = 90.0  # 45° → 90°. 옆으로 틀어도 뒤로 가는 것만 아니면 본다
    # **자차 옆·살짝 뒤까지 본다.** 의심 차량이 우리 차로를 비키면 우리가 가속해 그냥 지나쳐
    # 버린다 — 2026-09-25 실측에서 위험도 34 인 트랙이 `자차 기준 앞 -1 m · 옆 +1.5 m ·
    # 방향차 -21°` 로 잡혔다. 옆 거리도 방향도 멀쩡한데 「앞」이 아니라서 후보에서 빠졌다.
    # 지나쳤다고 놓으면 그때부터 다시는 못 잡는다.
    # 음수 갭은 SAFE-02 에서 위반으로 세지 않는다(앞에 없는 차는 들이받을 수 없다).
    risky_back_gap_m: float = 15.0


def follow_view(points, closed, spacing, ego_index, x, y, vx, vy, cfg, relaxed=False):
    """경로 앞 추종 범위 안이면 Follow, 아니면 None. ego_index — 자차 최근접 웨이포인트.

    `relaxed` — 위험도가 높은 트랙이면 옆 거리 · 방향 관문을 넓힌다(TargetConfig 주석 참고).
    """
    n = len(points)
    if n < 2:
        return None
    lo = ego_index - int(cfg.back_m / spacing)
    hi = ego_index + int(math.ceil((cfg.range_m + cfg.ego_front_m + cfg.back_m) / spacing))
    if not closed:
        lo, hi = max(0, lo), min(n, hi)
    best_i, best_d2 = None, math.inf
    for k in range(lo, hi):
        i = k % n
        d2 = (points[i][0] - x) ** 2 + (points[i][1] - y) ** 2
        if d2 < best_d2:
            best_i, best_d2 = i, d2
    max_offset = cfg.risky_max_offset_m if relaxed else cfg.max_offset_m
    if best_i is None or best_d2 > max_offset ** 2:
        return None
    ahead = (best_i - ego_index) % n if closed else best_i - ego_index
    if closed and ahead * spacing > 0.5 * n * spacing:
        ahead -= n                      # 순환 경로에서 '거의 한 바퀴 앞' 은 사실 뒤다
    gap = ahead * spacing - cfg.ego_front_m
    lo_gap = -cfg.risky_back_gap_m if relaxed else 0.0
    if not lo_gap < gap <= cfg.range_m:
        return None
    j = (best_i + 1) % n if closed else min(best_i + 1, n - 1)
    a = best_i if j != best_i else best_i - 1
    hx, hy = points[j][0] - points[a][0], points[j][1] - points[a][1]
    norm = math.hypot(hx, hy)
    if norm < 1e-9:
        return None
    along = (vx * hx + vy * hy) / norm
    speed = math.hypot(vx, vy)
    max_heading = cfg.risky_max_heading_deg if relaxed else cfg.max_heading_deg
    if speed >= cfg.min_speed_mps and along < speed * math.cos(math.radians(max_heading)):
        return None
    return Follow(gap, math.sqrt(best_d2), along)


class TargetKeeper:
    """대상 번호 하나를 들고 있다가 인지 번호가 바뀌면 같은 차를 다시 잇는다."""

    def __init__(self, cfg=None):
        self.cfg = cfg or TargetConfig()
        self.clear()

    def clear(self):
        self.target, self.last, self.seen_at = 0, None, None

    def start(self, number, state, now):
        self.target, self.last, self.seen_at = int(number), state, now

    def update(self, now, tracks, allow=None):
        """tracks — {번호: TrackState}(이번 메시지). 번호를 다시 이었으면 (옛 번호, 새 번호), 아니면 None.

        `allow(번호)` 를 주면 그것이 참인 트랙만 후보다. 부르는 쪽이 경로를 아는 자리라,
        **추종 범위(차로) 안에 있는 것만** 넘겨 길가 구조물과 옆 차로 차를 걸러낸다.
        """
        if not self.target:
            return None
        state = tracks.get(self.target)
        c = self.cfg
        if state is not None:
            dt = 0.0 if self.seen_at is None else now - self.seen_at
            self.last, self.seen_at = steady(self.last, state, dt, c.max_accel_mps2), now
            return None
        if self.last is None or now - self.seen_at > c.reattach_sec:
            return None
        dt = now - self.seen_at
        if dt < c.reattach_after_sec:
            return None                     # 잠깐 빠진 것이다 — 갈아타지 않고 기다린다
        px, py = self.last.x + self.last.vx * dt, self.last.y + self.last.vy * dt
        speed = math.hypot(self.last.vx, self.last.vy)
        cos_max = math.cos(math.radians(c.max_heading_deg))
        # 오래 못 봤을수록 예측이 부정확하다 — 그만큼 넓게 본다(설정 주석).
        radius = min(c.reattach_m + c.reattach_growth_m_per_sec * dt, c.reattach_max_m)
        best = still = None
        for number, t in tracks.items():
            if allow is not None and not allow(number):
                continue
            d = math.hypot(t.x - px, t.y - py)
            if d > radius or (best is not None and d >= best[0]):
                continue
            v = math.hypot(t.vx, t.vy)
            # **움직이던 차는 움직이는 후보를 먼저 고른다.** 속도 0 인 막 생긴 트랙(길가 물체 · 레이더 첫
            # 프레임)은 진행 방향 검사를 건너뛰어 예측 자리 안이면 그냥 잡혔다 — 2026-09-23 KIAPI 9회차:
            # #305 → #328(0 m/s)로 갈아탄 뒤 그것이 사라져 SAFE-05 ABORT. 다만 **아예 막으면** 갓 잡혀
            # 속도가 아직 0 인 진짜 앞차도 놓친다(11회차 위험도 48 → 23). 움직이는 후보가 있으면 그쪽을
            # 쓰고, 하나도 없을 때만 선 후보를 받는다.
            if speed >= c.min_speed_mps and v < c.min_speed_mps:
                if still is None or d < still[0]:
                    still = (d, number, t)
                continue
            if (speed >= c.min_speed_mps and v >= c.min_speed_mps
                    and (t.vx * self.last.vx + t.vy * self.last.vy < cos_max * speed * v
                         or abs(v - speed) > c.speed_tol_mps)):
                continue
            best = (d, number, t)
        best = best or (still if c.allow_still else None)
        if best is None:
            return None
        old = self.target
        _, self.target, self.last = best
        self.seen_at = now
        return old, self.target


class TrackLinker:
    """번호가 바뀐 **모든** 움직이는 트랙을 다시 잇는다 — 대상이 되기 전의 위험도 이력을 지키려고(2026-09-23).

    위험도는 번호별로 쌓이는데 인지 번호는 몇 초마다 바뀐다(2026-09-23 KIAPI 실측 — 앞차 번호가 100 s 에
    #24 → #29 → #310). TargetKeeper 는 이미 대상이 된 번호만 잇는다 — 그 전 단계(PATROL · 위험도 < 25)에서는
    번호가 바뀔 때마다 점수도 차로 획득(risk.acquire_sec)도 0 부터라 25 에 닿지 못했다(7회차: LANE_TOUCH +12
    한 번뿐). TargetKeeper 와 같은 규칙(예측 자리 · 커지는 반경 · 진행 방향 45°)으로 사라진 번호와 새 번호를
    잇고, 부르는 쪽이 (옛 번호, 새 번호) 를 받아 위험도 이력을 옮긴다. reattach_after_sec 는 쓰지 않는다 —
    대상 갈아타기의 '잠깐 기다림' 은 제어 상한이 튀는 것을 막는 것이고, 이력 잇기는 바로 하는 편이 맞다.
    """

    def __init__(self, cfg=None):
        self.cfg = cfg or TargetConfig()
        self.lost = {}              # 사라진 번호 → (TrackState, 마지막으로 본 시각)
        self.known = {}             # 지난 메시지에 보인 번호 → (TrackState, 본 시각)

    def update(self, now, tracks, allow=None):
        """tracks — {번호: TrackState}(이번 메시지). 이은 [(옛 번호, 새 번호)] 를 돌려준다. `allow(번호)` 가
        거짓인 새 번호는 잇지 않는다 — 부르는 쪽이 추종 범위 밖(길가 · 뒤)을 거른다."""
        c = self.cfg
        for number, (state, at) in self.known.items():
            if number not in tracks:
                self.lost[number] = (state, at)       # 예측은 마지막으로 **본** 시각부터 민다
        for number in [n for n, (_, at) in self.lost.items() if now - at > c.reattach_sec]:
            del self.lost[number]
        cos_max = math.cos(math.radians(c.max_heading_deg))
        links = []
        for number, t in tracks.items():
            if number in self.lost:
                del self.lost[number]           # 같은 번호가 돌아왔다 — 이을 것이 없다
                continue
            if number in self.known or (allow is not None and not allow(number)):
                continue
            best = None
            for old, (last, at) in self.lost.items():
                dt = now - at
                px, py = last.x + last.vx * dt, last.y + last.vy * dt
                radius = min(c.reattach_m + c.reattach_growth_m_per_sec * dt, c.reattach_max_m)
                d = math.hypot(t.x - px, t.y - py)
                if d > radius or (best is not None and d >= best[0]):
                    continue
                speed, v = math.hypot(last.vx, last.vy), math.hypot(t.vx, t.vy)
                if speed >= c.min_speed_mps and v < c.min_speed_mps:
                    continue                            # 움직이던 차를 선 것에 잇지 않는다(TargetKeeper 주석)
                if (speed >= c.min_speed_mps and v >= c.min_speed_mps
                        and (t.vx * last.vx + t.vy * last.vy < cos_max * speed * v
                             or abs(v - speed) > c.speed_tol_mps)):
                    continue
                best = (d, old)
            if best is not None:
                del self.lost[best[1]]
                links.append((best[1], number))
        self.known = {number: (steady(self.known[number][0], t, now - self.known[number][1], c.max_accel_mps2)
                               if number in self.known else t, now)
                      for number, t in tracks.items()}
        return links


# 대상을 고르는 기준 (S15P21A205-204). ahead 는 시험용이다 — decision_node 의 suspect.source.
SOURCE_RULE = 'rule'
SOURCE_AHEAD = 'ahead'


# 앞차 모드에서 "움직이는 차" 로 볼 최소 경로 방향 속도 (m/s). 위험도 룰의 같은 이름 값과 맞춘다
# (risk.RiskConfig.min_speed_mps) — 두 곳이 다르면 같은 트랙을 한쪽은 차로, 한쪽은 구조물로 본다.
AHEAD_MIN_SPEED_MPS = 2.0


def steady(prev, state, dt, max_accel_mps2):
    """prev → state 로 갈 때 속도 변화를 max_accel·dt 안으로 묶은 TrackState. 위치는 그대로 쓴다."""
    if prev is None or dt <= 0.0:
        return state
    limit = max_accel_mps2 * dt
    dvx, dvy = state.vx - prev.vx, state.vy - prev.vy
    dv = math.hypot(dvx, dvy)
    if dv <= limit:
        return state
    k = limit / dv
    return TrackState(state.x, state.y, prev.vx + dvx * k, prev.vy + dvy * k)


def choose(views, source=SOURCE_RULE, min_speed_mps=AHEAD_MIN_SPEED_MPS):
    """따라갈 수 있는 것 가운데 하나를 고른다. 없으면 None. ROS 없이 돈다.

        rule    최종 위험도가 가장 높은 트랙. **위험도가 0 이면 후보가 아니다**
        ahead   갭이 가장 작은 **움직이는** 앞차. 위험도를 보지 않는다

    ahead 가 위험도를 안 보는 이유 — 정상 주행하는 앞차는 룰 위험도가 0 이라 rule 로는 영원히
    후보에 들어오지 않는다. AI(의심 판별)가 붙기 전까지 추적을 돌려 보려면 다른 기준이 필요하다.
    추종 범위(경로 앞 · 옆 거리 · 진행 방향)는 `follow_view` 가 이미 걸러 준 뒤다.

    **움직이는 것만 고른다.** 갭만 보면 길가 구조물 · 정차한 차가 대상이 되고, 그 앞에 서서
    추적이 시작되지 않는다 — 2026-09-18 K-City 실측에서 정지 물체를 대상으로 잡아 갭 18.8 m 에
    몇 분을 서 있었다. 위험도 룰도 같은 이유로 느린 트랙을 세지 않는다(risk.py 머리 표).

    같은 값이면 트랙 번호가 작은 쪽이다 — 틱마다 대상이 흔들리지 않게 한다.
    """
    best = None
    for v in sorted(views, key=lambda s: s.track_id):
        if not v.followable:
            continue
        if source == SOURCE_AHEAD:
            if v.gap_m is None:
                continue                    # 갭을 모르면 앞차인지 가릴 수 없다
            if v.gap_m <= 0.0:
                # **앞차는 앞에 있어야 한다.** follow_view 는 위험도가 관찰 문턱을 넘으면 창을 뒤 15 m 까지
                # 넓히는데(달아나는 대상을 놓치지 않으려고), 문턱을 0 으로 두면 그 창이 늘 열린다. 그러면
                # 옆 · 뒤의 길가 헛트랙이 '가장 가까운 앞차' 로 잡혀 그 옆에 섰다(2026-09-25 KIAPI 실측 —
                # `갭 -5 m · 움직임 0` 인 #46 을 3 분 넘게 추적했다. 시뮬에는 자차뿐이었다).
                continue
            if v.along_speed < float(min_speed_mps):
                continue                    # 서 있는 것 · 마주 오는 것은 앞차가 아니다
            if best is None or v.gap_m < best.gap_m:
                best = v
        elif v.risk > 0.0 and (best is None or v.risk > best.risk):
            best = v
    return best
