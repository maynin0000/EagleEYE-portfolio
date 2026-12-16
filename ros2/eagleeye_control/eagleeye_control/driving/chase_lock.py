# -*- coding: utf-8 -*-
"""추적 대상을 **번호가 아니라 물체로** 쥔다 — 번호가 바뀌거나 잠깐 끊겨도 같은 차를 이어 잡는다.

인지 트랙 번호는 1~4 초마다 바뀐다(레이더 번호 · LiDAR 번호 · 새 번호). 같은 차가 레이더 · LiDAR 두 번호로
나오기도 한다. 판단은 번호를 이어 붙이지만 0.5 s 뒤부터라 늦고, 제어는 판단 번호로만 대상을 찾았다 — 그 틱에 그
번호가 없으면 '소실' 로 추종 상한을 얼렸고, ACC · AEB · 옆 차로 점유는 같은 차의 새 번호를 남의 차로 봤다
(2026-09-26 KIAPI 실측 — 대상을 1 s 놓치자 ACC 가 브레이크 1.0 을 내 28.6 → 16.5 m/s).

여기서는 대상의 마지막 자리 · 속도로 지금 자리를 예측하고, 판단 번호가 없거나 엉뚱한 자리로 튀면 예측 자리
둘레의 트랙을 같은 차로 잇는다. 자리는 α-β 로 거른다 — 예측에서 jump_m 넘게 떨어진 측정은 jump_confirm 번
이어져야 받는다(레이더 · LiDAR 자리가 번갈아 붙어 한 틱에 수 m 튀었다). 대상 둘레의 다른 트랙(같은 차의 중복)은
`near_ids` 로 알려 ACC · AEB · 옆 차로 점유가 뺀다. `serial` 은 **다른 차로 바뀔 때만** 오른다 — 추종 제어는
이것으로 대상이 바뀌었는지 가린다. ROS 없이 돈다.

**시연에서는 SUSPECT 참값 위치로 한 번 더 확인한다**(`update(..., anchor=)` · eagleeye_common.suspect_fix). 위 규칙으로
고른 트랙이 SUSPECT 자리가 아니면 버리고 SUSPECT 자리 둘레의 트랙으로 옮긴다 — 없으면 못 본 것으로 둔다. 예측 자리만
믿으면 SUSPECT 가 인지에서 빠진 사이 옆을 나란히 달리는 차로 옮겨 갔다(2026-09-27 상암 — 판단 #147 · 제어 옆 5.7 m 의 #210).

**판단 번호가 참값 대상(suspect_fix.TRUTH_ID)이면 인지 트랙을 쥐지 않는다**(S15P21A205-238). 대상은 SUSPECT 참값을 지금
시각으로 민 것(`truth_source` 가 주는 (Fix, 흐른 시간))이고, 인지 트랙이 하나도 안 와도 이어진다. 참값이 끊기면 None
— 못 본 것이다. `near_ids` 는 그 자리 둘레의 인지 트랙(SUSPECT 의 중복)을 그대로 알린다. 확인 · 옮기기(anchor)로도
인지가 SUSPECT 를 몇 초씩 못 봐 SAFE-05 로 놓쳤다(2026-09-27 상암 sc_test6 — '확인 옮김 83 · 없음 84').
"""
import collections
import dataclasses
import math

from eagleeye_common import suspect_fix

# 참값 대상 — 인지 Track 과 같은 이름의 필드(x y vx vy id source velocity_known)를 가진다. source 로 받는 쪽이 뒤축 자리 →
# 뒷범퍼를 고친다(suspect_fix.TRUTH_SOURCE). a — 진행 방향 가속도(m/s², suspect_fix.Fix.a).
TruthTrack = collections.namedtuple('TruthTrack', 'x y vx vy id source velocity_known a', defaults=(0.0,))


@dataclasses.dataclass(frozen=True)
class ChaseLockConfig:
    gate_m: float = 4.0             # 예측 자리에서 이 안이면 같은 차다 (진행 방향)
    gate_growth_mps: float = 4.0    # 못 본 시간만큼 넓힌다
    gate_max_m: float = 9.0
    # 옆 방향 게이트 — 옆 차로 차는 3.5~3.8 m 옆이다. 같은 차의 중복 · 새 번호는 1~2 m 안이라 좁게 본다. 대상이 옆 차로
    # 느린 차를 지나칠 때 번호가 끊기자 그 차(속도 모름)로 갈아탄 적이 있다(2026-09-26 KIAPI 시연 교통 #145 → #163).
    lat_gate_m: float = 1.8
    lat_growth_mps: float = 2.0
    lat_gate_max_m: float = 3.0
    hold_sec: float = 2.5           # 못 봐도 이만큼은 예측 자리를 들고 간다(ACC · AEB 에서 빼는 자리)
    estimate_sec: float = 1.0       # 추종 · 차로 따라가기에는 이만큼까지만 예측 자리를 준다 — 넘으면 '못 봄'
    dup_radius_m: float = 5.0       # 대상 둘레 이 안의 다른 트랙은 같은 차의 중복으로 본다
    moving_mps: float = 3.0         # 움직이던 대상은 속도를 아는 트랙 가운데 이보다 느린 것으로 갈아타지 않는다
    # 속도가 이만큼 넘게 다른 트랙으로도 갈아타지 않는다 — 대상이 옆 차로의 느린 차를 지나칠 때 둘이 4 m 안에 든다
    # (시연 교통 40 km/h · 대상 70 km/h). 대상이 칼치기하며 내빼는 가속(+10 km/h)은 이 안이다.
    speed_tol_mps: float = 5.0
    alpha: float = 0.5              # 자리 거르기 — 예측과 측정 사이를 이만큼 측정 쪽으로
    beta: float = 0.05              # 속도 거르기 — 자리 잔차가 속도에 들어가는 몫
    speed_blend: float = 0.2        # 속도를 아는 트랙이면 그 속도를 이만큼 섞는다
    jump_m: float = 3.0             # 예측과 이보다 먼 측정은 튄 값이다
    jump_confirm: int = 4           # 튄 값이 이만큼 이어지면 그 자리로 옮긴다(정말 거기 있다)


class ChaseLock:
    """판단 대상 번호 + 인지 트랙 → 지금 대상(거른 자리 · 속도). 트랙은 .x .y .vx .vy .id .velocity_known 을 가진 것."""

    def __init__(self, cfg=None):
        self.cfg = cfg or ChaseLockConfig()
        self.serial = 0                 # 대상이 다른 차로 바뀔 때마다 오른다
        self.decision_id = 0
        self.relinks = 0                # 판단 번호가 아닌 트랙으로 이어 잡은 횟수 — 상태 줄 · 시험용
        self.rejected = 0               # 튄 값으로 버린 측정 수
        self.anchor_moves = 0           # SUSPECT 위치 확인으로 다른 트랙으로 옮긴 횟수
        self.anchor_misses = 0          # SUSPECT 자리에 트랙이 없어 대상을 못 본 것으로 둔 틱 수
        # 참값 대상의 자리 — (suspect_fix.Fix, 보낸 뒤 흐른 시간) 또는 None 을 주는 함수. 부르는 쪽(제어 노드)이 시연에서 건다.
        self.truth_source = None
        self._clear()

    def _clear(self):
        self.track = None               # 마지막으로 받은 트랙(거르기 전)
        self.bound_id = 0               # 지금 대상으로 쓰는 트랙 번호 — 판단 번호와 다를 수 있다
        self.x = self.y = None
        self.vx = self.vy = 0.0
        self.at = None                  # 거른 자리의 시각
        self.seen_at = None             # 마지막으로 측정을 받아들인 시각
        self.first_at = None            # 이 대상을 처음 받은 시각
        self._v_known = False           # 속도를 아는 측정을 섞었는가
        self._jumps = 0

    @property
    def velocity_known(self):
        """대상 속도를 믿을 수 있는가 — 속도를 아는 측정을 섞었거나 자리 거르기를 1.5 s 넘게 했다. 모르면 추종은 속도 0
        으로 보지 말고 자차 속도로 본다(속도 모르는 새 번호로 잡자 추종 상한이 0 이 되어 차가 섰다, 2026-09-26)."""
        if self.truth:
            return True
        return self._v_known or (self.first_at is not None and self.seen_at is not None
                                 and self.seen_at - self.first_at >= 1.5)

    @property
    def truth(self):
        """판단 대상이 참값 대상(suspect_fix.TRUTH_ID)인가."""
        return self.decision_id == suspect_fix.TRUTH_ID

    def _truth_track(self, anchor=None):
        """참값 대상의 지금 자리(TruthTrack). 참값이 끊겼으면 None. truth_source 가 없으면 받은 anchor 를 쓴다."""
        if self.truth_source is not None:
            anchor = self.truth_source()
        if anchor is None:
            return None
        fix, dt = anchor
        x, y = suspect_fix.predict(fix, dt)
        return TruthTrack(x, y, fix.vx, fix.vy, suspect_fix.TRUTH_ID, suspect_fix.TRUTH_SOURCE, True, fix.a)

    # ── 묻기 ──
    def center(self, now):
        """지금 대상 자리 — 못 본 지 hold_sec 안이면 예측 자리, 아니면 None. 참값 대상이면 참값 자리."""
        if self.truth:
            t = self._truth_track()
            return None if t is None else (t.x, t.y)
        if self.at is None or self.seen_at is None or now - self.seen_at > self.cfg.hold_sec:
            return None
        dt = max(0.0, now - self.at)
        return self.x + self.vx * dt, self.y + self.vy * dt

    def estimate(self, now):
        """지금 대상 트랙 — 거른 자리를 지금 시각으로 민 것. 못 본 지 estimate_sec 이 넘으면 None.

        참값 대상이면 참값을 지금 시각으로 민 TruthTrack — 끊겼으면 None.
        """
        if self.truth:
            return self._truth_track()
        if self.track is None or self.seen_at is None or now - self.seen_at > self.cfg.estimate_sec:
            return None
        x, y = self.center(now)
        return self.track._replace(x=x, y=y, vx=self.vx, vy=self.vy)

    def near_ids(self, tracks, now):
        """대상과 그 둘레(같은 차의 중복) 트랙 번호 — ACC · AEB · 옆 차로 점유가 뺀다."""
        out = {n for n in (self.bound_id, self.decision_id) if n}
        at = self.center(now)
        if at is not None:
            r = self.cfg.dup_radius_m
            out.update(t.id for t in tracks if t.id and math.hypot(t.x - at[0], t.y - at[1]) <= r)
        return out

    # ── 갱신 ──
    def update(self, now, decision_id, tracks, anchor=None):
        """이번 트랙 목록으로 대상을 갱신한다. 이번에 대상으로 받은 트랙(거르기 전) 또는 None.

        anchor — (suspect_fix.Fix, 보낸 뒤 흐른 시간) 또는 None. 주면 고른 트랙이 SUSPECT 자리인지 확인한다(머리말).
        판단 번호가 참값 대상이면 트랙을 보지 않고 참값 자리를 돌려준다(끊겼으면 None).
        """
        if decision_id == suspect_fix.TRUTH_ID:
            if not self.truth:
                self._clear()
                self.serial += 1
                self.decision_id = self.bound_id = suspect_fix.TRUTH_ID
            return self._truth_track(anchor)
        if self.truth:
            self._clear()                   # 참값 대상을 놓았다 — 아래에서 새 대상으로 처음부터 잡는다
            self.decision_id = 0
        if not decision_id:
            if self.decision_id or self.track is not None:
                self._clear()
            self.decision_id = 0
            return None
        by_id = {t.id: t for t in tracks if t.id}
        pred = self.center(now)
        if decision_id != self.decision_id:
            t = by_id.get(decision_id)
            # 판단이 번호를 바꿨다 — 새 번호가 예측 자리 둘레거나 아직 안 보이면 같은 차(중복 · 새 번호), 멀면 다른 차다.
            # 같은 차면 아래에서 **쥔 번호를 먼저** 본다 — 판단이 같은 차의 중복 번호로 갈아탔다가 그 번호가 처지자
            # 엉뚱한 것을 10 s 쥐었다(2026-09-26 KIAPI #134).
            # 다른 차인지는 **자리로만** 가린다 — 예측 자리 둘레인데 속도가 다른 번호(처지는 중복 · 옆을 지나는 느린 차)로
            # 판단이 갈아탔으면 판단이 잘못 이은 것이고, 쥔 차가 보이는 한 쥔 차를 쫓는다.
            near = t is not None and pred is not None and \
                math.hypot(t.x - pred[0], t.y - pred[1]) <= self._gate(now)
            if pred is None or (t is not None and not near):
                self._clear()
                self.serial += 1
                pred = None
            self.decision_id = decision_id
        cand = None
        # 1) 쥔 번호 · 판단 번호가 예측 자리 둘레에 있으면 그대로
        for number in (self.bound_id, decision_id):
            t = by_id.get(number)
            if t is not None and (pred is None or self._plausible(t, pred, now)):
                cand = t
                break
        # 2) 없거나 엉뚱한 자리로 갔다 — 예측 자리 둘레의 다른 번호로 잇는다
        if cand is None and pred is not None:
            near = [t for t in tracks if self._plausible(t, pred, now)]
            if near:
                cand = min(near, key=lambda t: math.hypot(t.x - pred[0], t.y - pred[1]))
                self.relinks += 1
        # 3) 둘레에 아무것도 없는데 **쥐고 있던 번호**는 있다 — 튄 값일 수 있으니 _take 가 한두 번은 버리고 이어지면
        #    받는다. 판단이 새로 준 번호는 여기서 받지 않는다 — 옆 차로 차로 갈아탄 것일 수 있다(1 · 2 를 못 넘었다).
        if cand is None and pred is not None:
            t = by_id.get(self.bound_id)
            if t is not None and self._moving_ok(t):
                cand = t
        if anchor is not None:
            cand = self._check_anchor(cand, tracks, anchor, pred)
        if cand is None:
            return None
        self._take(now, cand)
        return cand

    def _check_anchor(self, cand, tracks, anchor, pred):
        """고른 트랙이 SUSPECT 자리가 아니면 SUSPECT 자리 둘레의 트랙으로 바꾼다. 없으면 None(못 봄)."""
        fix, dt = anchor
        if cand is not None and suspect_fix.matches(fix, dt, cand.x, cand.y):
            return cand
        near = [t for t in tracks if t.id and suspect_fix.matches(fix, dt, t.x, t.y)]
        if not near:
            self.anchor_misses += 1
            return None
        best = min(near, key=lambda t: suspect_fix.distance(fix, dt, t.x, t.y))
        self.anchor_moves += 1
        if pred is not None and math.hypot(best.x - pred[0], best.y - pred[1]) > self.cfg.jump_m:
            # 다른 차를 쥐고 있었다 — 거른 자리 · 속도를 버리고 새로 잡는다. 튄 값 거르기(_take)가 옛 차 자리를 붙들지 않게.
            self.at = None
            self.serial += 1
        return best

    def _gate(self, now):
        c = self.cfg
        if self.seen_at is None:
            return c.gate_max_m
        return min(c.gate_max_m, c.gate_m + c.gate_growth_mps * max(0.0, now - self.seen_at))

    def _plausible(self, t, pred, now):
        """예측 자리 둘레이고 _moving_ok 다 — 다른 번호로 이어 잡을 때 쓴다.

        움직이는 대상이면 진행 방향과 옆 방향 게이트를 따로 본다 — 옆 차로 차(3.5~3.8 m 옆)는 옆 게이트에 걸린다.
        """
        dx, dy = t.x - pred[0], t.y - pred[1]
        gate = self._gate(now)
        speed = math.hypot(self.vx, self.vy)
        if speed >= self.cfg.moving_mps:
            hx, hy = self.vx / speed, self.vy / speed
            if abs(dx * hx + dy * hy) > gate or abs(-dx * hy + dy * hx) > self._lat_gate(now):
                return False
        elif math.hypot(dx, dy) > gate:
            return False
        return self._moving_ok(t)

    def _lat_gate(self, now):
        c = self.cfg
        if self.seen_at is None:
            return c.lat_gate_max_m
        return min(c.lat_gate_max_m, c.lat_gate_m + c.lat_growth_mps * max(0.0, now - self.seen_at))

    def _moving_ok(self, t):
        """움직이던 대상이면 멈춘 물체 · 거꾸로 가는 물체 · 속도가 크게 다른 차로 갈아타지 않는다."""
        speed = math.hypot(self.vx, self.vy)
        if speed >= self.cfg.moving_mps and t.velocity_known:
            other = math.hypot(t.vx, t.vy)
            if other < self.cfg.moving_mps:
                return False
            if t.vx * self.vx + t.vy * self.vy < 0.0:
                return False
            if abs(other - speed) > self.cfg.speed_tol_mps:
                return False
        return True

    def _take(self, now, t):
        c = self.cfg
        if self.at is None or self.seen_at is None or now - self.seen_at > c.hold_sec:     # 처음 · 오래 못 봄
            self._jumps = 0
            self.x, self.y = t.x, t.y
            self.vx, self.vy = (t.vx, t.vy) if t.velocity_known else (0.0, 0.0)
            self.first_at, self._v_known = now, bool(t.velocity_known)
        else:
            dt = max(1e-3, now - self.at)
            px, py = self.x + self.vx * dt, self.y + self.vy * dt
            rx, ry = t.x - px, t.y - py
            if math.hypot(rx, ry) > c.jump_m:
                self._jumps += 1
                if self._jumps < c.jump_confirm:
                    # 튄 값 — 자리는 예측으로 두고 측정은 버린다. 본 시각은 늘리지 않는다
                    self.rejected += 1
                    self.x, self.y, self.at = px, py, now
                    return
                self.x, self.y = t.x, t.y           # 이어졌다 — 정말 거기 있다
                if t.velocity_known:
                    self.vx, self.vy = t.vx, t.vy
                    self._v_known = True
            else:
                self.x, self.y = px + c.alpha * rx, py + c.alpha * ry
                self.vx += c.beta * rx / dt
                self.vy += c.beta * ry / dt
                if t.velocity_known:
                    if not self._v_known:           # 처음 아는 속도 — 섞지 않고 받는다(0 에서 끌어올리지 않게)
                        self.vx, self.vy = t.vx, t.vy
                    self.vx += c.speed_blend * (t.vx - self.vx)
                    self.vy += c.speed_blend * (t.vy - self.vy)
                    self._v_known = True
        self._jumps = 0
        self.at = self.seen_at = now
        self.bound_id = t.id
        self.track = t



# 참값 대상 최소 갭 제동 — 대상이 **자차 차로 폭 안**(옆 거리가 이 안)이면 앞에 붙은 것으로 본다. 두 차 반폭 합(약 1.9 m)에
# 차로 안 사행 여유를 더했다. 옆 차로 중심(3.5 m)보다 작다.
TRUTH_LANE_LAT_M = 2.2


def truth_body_gap(ego_x, ego_y, ego_yaw, ego_front_m, t, rear_m):
    """자차 기준 (앞범퍼 → 대상 뒷범퍼 거리, 옆 거리, 대상의 자차 진행 방향 속도). t 는 참값 대상(TruthTrack).

    **경로가 아니라 자차 좌표로 잰다.** 경로 투영은 대상이 경로 창 밖이거나 겹치면 None · 음수를 내는데, 그 순간이 가장
    위험하다. 음수 거리는 대상 뒷범퍼가 자차 앞범퍼보다 뒤 — 겹쳤거나 나란하다는 뜻이고, 옆 거리로 둘을 가른다.
    """
    dx, dy = t.x - float(ego_x), t.y - float(ego_y)
    c, s = math.cos(ego_yaw), math.sin(ego_yaw)
    lon, lat = dx * c + dy * s, -dx * s + dy * c
    return lon - float(ego_front_m) - float(rear_m), lat, t.vx * c + t.vy * s


def truth_brake(gap_m, lat_m, target_v, ego_v, min_gap_m, min_ttc_sec, behind_m, lat_max_m=TRUTH_LANE_LAT_M):
    """참값 대상과의 최소 갭 제동 — 걸어야 하면 이유 글, 아니면 ''.

    추적 중 AEB 는 대상 둘레 트랙을 뺀다(ACC 와 같은 이유 — 5 m 로 붙는 동안 긴급제동이 걸린다). 그러면 SUSPECT 와의
    충돌은 추종 제어만 막는데, 추종은 속도 상한만 내 PID 로 제동이 약하고(오차 5 m/s 에 0.4) SUSPECT 가 신호 앞에서
    급제동하면(sc_test6 −8 m/s²) 늦는다. 그래서 여기서 페달을 덮는다.

    gap_m · lat_m — truth_body_gap. **음수 갭도 자차 차로 폭 안(lat_max_m)이면 건다** — 붙었거나 겹친 것이다. 전에는 음수를
    「옆 · 뒤」로 보고 풀어, 신호 앞에서 붙는 순간 제동이 꺼져 추돌했다(2026-09-27 sc_test6). 대상 뒤축이 자차 뒤축보다
    뒤면(gap < −behind_m) 뒤에 있는 것이라 걸지 않는다. behind_m 은 자차 앞범퍼 + 대상 뒷범퍼(뒤축 → 뒤축이 0 인 자리).
    """
    if gap_m is None or lat_m is None or abs(lat_m) > lat_max_m or gap_m < -float(behind_m):
        return ''
    if gap_m < min_gap_m:
        return f'참값 대상 갭 {gap_m:.1f} m < {min_gap_m:g} m (옆 {lat_m:+.1f} m)'
    closing = float(ego_v) - float(target_v)
    if closing > 0.1 and gap_m / closing < min_ttc_sec:
        return f'참값 대상 TTC {gap_m / closing:.2f} s < {min_ttc_sec:g} s (갭 {gap_m:.1f} m · 좁혀 옴 {closing:.1f} m/s)'
    return ''


def truth_decel_brake(gap_m, lat_m, target_v, target_a, ego_v, margin_m, start_mps2, full_mps2, behind_m,
                      lat_max_m=TRUTH_LANE_LAT_M):
    """참값 대상 앞에서 서는 데 필요한 감속도만큼 브레이크를 직접 건다 — (브레이크 0~1, 필요 감속도 m/s², 이유).

    추종은 속도 상한만 내고 PID 가 페달을 정해, SUSPECT 가 신호 앞에서 감속하면 제동이 늦게 · 약하게 들어갔다. 최소 갭
    제동(truth_brake · 2 m)은 마지막 방어선이라 그보다 늦다(2026-09-27 sc_test6 — 3.5 m 에서 처음 브레이크, 범퍼 0.5 m).
    남은 거리(gap − margin)에서 필요 감속도를 둘로 재 큰 쪽을 쓴다.

        앞차 등속 · 좁혀 옴   (v_e − v_t)² / (2 · 남은 거리)
        앞차 감속 중          v_e² / (2 · (남은 거리 + 앞차 정지 거리 v_t² / 2|a_t|))

    start_mps2 아래면 걸지 않는다(PID 가 한다). 그 위는 필요 감속도 ÷ full_mps2 로 브레이크를 준다. 옆 차로 · 뒤는 보지 않는다
    (truth_brake 와 같은 판정).
    """
    if gap_m is None or lat_m is None or abs(lat_m) > lat_max_m or gap_m < -float(behind_m):
        return 0.0, 0.0, ''
    v_e, v_t = max(0.0, float(ego_v)), max(0.0, float(target_v))
    room = max(0.1, float(gap_m) - float(margin_m))
    need = (v_e - v_t) ** 2 / (2.0 * room) if v_e > v_t else 0.0
    if target_a is not None and target_a < -0.3 and v_e > 0.1:
        need = max(need, v_e * v_e / (2.0 * (room + v_t * v_t / (2.0 * -float(target_a)))))
    if need < start_mps2:
        return 0.0, need, ''
    brake = min(1.0, need / float(full_mps2))
    return brake, need, (f'참값 대상 앞 감속 필요 {need:.1f} m/s² → 브레이크 {brake:.2f} '
                         f'(갭 {gap_m:.1f} m · 자차 {v_e:.1f} · 대상 {v_t:.1f} m/s · {target_a or 0.0:+.1f} m/s²)')
