"""느린 앞차 추월 — 앞차가 목표 속도보다 느린 채로 오래 가면 차선 변경을 요청하고, 앞지르면 복귀를 요청한다. ROS 없이 돈다
(S15P21A205-130).

기동 자체(방향지시등 · 옆 차로 확인 · 옮김 · 복귀 · 구간 끝 강제 복귀)는 lane_change.LaneChange 가 한다. 여기서는 언제 요청할지만
정한다 — 제어 노드가 매 틱 update 를 부르고 돌려받은 요청('left' · 'return' · 'cancel')을 LaneChange.request 로 넘긴다.

  앞차        지금 차로(차로 중심 ± band_m) 앞 look_ahead_m 안에서 가장 가까운, 속도를 믿는 트랙. 속도는 경로 방향 성분
  시작        앞차가 start_gap_m 안으로 붙은 채(0 이면 거리 무관) 목표 속도 − 앞차 속도 ≥ 단계 추월 속도차가 단계 지속
              시간 동안 이어지고, 아래를 모두 만족할 때 'left'
                · 판단 OBSERVE 이상에서 앞차가 추적 대상(FollowTarget.target_id)이 아니다(SAFE-03)
                · 앞 no_start_m 안에 신호 정지선 · 교차로 회전 구간 · 급곡선(부르는 쪽이 hazard_ahead_m 로 준다)이 없다
                · 왼쪽 차선 변경 구간에서 옮기고 · 앞지르고 · 돌아오기까지 거리가 된다(passing_distance)
  앞지르기     옆 차로에 들어가면(KEEP) 앞차가 자차 뒤로 차 길이 + return_gap_m 만큼 멀어졌을 때 'return'
  그만두기     옮기기 전에 앞차가 빨라지거나(속도차가 절반 아래) lost_sec 동안 안 보이면 'cancel'. 옆 차로에서 앞차를
              lost_sec 동안 놓치거나 앞차가 자차보다 빨라지면 'return' — 경로 차로가 비었는지는 LaneChange 가 본다
  왼쪽으로만    도로교통법 앞지르기 방법 — 앞차의 왼쪽으로. 오른쪽 구간은 쓰지 않는다
"""

import collections
import dataclasses

from .lane_change import IDLE as LANE_IDLE
from .lane_change import KEEP as LANE_KEEP
from .lane_change import SHIFT as LANE_SHIFT
from .lane_change import SIGNAL as LANE_SIGNAL
from .lane_shift import shift_length

IDLE, WAIT, PASSING, RETURNING = 'IDLE', 'WAIT', 'PASSING', 'RETURNING'
STATE_NAMES = {IDLE: '추월 없음', WAIT: '추월 차선 변경 중', PASSING: '앞지르는 중', RETURNING: '추월 복귀 중'}

# track — lane_occupancy.Track. rel — 자차 원점에서 경로를 따라 앞 거리(m). gap — 앞범퍼에서 앞차 중심까지(m). speed — 경로 방향 속도.
Lead = collections.namedtuple('Lead', 'track rel gap speed')


@dataclasses.dataclass(frozen=True)
class OvertakeConfig:
    look_ahead_m: float = 60.0          # 앞차를 찾는 거리 — 인지 LiDAR 앞 관심영역
    band_m: float = 1.6                 # 지금 차로 중심에서 옆으로 이만큼 안이면 같은 차로
    no_start_m: float = 80.0            # 앞 이 안에 정지선 · 교차로 회전 구간이 있으면 시작하지 않는다
    lead_length_m: float = 4.7          # 앞차 길이 — 크기를 모르므로 승용차로 본다
    return_gap_m: float = 8.0           # 앞차가 자차 뒤로 차 길이 + 이만큼 멀어지면 복귀
    lost_sec: float = 2.0               # 앞차를 이만큼 못 보면 그만두거나 복귀한다
    min_closing_mps: float = 1.0        # 추월 거리를 잴 때 속도차 하한 — 0 으로 나누지 않게
    # 앞차(앞범퍼 → 앞차 중심)가 이만큼 안으로 붙어야 느린 시간을 센다 — 0 이면 look_ahead_m 안 어디서든. 멀리서 바로
    # 나가면 옆 차로에서 오래 나란히 달려 추월이 굼떠 보였다(2026-09-25 사용자 — 바짝 붙어 따라가다 추월).
    start_gap_m: float = 0.0
    # 앞차가 안 보이거나 속도를 모르는 틱(새 트랙 번호)은 이만큼까지 느린 시간을 끊지 않는다. 인지 트랙 번호가 1~4 초마다
    # 바뀌어 새 번호는 속도 없이 온다 — 그때마다 처음부터 세니 바짝 따라붙은 채 영영 나가지 않았다(2026-09-25).
    # 앞차가 **실제로 빨라지면**(속도를 알고 속도차가 모자라면) 그대로 곧바로 끊는다.
    slow_grace_sec: float = 1.0
    # 추월에 쓸 방향. 기본은 왼쪽 하나(법규)지만, **추적 중에는 오른쪽도 본다** — 의심 차량이 도망가는데
    # 중간 차를 못 지나치면 추적이 끝난다. KIAPI 코스는 왼쪽 차선 변경 구간이 **0곳** · 오른쪽 5곳 2582 m 라
    # 왼쪽만 보면 추월이 영영 걸리지 않는다(2026-09-23 실측 '추월 보류 — 왼쪽 차선 변경 구간이 없다').
    # 부르는 쪽이 추적 중일 때 chase_sides 를 넘긴다.
    sides: tuple = ('left',)
    chase_sides: tuple = ('left', 'right')


def find_lead(tracks, frame, hint, lane_center, cfg, front_m):
    """지금 차로 앞 가장 가까운 트랙 → Lead. 없으면 None. lane_center(rel) — 그 자리 차로 중심 옆 거리(m)."""
    best = None
    for t in tracks:
        p = frame.project(t.x, t.y, hint, back_m=5.0, ahead_m=front_m + cfg.look_ahead_m)
        if p is None:
            continue
        rel, lateral, (hx, hy) = p
        if rel <= front_m or abs(lateral - lane_center(rel)) > cfg.band_m:
            continue
        lead = Lead(t, rel, rel - front_m, t.vx * hx + t.vy * hy)
        if best is None or lead.gap < best.gap:
            best = lead
    return best


def passing_distance(gap, v_desired, v_lead, offset_m, profile, lane_cfg, cfg, length_m):
    """추월에 드는 경로 거리(m) — 방향지시등 · 옮김 · 앞지르기 · 복귀 방향지시등 · 복귀 · 여유.

    앞지르기는 앞차와의 간격 + 두 차 길이 + return_gap 을 속도차로 줄이는 시간 동안 목표 속도로 달린 거리로 잰다.
    """
    closing = max(v_desired - v_lead, cfg.min_closing_mps)
    catch_up = (gap + length_m + cfg.lead_length_m + cfg.return_gap_m) / closing
    lead = min(lane_cfg.lead_m, v_desired * lane_cfg.lead_sec)
    shift = shift_length(v_desired, offset_m, profile)
    return 2.0 * (lead + shift) + v_desired * catch_up + lane_cfg.end_margin_m


class Overtake:

    def __init__(self, cfg=None):
        self.cfg = cfg or OvertakeConfig()
        self.state = IDLE
        self.slow_since = None          # 앞차가 느린 상태가 시작된 시각
        self.slow_seen = None           # 마지막으로 느렸던 틱 — 잡음 유예(slow_grace_sec)를 잰다
        self.lead_id = None             # 추월하는 앞차 번호
        self.lead_seen = None           # 그 앞차를 마지막으로 본 시각
        self.hold_reason = None         # 조건은 찼는데 시작하지 않은 이유 — 바뀔 때만 로그
        self.events = collections.deque(maxlen=50)

    def update(self, now, s, v_desired, lead, lane, profile, observe=False, target_id=0, chasing=False,
               hazard_ahead_m=None, length_m=4.667):
        """이번 틱 LaneChange 에 넘길 요청('left' · 'return' · 'cancel') 또는 None.

        lead — 지금 차로 앞차(find_lead) 또는 추월 중이면 번호로 다시 찾은 앞차. lane — LaneChange.
        hazard_ahead_m — 앞 신호 정지선 · 교차로 회전 구간까지 거리(없으면 None).
        """
        if lead is not None and (self.lead_id is None or lead.track.id == self.lead_id):
            self.lead_seen = now
        if self.state == IDLE:
            return self._idle(now, s, v_desired, lead, lane, profile, observe, target_id, hazard_ahead_m,
                              length_m, chasing)
        lost = self.lead_seen is None or now - self.lead_seen > self.cfg.lost_sec
        if self.state == WAIT:
            if lane.state == LANE_IDLE:
                return self._finish(now, '차선 변경을 못 했다')
            if lane.state == LANE_SIGNAL:
                if lost or (lead is not None and v_desired - lead.speed < profile.overtake_speed_gap_mps / 2.0):
                    self._finish(now, '옮기기 전에 앞차가 빨라지거나 사라졌다')
                    return 'cancel'
                return None
            if lane.state in (LANE_SHIFT, LANE_KEEP):
                self._set(now, PASSING, '옆 차로로 옮겨 앞지른다')
            return None
        if self.state == PASSING:
            if lane.state == LANE_IDLE:
                return self._finish(now, '경로 차로로 돌아왔다')
            if lane.state != LANE_KEEP:
                return None
            if lead is not None and lead.rel <= -(length_m + self.cfg.return_gap_m):
                self._set(now, RETURNING, f'앞차 #{self.lead_id} 가 {-lead.rel:.0f} m 뒤 — 복귀')
                return 'return'
            if lost or (lead is not None and lead.speed >= v_desired):
                self._set(now, RETURNING, '앞차를 놓치거나 앞차가 빨라져 복귀')
                return 'return'
            return None
        if lane.state == LANE_IDLE:                      # RETURNING
            return self._finish(now, '끝')
        return None

    def _idle(self, now, s, v_desired, lead, lane, profile, observe, target_id, hazard_ahead_m, length_m,
              chasing=False):
        known = lead is not None and lead.track.velocity_known
        slow = (known and v_desired - lead.speed >= profile.overtake_speed_gap_mps
                and (self.cfg.start_gap_m <= 0.0 or lead.gap <= self.cfg.start_gap_m))
        if not slow:
            if not known and self.slow_since is not None and now - self.slow_seen <= self.cfg.slow_grace_sec:
                return None                     # 잡음 — 세던 시간을 들고 기다린다
            self.slow_since = None
            self._hold(now, None)
            return None
        self.slow_since = self.slow_since if self.slow_since is not None else now
        self.slow_seen = now
        if now - self.slow_since < profile.overtake_hold_sec or lane.state != LANE_IDLE:
            return None
        if observe and target_id and lead.track.id == target_id:
            return self._hold(now, '추적 대상은 추월하지 않는다(SAFE-03)')
        if hazard_ahead_m is not None and hazard_ahead_m < self.cfg.no_start_m:
            return self._hold(now, f'앞 {hazard_ahead_m:.0f} m 에 정지선 · 교차로 · 급곡선')
        # 방향을 차례로 본다 — 기본은 왼쪽 하나, 추적 중에는 왼쪽이 안 되면 오른쪽도(설정 주석).
        sides = self.cfg.chase_sides if chasing else self.cfg.sides
        short = None
        for side in sides:
            span, ahead = lane.find_span(s, side)
            if span is None:
                continue
            x = lane.span_position(span, s)             # 순환 경로 — 이음매에 걸친 구간은 start 가 음수다
            need = passing_distance(lead.gap, v_desired, lead.speed,
                                    abs(span.offset_at(max(x, span.start)) or 3.5),
                                    profile, lane.cfg, self.cfg, length_m) + ahead
            room = span.end - x
            if need > room:
                short = short or f'추월 거리 부족 — 필요 {need:.0f} m > 구간 {room:.0f} m'
                continue
            self.lead_id, self.lead_seen = lead.track.id, now
            where = '왼쪽' if side == 'left' else '오른쪽'
            self._set(now, WAIT, f'앞차 #{lead.track.id} {lead.speed:.1f} m/s (목표 {v_desired:.1f}) — '
                                 f'{where}으로 추월 요청')
            return side
        return self._hold(now, short or f'{" · ".join(sides)} 차선 변경 구간이 없다')

    def _hold(self, now, reason):
        if reason != self.hold_reason:
            self.hold_reason = reason
            if reason:
                self.events.append((now, f'보류 — {reason}'))
        return None

    def _set(self, now, state, text):
        self.state = state
        self.events.append((now, text))

    def _finish(self, now, text):
        self._set(now, IDLE, text)
        self.slow_since = self.lead_id = self.lead_seen = None
        return None
