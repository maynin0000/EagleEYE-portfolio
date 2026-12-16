"""차선 변경 기동 — 요청 → 방향지시등 · 옆 차로 확인 → 옮김 → 옆 차로 유지 → 복귀. ROS 없이 돈다(S15P21A205-129).

제어 노드가 매 틱 update 를 부르고, 돌려받은 옆 거리 함수로 경로를 옆으로 민다(Driver.execute lateral_offset). 요청은 시험용
ROS 토픽(control_node)과 추월 · 회피 기동(130 · 131)이 낸다. 옆 차로 점유는 인지 트랙으로만 본다(lane_occupancy).

  상태            하는 일                                               다음
  SIGNAL          구간 시작 lead_m 앞부터 방향지시등. 구간 안에서       옆 차로가 비었다 → SHIFT
                  lead_m 또는 lead_sec 켠 뒤 옆 차로가 비기를 기다린다  구간이 모자라다 · 시간 초과 · 취소 → IDLE
  SHIFT           코사인 램프로 옆 차로로 옮긴다                        다 옮김 → KEEP · 목표 차로 점유 → RETURN(되돌림)
  KEEP            옆 차로 중심을 따라간다                               복귀 요청 · 구간 끝이 다가옴 → RETURN_SIGNAL
  RETURN_SIGNAL   경로 쪽 방향지시등 · 경로 차로가 비기를 기다린다      비었다 → RETURN. 구간 끝이 다가오면 구간 안에 선다
  RETURN          경로 차로로 옮긴다                                    다 옮김 → IDLE · 경로 차로 점유 → SHIFT(되돌림)

되돌림은 옮긴 정도가 COMMIT(절반)을 넘기 전에만 한다 — 넘었으면 끝까지 가는 쪽이 짧다. 되돌리는 램프는 점유를 다시 보지
않는다(방금 있던 차로다). 판단 상태가 OBSERVE 이상이면 시작하는 차로 변경(가기 · 복귀)을 세고 1회를 넘는 요청은 거절한다
(SAFE-06) — 구간 끝 강제 복귀는 예외다.
"""

import collections
import dataclasses
import math

from eagleeye_common import turn_signal
from eagleeye_common.lane_spans import SIDE_NAMES

from .lane_occupancy import OccupancyConfig, blockers, describe
from .lane_shift import MIN_SHIFT_M, Ramp, in_span_frame, lateral_offset, shift_length

IDLE, SIGNAL, SHIFT, KEEP, RETURN_SIGNAL, RETURN = 'IDLE', 'SIGNAL', 'SHIFT', 'KEEP', 'RETURN_SIGNAL', 'RETURN'
STATE_NAMES = {IDLE: '경로 차로', SIGNAL: '지시등 · 옆 차로 확인', SHIFT: '옮기는 중', KEEP: '옆 차로',
               RETURN_SIGNAL: '복귀 지시등 · 경로 차로 확인', RETURN: '복귀 중'}
REQUESTS = ('left', 'right', 'return', 'cancel')
SIDE_SIGNAL = {'left': turn_signal.LEFT, 'right': turn_signal.RIGHT}
OPPOSITE = {'left': 'right', 'right': 'left'}
COMMIT = 0.5
# 추적 중 대상을 따라 옮길 때의 방향지시등 시간(s). 평소 lead_m · lead_sec 를 다 채우면 대상은 이미
# 다음 차로로 가 있다(2026-09-25 KIAPI 실측 — 대상이 돌아온 뒤에야 옮겨 반대로 간 것처럼 보였다).
# 0.8 에서 0.4 로(2026-09-26) — 6 s 마다 칼치기하는 대상을 따라가려면 알아챈 뒤 곧바로 꺾어야 한다.
URGENT_LEAD_SEC = 0.4

# offset — 자차 앞 거리(m) → 옆 거리(m, 왼쪽 +). signal — 실을 방향지시 번호(None 이면 경로 구간에 맡긴다).
# speed_cap — 목표 속도 상한(m/s) 또는 None.
LaneCommand = collections.namedtuple('LaneCommand', 'offset signal speed_cap state')
IDLE_COMMAND = LaneCommand(None, None, None, IDLE)


@dataclasses.dataclass(frozen=True)
class LaneChangeConfig:
    approach_m: float = 150.0           # 요청 때 이만큼 앞에서 시작하는 구간까지는 기다린다
    lead_m: float = 30.0                # 옮기기 전 방향지시등 거리(도로교통법 시행령 30 m)
    lead_sec: float = 5.0               # 또는 이 시간 — 서 있거나 6 m/s 아래로 느리면 시간이 먼저 찬다
    keep_min_m: float = 10.0            # 옆 차로에 최소 이만큼 머물 자리가 있어야 시작한다
    end_margin_m: float = 2.0           # 복귀를 마치는 곳과 구간 끝 사이 여유
    signal_timeout_sec: float = 20.0    # 구간 안에서 이만큼 기다려도 옆 차로가 비지 않으면 포기
    stop_decel: float = 2.0             # 복귀가 막혀 구간 안에 설 때 감속도 (m/s²)


class LaneChange:

    def __init__(self, spans, length, closed, cfg=None, occupancy=None):
        self.spans = list(spans)
        self.length = float(length)
        self.closed = bool(closed)
        self.cfg = cfg or LaneChangeConfig()
        self.occupancy = occupancy or OccupancyConfig()
        self.events = collections.deque(maxlen=50)      # (시각, 문장) — 노드 상태 줄 스레드가 찍는다
        self.pending = None
        self.pending_urgent = False
        self.observe_changes = 0                        # SAFE-06 — OBSERVE 이상에서 시작한 차로 변경 수
        self.blocked = []
        self._blocked_text = None
        self._idle()

    def _idle(self):
        self.state, self.side, self.span, self.ramp = IDLE, None, None, Ramp.hold(0.0)
        self.signal_since = None                        # (시각, 구간 좌표) — 방향지시등을 켠 때
        self.urgent = False                             # 대상을 따라 옮기는 중 — 방향지시등을 짧게
        self.forced = False                             # 구간 끝 강제 복귀
        self.cap_released = False                       # 이 구간에서 묶기를 이미 포기했다
        self.aborted = False                            # 지금 램프가 되돌림인가

    # ── 요청 ────────────────────────────────────────────────
    def request(self, kind, urgent=False):
        """'left' · 'right' · 'return' · 'cancel'. 다음 update 에서 처리한다. 모르는 요청이면 False.

        urgent — 추적 대상을 따라 옮길 때. 방향지시등을 URGENT_LEAD_SEC 만 켜고 옮긴다.
        """
        if kind not in REQUESTS:
            return False
        self.pending, self.pending_urgent = kind, bool(urgent)
        return True

    def reset(self, now, reason):
        """즉시 경로 차로로 — 판단 ABORT 처럼 차가 서는 경우에 쓴다."""
        if self.state != IDLE:
            self._event(now, f'중단 — {reason}')
        self._idle()

    def _on_request(self, now, s, kind, observe):
        if kind in SIDE_SIGNAL:
            if self.state != IDLE:
                return self._event(now, f'요청 {kind} 무시 — 지금 {STATE_NAMES[self.state]}')
            if observe and self.observe_changes >= 1:
                return self._event(now, f'요청 {kind} 거절 — SAFE-06 (OBSERVE 이상에서 차로 변경 1회)')
            span, ahead = self._find_span(s, kind)
            if span is None:
                return self._event(now, f'요청 {kind} 거절 — {self.cfg.approach_m:.0f} m 안에 '
                                        f'{SIDE_NAMES[kind]} 차선 변경 구간이 없다')
            self.state, self.side, self.span = SIGNAL, kind, span
            return self._event(now, f'요청 {kind} — 구간 {span.start:.0f}~{span.end:.0f} m'
                                    f"{f' ({ahead:.0f} m 앞)' if ahead > 0.0 else ''}")
        if kind == 'return' and self.state == KEEP:
            if observe and self.observe_changes >= 1:
                return self._event(now, '복귀 요청 거절 — SAFE-06 (OBSERVE 이상에서 차로 변경 1회)')
            self.state, self.signal_since = RETURN_SIGNAL, None
            return self._event(now, '복귀 요청 — 경로 차로 확인')
        if self.state == SIGNAL:
            self._event(now, f'요청 {kind} — 옮기기 전이라 그만둔다')
            return self._idle()
        if self.state == SHIFT and not self.aborted:
            x = in_span_frame(self.span, s, self.length, self.closed)
            return self._begin(now, x, None, 0.0, None, count=False, text=f'요청 {kind} — 되돌린다')
        if kind == 'cancel' and self.state == RETURN_SIGNAL and not self.forced:
            self.state = KEEP
            return self._event(now, '복귀 취소 — 옆 차로 유지')
        return self._event(now, f'요청 {kind} 무시 — 지금 {STATE_NAMES[self.state]}')

    def find_span(self, s, side):
        """(구간, 시작까지 남은 거리) — 추월 · 회피가 요청 전에 본다. 없으면 (None, None)."""
        return self._find_span(s, side)

    def span_position(self, span, s):
        """경로 위 거리 s 를 그 구간 좌표로 — 순환 경로에서 이음매에 걸친 구간은 start 가 음수다."""
        return in_span_frame(span, s, self.length, self.closed)

    def _find_span(self, s, side):
        """(구간, 시작까지 남은 거리). 지금 선 구간이면 0, 앞 approach_m 안에서 시작하는 가장 가까운 구간."""
        best = (None, None)
        for span in self.spans:
            if span.side != side:
                continue
            x = in_span_frame(span, s, self.length, self.closed)
            ahead = max(0.0, span.start - x)
            if x <= span.end and ahead <= self.cfg.approach_m and (best[1] is None or ahead < best[1]):
                best = (span, ahead)
        return best

    # ── 매 틱 ───────────────────────────────────────────────
    def update(self, now, s, v, tracks, frame, hint, profile, observe=False):
        """이번 틱 LaneCommand. s — 경로 위 거리(path_hint × 간격), v — 자차 속력, tracks — lane_occupancy.Track 목록."""
        if not observe:
            self.observe_changes = 0
        kind, self.pending = self.pending, None
        urgent, self.pending_urgent = self.pending_urgent, False
        if kind is not None:
            self._on_request(now, s, kind, observe)
            if self.state != IDLE:
                self.urgent = urgent
        if self.state == IDLE:
            return IDLE_COMMAND
        x = in_span_frame(self.span, s, self.length, self.closed)
        self._ctx = (now, x, max(0.0, float(v)), tracks, frame, hint, profile, observe)
        cap = {SIGNAL: self._step_signal, SHIFT: self._step_shift, KEEP: self._step_keep,
               RETURN_SIGNAL: self._step_return_signal, RETURN: self._step_return}[self.state]()
        if self.state == IDLE:
            return IDLE_COMMAND
        span, ramp = self.span, self.ramp
        return LaneCommand(lambda ahead: lateral_offset(span, ramp, x + ahead), self._signal(), cap, self.state)

    def _step_signal(self):
        now, x, v, _, _, _, profile, observe = self._ctx
        cfg, span = self.cfg, self.span
        if x < span.start - cfg.lead_m:
            return None                                 # 아직 멀다 — 지시등도 켜지 않는다
        if self.signal_since is None:
            self.signal_since = (now, x)
        need = (shift_length(v, self._center(x), profile) + cfg.keep_min_m + self._lead_distance(v)
                + shift_length(v, self._center(span.end), profile) + cfg.end_margin_m)
        if span.end - max(x, span.start) < need:
            return self._give_up(f'구간이 모자란다 — 남은 {span.end - max(x, span.start):.0f} m < 필요 {need:.0f} m')
        if x >= span.start and now - self.signal_since[0] > cfg.signal_timeout_sec:
            return self._give_up(f'{cfg.signal_timeout_sec:.0f} s 동안 옆 차로가 비지 않았다')
        if x < span.start or not self._lead_done(now, x):
            return None
        if self._blockers(lambda rel: self._center(x + rel)):
            return None
        return self._begin(now, x, v, 1.0, profile, count=observe, text=f'{SIDE_NAMES[self.side]} 차로로 옮긴다')

    def _step_shift(self):
        now, x, v, _, _, _, profile, _ = self._ctx
        # 복귀하다 옆 차로로 되돌리는 중이면 구간 안에 서도록 묶는다 — 곧 다시 복귀를 기다린다.
        cap = self._stop_cap(x) if self.aborted else None
        if self.ramp.done(x):
            self.state, self.signal_since, self.aborted = KEEP, None, False
            self._event(now, f'{SIDE_NAMES[self.side]} 차로에 들어왔다 — 옆 {self._center(x):+.1f} m')
            return cap
        if not self.aborted and self.ramp.at(x) < COMMIT:
            found = self._blockers(lambda rel: self._center(x + rel))
            if found:
                self._begin(now, x, v, 0.0, profile, count=False, text=f'옮기다 되돌린다 — {describe(found[0])}')
        return cap

    def _step_keep(self):
        now, x, v, _, _, _, profile, _ = self._ctx
        if self._near_end(x, v, profile):
            self.state, self.signal_since, self.forced = RETURN_SIGNAL, None, True
            self._event(now, f'구간 끝 {self.span.end - x:.0f} m 앞 — 경로 차로로 돌아간다')
        return None

    def _step_return_signal(self):
        now, x, v, _, _, _, profile, observe = self._ctx
        # **한 번 포기한 묶기는 다시 세우지 않는다.** 여기서 매 틱 다시 세우면 `_stop_cap`
        # 이 매 틱 그것을 풀며 같은 줄을 20 Hz 로 찍는다(2026-09-25 실측 47 줄).
        self.forced = self.forced or (not self.cap_released and self._near_end(x, v, profile))
        if self.signal_since is None:
            self.signal_since = (now, x)
        cap = self._stop_cap(x)
        if not self._lead_done(now, x) or self._blockers(lambda rel: 0.0):
            return cap
        self._begin(now, x, v, 0.0, profile, count=observe and not self.forced, text='경로 차로로 돌아간다')
        return cap

    def _step_return(self):
        now, x, v, _, _, _, profile, _ = self._ctx
        if self.ramp.done(x):
            self._event(now, '경로 차로로 돌아왔다')
            self._idle()
            return None
        if not self.aborted and self.ramp.at(x) > COMMIT:
            found = self._blockers(lambda rel: 0.0)
            if found:
                self._begin(now, x, v, 1.0, profile, count=False, text=f'복귀하다 되돌린다 — {describe(found[0])}')
        return None                                     # 복귀 램프 중에는 묶지 않는다 — 끝 가까이서 0 이 되어 복귀 전에 선다

    # ── 도움 ────────────────────────────────────────────────
    def _begin(self, now, x, v, target, profile, count, text):
        """지금 옮긴 정도에서 target(1 옆 차로 · 0 경로 차로)으로 가는 램프를 건다. 되돌림이면 v · profile 이 None 일 수 있다."""
        a = self.ramp.at(x)
        ctx_v, ctx_profile = self._ctx[2], self._ctx[6]
        length = shift_length(ctx_v if v is None else v, abs(target - a) * self._center(x),
                              ctx_profile if profile is None else profile)
        self.aborted = text.startswith(('옮기다', '복귀하다', '요청'))
        self.ramp = Ramp(x, a, x + length, target)
        self.state = SHIFT if target > a else RETURN
        if count:
            self.observe_changes += 1
        self._event(now, f'{text} — {length:.0f} m')
        return None

    def _center(self, x):
        span = self.span
        return span.offset_at(min(max(x, span.start), span.end))

    def _lead_done(self, now, x):
        at, from_x = self.signal_since
        if self.urgent:
            return now - at >= URGENT_LEAD_SEC
        return x - from_x >= self.cfg.lead_m or now - at >= self.cfg.lead_sec

    def _lead_distance(self, v):
        """방향지시등을 켜고 옮기기 시작할 때까지 달리는 거리 — lead_m 과 lead_sec 가운데 먼저 차는 쪽."""
        if self.urgent:
            return v * URGENT_LEAD_SEC
        return min(self.cfg.lead_m, v * self.cfg.lead_sec)

    def _near_end(self, x, v, profile):
        return x >= self.span.end - (shift_length(v, self._center(x), profile) + self._lead_distance(v)
                                     + self.cfg.end_margin_m)

    def _stop_cap(self, x):
        """강제 복귀 중이면 구간 안에서 복귀를 마칠 수 있는 자리(끝 − 최소 옮김 길이 − 여유)에 서도록 속도를 묶는다.

        **자리가 이미 지났으면 묶기를 포기한다.** 전에는 그때 0 을 냈는데, 그러면 차가 서고 —
        서면 경로 위 거리 x 가 안 늘어나고 — x 가 안 늘면 `room` 이 영원히 음수이고 램프도
        `done(x)` 이 되지 않는다. **스스로 못 빠져나오는 교착**이다(2026-09-24 KIAPI 실측 —
        앞차 뒤에 선 뒤 순찰로 돌아왔는데도 `차선 옮기는 중 · 추월 복귀 중 · brk 1.00` 으로
        56 초 넘게 멈춰 있었다).

        구간 안에 서겠다는 목표는 그 시점에 이미 실패한 것이라 0 을 유지해도 얻는 게 없다.
        구간을 조금 넘더라도 옮김을 마치는 편이 낫다 — 서 있는 차가 차선 위에 걸쳐 있는 것이
        더 위험하다.
        """
        if not self.forced:
            return None
        room = self.span.end - MIN_SHIFT_M - self.cfg.end_margin_m - x
        if room > 0.0:
            return math.sqrt(2.0 * self.cfg.stop_decel * room)
        self.forced, self.cap_released = False, True
        self._event(self._ctx[0], f'구간 안에 설 자리가 없다 — 묶기를 풀고 옮김을 마친다 '
                                  f'(끝 {self.span.end:.0f} m · 지금 {x:.0f} m)')
        return None

    def _blockers(self, lane_center):
        now, x, v, tracks, frame, hint, profile, _ = self._ctx
        found = blockers(tracks, frame, hint, v, lane_center, profile, self.occupancy)
        self.blocked = found
        text = describe(found[0]) if found else None
        if text != self._blocked_text:
            self._blocked_text = text
            self._event(now, f'막힘 — {text}' if text else '막힘 풀림')
        return found

    def _signal(self):
        if self.state in (SIGNAL,) and self.signal_since is None:
            return None
        if self.state in (SIGNAL, SHIFT):
            return SIDE_SIGNAL[self.side]
        if self.state in (RETURN_SIGNAL, RETURN):
            return SIDE_SIGNAL[OPPOSITE[self.side]]
        return None

    def _give_up(self, reason):
        self._event(self._ctx[0], f'포기 — {reason}')
        self._idle()
        return None

    def _event(self, now, text):
        self.events.append((now, text))
