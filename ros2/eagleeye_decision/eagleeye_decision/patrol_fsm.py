"""순찰 상태 머신 — ROS 없이 돈다. decision_node 가 틱마다 관측을 모아 step 을 부른다.

명세 §3.7-(1) 의 일곱 상태를 구현한다(S15P21A205-90 · 99 · 102 · 103).

  전이                               조건
  PATROL → OBSERVE                   따라갈 수 있는 트랙(경로 앞 추종 범위)의 위험도 ≥ 25 — 그 트랙이 대상
  OBSERVE → REPORT                   위험도 ≥ 65 · 관찰 ≥ 10 s · 서로 다른 근거 ≥ 2종
  OBSERVE → PATROL                   관찰 ≥ 40 s · 위험도 < 25
  PATROL · OBSERVE · REPORT → REPORT  시연 힌트(force_report · demo_hint.py) — 관찰 문턱을 건너뛴다. 시연에서만 켠다
                                     hint_only 면 PATROL → OBSERVE 가 닫혀 이 길만 남는다
  REPORT → TRACKING                  tracking.start 'auto' 면 REPORT 뒤 auto_after_sec · 'command' 면 start_command 명령
  REPORT → OBSERVE                   SAFE-07 — 'command' 에서 response_timeout_sec 넘게 명령이 없으면 하향
  OBSERVE · REPORT → PATROL          관제 end_command(기각) — 그 번호는 cooldown_sec 다시 보지 않는다
  TRACKING → HANDOVER                관제 end_command — 백엔드는 인계 버튼 · 기각 모두 RETURN_TO_PATROL 로 내린다
  HANDOVER → RETURN → PATROL         handover_sec 뒤 경로 복귀 · 합류 2 s
  OBSERVE · REPORT · TRACKING → PATROL   SAFE-06 대상이 관찰 뒤 차로를 1회 넘게 바꿈 — 추종 포기(cooldown)
  OBSERVE · REPORT · TRACKING → ABORT    안전 한계(geofence · 경로 이탈 · 과속) · SAFE-02 갭 · 차두시간이 모드 문턱
                                     아래로 3 s(순찰 8 m · 0.8 s · 추적 2 m · 0.2 s)
  OBSERVE · REPORT · TRACKING → PATROL   SAFE-05 대상을 5 s 넘게 못 따라감 — **세우지 않고 순찰로**(2026-09-23,
                                     명세는 ABORT). 세우면 다시 따라갈 수 없어 소실 · 정지가 되풀이된다
  PATROL → ABORT                     geofence · 경로 이탈 · 과속
  ABORT → RETURN → PATROL            선 채로 3 s → 합류 2 s
  어느 상태 → HOLD                    관제 STOP_PATROLLING — 대상을 놓고 START_PATROL 까지 선다. ABORT 는 풀지 않는다
  복귀를 시작할 수 없음(너무 멀다) · 복귀 시간 초과 · 시도 초과 → ABORT 에서 풀지 않는다

**추적 시작 트리거는 파라미터다**(TrackingRules). 백엔드는 출동 결정을 차량에 내리지 않고 차량이 스스로 TRACKING 을 알린다
(AUTO_TRACKING). 백엔드가 아직 나오지 않아 기본은 'auto' 로 두고, 트리거가 정해지면 파라미터만 바꾼다(2026-09-15 결정).

**상태와 모드는 다른 축이다.** 상태(PatrolState.state)는 순찰 임무가 어디까지 왔는지,
모드(FollowTarget.mode)는 차가 지금 어떻게 움직여야 하는지다. OBSERVE · REPORT · TRACKING · HANDOVER 는 FOLLOW(대상 번호),
RETURN 은 RETURN, ABORT 는 HOLD 다(2026-09-15 결정). 경로가 아직 없거나 인지 pose 가 끊기면 어느 상태에서나 HOLD 를 낸다.

**ABORT 는 멈춤이다.** 모드 HOLD 로 세우고, 선 채로 abort_hold_sec 이 지나면 RETURN 으로 경로에 다시
붙는다(명세 ABORT → RETURN). 복귀를 시작할 수 없거나 끝내지 못하면 ABORT 에서 풀지 않는다 — 사람이 차를
경로 위에 두고 판단 노드를 다시 띄운다.

**RETURN 동안에는 경로 이탈 · geofence 를 보지 않는다.** 일부러 경로 밖에서 돌아오는 중이라 그대로 보면
곧바로 다시 ABORT 한다. 대신 과속 · 시간 초과 · 복귀를 시작할 때보다 max_away_m 넘게 멀어짐을 본다.

**SAFE-02 는 자차가 safe_min_speed_mps(3 m/s) 보다 느리면 세지 않는다** — 신호 대기 · 정체에서 앞차 뒤에 서는 것은
위반이 아니다(명세에 없어 정함).
"""

import enum
import math
from dataclasses import dataclass
from typing import Optional

START_PATROL = 'START_PATROL'
STOP_PATROLLING = 'STOP_PATROLLING'
# 관제가 세운 차의 hold_reason. **관제 연동이 이 글자로 정지를 확인한다**(eagleeye_comm payload.HOLD_STOPPED 와 같아야 한다).
HOLD_STOPPED = '관제 순찰 정지'


class State(enum.IntEnum):
    """PatrolState.state — 명세 §3.7-(1) 상태 코드."""

    PATROL = 0
    OBSERVE = 1
    REPORT = 2
    TRACKING = 3
    HANDOVER = 4
    RETURN = 5
    ABORT = 6


class Mode(enum.IntEnum):
    """FollowTarget.mode — 차량 거동."""

    PATROL = 0
    FOLLOW = 1
    HOLD = 2
    RETURN = 3


# 대상을 따라가는 상태
FOLLOWING = (State.OBSERVE, State.REPORT, State.TRACKING, State.HANDOVER)


@dataclass(frozen=True)
class Limits:
    """ABORT 한계. 명세 §3.11 안전 규칙처럼 다른 판단보다 먼저 본다."""

    path_offset_m: float = 6.0      # 경로 중심선에서 이만큼 넘게 벗어나면
    speed_mps: float = 30.0         # 이 속력을 넘으면 — 어느 상태에서나
    geofence_m: float = 500.0       # SAFE-04 — 순찰 경로에서 이만큼 넘게 벗어나면
    # **차로 위에 있으면 이만큼 더 봐준다.** 차선 변경 · 추월 중에는 자차가 옆 차로에 있으므로
    # 경로 중심선에서 차로 폭만큼 떨어져 있는 것이 정상이다. 그걸 「경로 이탈」로 읽으면 기동
    # 도중에 차를 세운다 — 2026-09-25 KIAPI 실측에서 추월 중 `경로 이탈 6.06 m > 6.00 m` 로
    # ABORT 가 났다. 제어는 차선 오프셋을 알리지 않으므로(토픽이 없다) 판단이 **자기 차로
    # 색인으로** 「도로를 벗어난 것인지 옆 차로인지」를 가른다. 도로 밖으로 나가면 차로 후보가
    # 없어 이 여유가 붙지 않고 그대로 ABORT 다.
    on_lane_extra_m: float = 3.5    # 차로 폭 한 칸


@dataclass(frozen=True)
class ReturnRules:
    """ABORT 뒤 경로 복귀(RETURN). 명세에 수치가 없어 정한 값이다."""

    abort_hold_sec: float = 3.0     # ABORT 뒤 선 채로 이만큼 지나면 RETURN
    stop_speed_mps: float = 0.3     # 이보다 느리면 섰다고 본다
    max_offset_m: float = 30.0      # 복귀를 시작할 수 있는 최대 이탈 — 넘으면 ABORT 유지
    max_away_m: float = 10.0        # 복귀 중 시작 때 이탈보다 이만큼 더 멀어지면 ABORT
    # 합류 — 중심선까지 이만큼 안이고. **0.5 m 는 합류를 영영 못 하게 만든다** —
    # 2026-09-21 KIAPI 실측에서 이탈 0.95 m 로 90 s 를 버티다 ABORT 로 멈춰 섰다.
    # 복귀는 3 m/s 로 기어가므로 조향이 정상 주행만큼 붙지 않는다(정상 PATROL 이탈은
    # 0.1~0.3 m). 차로 반폭이 1.75 m 라 1.0 m 도 차로 안이고, 못 붙었을 때 대가가
    # '차가 선 채로 사람을 기다린다' 라서 이쪽으로 여유를 준다.
    merge_offset_m: float = 1.0
    merge_heading_deg: float = 15.0  # 진행 방향 차이가 이만큼 안인 채로
    merge_hold_sec: float = 2.0     # 이만큼 이어지면 PATROL
    timeout_sec: float = 90.0       # 이 안에 합류 못 하면 ABORT 유지 — 백엔드 RETURN 명령 만료와 같다
    max_attempts: int = 3           # 복귀를 이만큼 시도해도 합류 못 하면 ABORT 유지


@dataclass(frozen=True)
class ObserveRules:
    """OBSERVE · REPORT 전이(명세 §3.7-(1))와 대상을 따라가는 동안의 안전 규칙(§3.11)."""

    observe_risk: float = 25.0          # PATROL → OBSERVE
    report_risk: float = 65.0           # OBSERVE → REPORT — 위험도가 이 이상이고
    report_after_sec: float = 10.0      #   관찰이 이만큼 지났고
    report_codes: int = 2               #   서로 다른 근거가 이만큼이면
    release_after_sec: float = 40.0     # OBSERVE → PATROL — 관찰이 이만큼 지났고 위험도가 observe_risk 아래면
    lost_sec: float = 5.0               # SAFE-05 — 대상을 이만큼 넘게 못 따라가면 ABORT
    max_lane_changes: int = 1           # SAFE-06 — 대상이 관찰 뒤 차로를 이만큼 넘게 바꾸면 추종 포기
    cooldown_sec: float = 60.0          # 추종을 포기 · 기각한 번호는 이만큼 다시 관찰하지 않는다
    # SAFE-02 문턱 — **모드가 정한다**(2026-09-22). 제어 follow 와 같은 값이다.
    safe_gap_m: float = 8.0             # 순찰 — 갭이 이보다 짧거나
    safe_thw_sec: float = 0.8           #        차두시간이 이보다 짧은 채
    chase_safe_gap_m: float = 2.0       # 추적(TRACKING · HANDOVER)
    chase_safe_thw_sec: float = 0.2
    safe_violation_sec: float = 3.0     #           이만큼 이어지면 ABORT
    safe_min_speed_mps: float = 3.0     #           자차가 이보다 느리면 세지 않는다


@dataclass(frozen=True)
class TrackingRules:
    """REPORT 뒤 추적 · 인계(명세 §3.7-(1) · SAFE-07). 추적 시작 트리거는 백엔드가 정해지면 바꾼다(2026-09-15 결정)."""

    start: str = 'auto'                     # 'auto' — REPORT 뒤 auto_after_sec 에 TRACKING · 'command' — start_command 명령
    auto_after_sec: float = 0.0
    start_command: str = 'START_TRACKING'   # 백엔드에 아직 없는 명령 — 정해지면 이름만 바꾼다
    end_command: str = 'RETURN_TO_PATROL'   # 관제 기각 · 인계 완료(백엔드는 둘 다 이 명령)
    response_timeout_sec: float = 120.0     # SAFE-07 — 'command' 에서 이만큼 명령이 없으면 OBSERVE 로 하향
    handover_sec: float = 3.0               # HANDOVER 에 머무는 시간 — 그 뒤 RETURN


@dataclass(frozen=True)
class Suspect:
    """위험도 판단 근거 한 대 — 노드가 틱마다 만든다.

    PATROL 에서는 따라갈 수 있는 트랙 가운데 위험도가 가장 높은 것, 대상을 따라가는 상태에서는 대상(PatrolFsm.target)이다.
    risk — 최종 위험도(AI 결합 뒤). codes — 관측 창 안 서로 다른 근거 수. followable — 이번 틱에 보이고 경로 앞 추종 범위
    안이다. gap_m — 앞범퍼에서 경로를 따라 잰 갭(모르면 None). lane_changes — 그 트랙이 지금까지 차로를 바꾼 수.
    """

    track_id: int
    risk: float = 0.0
    codes: int = 0
    followable: bool = False
    gap_m: Optional[float] = None
    lane_changes: int = 0
    # 경로 방향 속도 (m/s). 마주 오는 차는 음수다. 앞차 모드가 **움직이는 차만** 고르는 데 쓴다
    # (S15P21A205-204) — 정지한 구조물을 앞차로 삼으면 그 앞에 서서 추적이 시작되지 않는다.
    along_speed: float = 0.0


@dataclass(frozen=True)
class Observation:
    """한 틱의 판단 근거.

    offset_m · speed_mps 가 None 이면 그 값을 모른다는 뜻이다(경로가 아직 없거나 인지 pose 가
    끊겼다). 모르는 값으로는 ABORT 하지 않고 HOLD 한다. heading_err_deg 는 경로 진행 방향과 자차
    yaw 의 차이 — 합류 판정에만 쓴다. now 는 단조 시각(s)이다. suspect 는 위 Suspect(없으면 None).
    command 는 이번 틱에 받은 관제 명령 종류(command_type, 없으면 '') — 노드가 사건 번호 · 대상 번호를 맞춰 넘긴다.
    """

    route_ready: bool
    offset_m: Optional[float] = None
    speed_mps: Optional[float] = None
    heading_err_deg: Optional[float] = None
    now: float = 0.0
    suspect: Optional[Suspect] = None
    command: str = ''
    # 자차가 **같은 방향 차로 위**에 있나(노드가 차로 색인으로 판정). 차선 변경 · 추월 중에
    # 경로 이탈 ABORT 를 잘못 내지 않으려고 쓴다 — Limits.on_lane_extra_m 참고.
    on_lane: bool = False


@dataclass(frozen=True)
class Decision:
    state: State
    mode: Mode
    abort_reason: str = ''          # ABORT 일 때만
    hold_reason: str = ''           # HOLD 를 낼 때만 — 로그용
    detail: str = ''                # 복귀 · 관찰 진행 — 로그용
    target_id: int = 0              # 대상을 따라가는 상태의 대상 — FollowTarget.target_id
    observe_elapsed: float = 0.0    # OBSERVE 에 들어간 뒤 흐른 시간 — OBSERVE 가 아니면 0 (PatrolState 주석)
    cause: str = ''                 # 'command' — 관제 명령으로 바뀐 전이(관제 사건을 닫기만 한다)


class PatrolFsm:

    def __init__(self, limits=None, rules=None, observe=None, tracking=None):
        self.limits = limits or Limits()
        self.rules = rules or ReturnRules()
        self.observe = observe or ObserveRules()
        self.tracking = tracking or TrackingRules()
        self.state = State.PATROL
        self.abort_reason = ''
        self.final = False              # 풀지 않는 ABORT
        self.attempts = 0               # 합류하지 못한 채 이어진 복귀 시도
        self.stopped = False            # 관제 STOP_PATROLLING — START_PATROL 까지 선다
        # 시연 힌트만 추적을 연다(demo_hint.exclusive). 켜면 룰 위험도로 관찰(OBSERVE)에 들어가지 않는다 — 관찰이 추적으로
        # 가는 유일한 자연 입구라, 힌트(force_report)가 아니면 REPORT · TRACKING 에 닿을 길이 없다.
        self.hint_only = False
        self.target = 0                 # 대상 트랙 번호
        self.lane_base = 0              # 관찰을 시작할 때 대상이 이미 바꾼 차로 수
        self.cooldown = {}              # 추종을 포기 · 기각한 번호 → 다시 관찰할 수 있는 시각
        self._stopped_since = None
        self._return_at = None
        self._return_start_offset = None
        self._merged_since = None
        self._observe_at = None
        self._report_at = None
        self._handover_at = None
        self._lost_at = None
        self._safe_since = None

    def step(self, obs):
        if obs.command == STOP_PATROLLING:
            return self._stop()
        if obs.command == START_PATROL:
            self.stopped = False
        if self.stopped:
            if self.state == State.ABORT:
                return Decision(State.ABORT, Mode.HOLD, abort_reason=self.abort_reason, hold_reason=HOLD_STOPPED)
            return Decision(self.state, Mode.HOLD, hold_reason=HOLD_STOPPED)
        if self.state == State.ABORT:
            return self._abort_step(obs)
        if self.state == State.RETURN:
            return self._return_step(obs)
        if self.state in FOLLOWING:
            return self._observe_step(obs)
        return self._patrol_step(obs)

    def retarget(self, number):
        """인지가 대상을 새 번호로 낸다 — 대상 번호만 바꾼다(관찰 시간 · 차로 변경 기준은 그대로)."""
        if self.target:
            self.target = int(number)

    def force_report(self, number, lane_changes=0, now=0.0, why=''):
        """시연 힌트(demo_hint) — 그 번호로 REPORT 에 바로 들어간다. (Decision, '') 또는 (None, 거절 이유).

        관찰 문턱(위험도 · 관찰 시간 · 근거 수)을 건너뛰는 **유일한 입구**다. REPORT 에 들어간 뒤는 평소와 같다 —
        tracking.start 'auto' 면 auto_after_sec 뒤 TRACKING, 안전 규칙(SAFE-02 · 05)도 그대로 본다.
        REPORT 를 거치는 까닭은 관제 사건(REPORT → UPDATE → HANDOVER)을 그대로 두기 위해서다.

          PATROL                    그 번호로 REPORT
          OBSERVE · REPORT          같은 대상이면 REPORT 로 올리고, 다른 대상이면 바꿔서 REPORT
          TRACKING · HANDOVER       거절 — 이미 누군가를 쫓고 있다
          ABORT · RETURN · 관제 정지  거절 — 안전 판정 · 관제가 먼저다
        """
        if self.stopped:
            return None, '관제 순찰 정지 중'
        if self.state in (State.ABORT, State.RETURN):
            return None, f'{self.state.name} 중'
        if self.state in (State.TRACKING, State.HANDOVER):
            return None, f'{self.state.name} 중 #{self.target}'
        number = int(number)
        if self.state not in FOLLOWING or self.target != number:
            self.lane_base = int(lane_changes)
        self.cooldown.pop(number, None)
        self.state, self.target = State.REPORT, number
        self._observe_at = self._report_at = now
        self._lost_at = self._safe_since = None
        return Decision(State.REPORT, Mode.FOLLOW, target_id=number, cause='hint',
                        detail=f'보고 #{number} — 시연 힌트{f" ({why})" if why else ""}'), ''

    def _limit_reason(self, obs):
        """안전 한계를 넘었으면 ABORT 이유, 아니면 ''. geofence 를 경로 이탈보다 먼저 본다."""
        lim = self.limits
        if obs.offset_m > lim.geofence_m:
            return f'geofence 이탈 {obs.offset_m:.1f} m > {lim.geofence_m:.1f} m'
        allowed = lim.path_offset_m + (lim.on_lane_extra_m if obs.on_lane else 0.0)
        if obs.offset_m > allowed:
            where = ' (차로 위 — 여유 %.1f m 포함)' % lim.on_lane_extra_m if obs.on_lane else ''
            return f'경로 이탈 {obs.offset_m:.2f} m > {allowed:.2f} m{where}'
        if obs.speed_mps > lim.speed_mps:
            return f'과속 {obs.speed_mps:.2f} m/s > {lim.speed_mps:.2f} m/s'
        return ''

    def _stop(self):
        """관제 STOP_PATROLLING — 대상을 놓고 선다. ABORT 는 풀지 않는다(안전 판정이 먼저다).

        **ABORT 중이어도 hold_reason 에 '관제 순찰 정지' 를 싣는다.** 관제 연동(comm)은 이 문구로 정지를 확인하는데
        (eagleeye_comm payload.HOLD_STOPPED), 예전에는 ABORT 이유만 실어 순찰 종료가 영영 확인되지 않았다 — 정지 중에는
        ABORT 복귀도 쉬므로 풀릴 길도 없었다(2026-09-27 상암 — 순찰 시작의 순간이동으로 '과속' ABORT 가 난 직후 종료를
        눌러 STOP_PATROLLING 네 번이 전부 STATE_NOT_CONFIRMED). 차는 어차피 서 있다. ABORT 이유는 그대로 남는다.
        """
        self.stopped = True
        if self.state == State.ABORT:
            return Decision(State.ABORT, Mode.HOLD, abort_reason=self.abort_reason, hold_reason=HOLD_STOPPED,
                            cause='command')
        was = self.target
        self._clear_target()
        self.state = State.PATROL
        return Decision(State.PATROL, Mode.HOLD, hold_reason=HOLD_STOPPED, cause='command',
                        detail=f'관제 순찰 정지 — 대상 #{was} 놓음' if was else '관제 순찰 정지')

    # ── PATROL ─────────────────────────────────────────────
    def _patrol_step(self, obs):
        if not obs.route_ready:
            return Decision(State.PATROL, Mode.HOLD, hold_reason='경로 없음')
        if obs.offset_m is None or obs.speed_mps is None:
            return Decision(State.PATROL, Mode.HOLD, hold_reason='인지 pose 끊김')
        reason = self._limit_reason(obs)
        if reason:
            return self._abort(reason)
        s = obs.suspect
        if self.hint_only:
            return Decision(State.PATROL, Mode.PATROL)
        if (s is not None and s.track_id and s.followable and s.risk >= self.observe.observe_risk
                and obs.now >= self.cooldown.get(s.track_id, -math.inf)):
            return self._observe_start(obs, s)
        return Decision(State.PATROL, Mode.PATROL)

    # ── OBSERVE · REPORT · TRACKING · HANDOVER ─────────────
    def _observe_start(self, obs, s):
        self.state, self.target, self.lane_base = State.OBSERVE, s.track_id, s.lane_changes
        self._observe_at, self._lost_at, self._safe_since = obs.now, None, None
        return Decision(State.OBSERVE, Mode.FOLLOW, target_id=self.target,
                        detail=f'관찰 시작 #{self.target} — 위험도 {s.risk:.1f} ≥ {self.observe.observe_risk:g}')

    def _observe_step(self, obs):
        o, t, state = self.observe, self.tracking, self.state
        elapsed = obs.now - self._observe_at
        shown = elapsed if state == State.OBSERVE else 0.0
        if not obs.route_ready or obs.offset_m is None or obs.speed_mps is None:
            why = '경로 없음' if not obs.route_ready else '인지 pose 끊김'
            return Decision(state, Mode.HOLD, hold_reason=why, target_id=self.target, observe_elapsed=shown)
        reason = self._limit_reason(obs)
        if reason:
            return self._abort(reason)
        if obs.command and obs.command == t.end_command:
            if state == State.TRACKING:
                self.state, self._handover_at = State.HANDOVER, obs.now
                return Decision(State.HANDOVER, Mode.FOLLOW, target_id=self.target, cause='command',
                                detail=f'인계 #{self.target} — 관제 {t.end_command}')
            if state in (State.OBSERVE, State.REPORT):
                return self._release(obs, f'관제 기각 #{self.target} — {t.end_command}', cooldown=True, cause='command')
        if state == State.HANDOVER:
            if obs.now - self._handover_at >= t.handover_sec:
                return self._start_return(obs, f'인계 완료 #{self.target} — {t.handover_sec:g} s 뒤 경로 복귀')
            return Decision(State.HANDOVER, Mode.FOLLOW, target_id=self.target,
                            detail=f'인계 #{self.target} {obs.now - self._handover_at:.1f} s')
        s = obs.suspect if obs.suspect is not None and obs.suspect.track_id == self.target else None
        if s is not None and s.followable:
            self._lost_at = None
        else:
            if self._lost_at is None:
                self._lost_at = obs.now
            if obs.now - self._lost_at > o.lost_sec:
                # **대상을 놓쳤다고 차를 세우지 않는다 — 순찰로 돌아간다**(2026-09-23). 명세는 ABORT 인데
                # ABORT 는 「선 채로 3 s → RETURN → 합류」라 자차가 멈춘다. 서면 다시 따라갈 수가 없어
                # `소실 → 정지 → ABORT → 복귀 → 다시 잡음 → 또 소실` 이 되풀이됐다(2026-09-23 KIAPI 실측 —
                # 한 주행에 11회, 그때마다 대상은 앞 15 m 에 그대로 보였다). 순찰을 이어 가면 그 차를 다시
                # 잡을 수 있다. cooldown 은 주지 않는다 — 같은 차를 곧바로 다시 보는 것이 목적이다.
                # 진짜 위험(geofence · 경로 이탈 · 과속 · SAFE-02)은 그대로 ABORT 로 세운다.
                return self._release(
                    obs, f'SAFE-05 대상 #{self.target} 소실 {obs.now - self._lost_at:.1f} s > {o.lost_sec:g} s '
                         f'— 순찰로 돌아간다', cause='SAFE-05')
        # **추적 중에는 차로 변경 수로 대상을 놓지 않는다**(2026-09-24 · 명세 이탈).
        # 명세 08 의 SAFE-06 은 관찰·추적을 가리지 않고 1회인데, 그러면 **차로를 두 번 바꾸며
        # 달아나는 차를 그 자리에서 놓는다** — 확정된 의심 차량을 끝까지 쫓는 것이 추적의 목적이라
        # 정반대다. 관찰(OBSERVE · REPORT)은 아직 확정 전이라 그대로 둔다 — 지나가는 차를 따라
        # 차로를 옮겨 다니면 순찰이 흐트러진다. ICD 97 의 이탈 표에 적는다.
        if (state not in (State.TRACKING, State.HANDOVER)
                and s is not None and s.lane_changes - self.lane_base > o.max_lane_changes):
            return self._release(obs, f'SAFE-06 대상 #{self.target} 차로 변경 {s.lane_changes - self.lane_base}회 > '
                                      f'{o.max_lane_changes}회 — 추종 포기', cooldown=True)
        reason = self._safe_gap(obs, s)
        if reason:
            return self._abort(reason)
        risk, codes = (s.risk, s.codes) if s is not None else (0.0, 0)
        if state == State.OBSERVE:
            if risk >= o.report_risk and elapsed >= o.report_after_sec and codes >= o.report_codes:
                self.state, self._report_at = State.REPORT, obs.now
                return Decision(State.REPORT, Mode.FOLLOW, target_id=self.target,
                                detail=f'보고 #{self.target} — 위험도 {risk:.1f} · 관찰 {elapsed:.1f} s · 근거 {codes}종')
            if elapsed >= o.release_after_sec and risk < o.observe_risk:
                return self._release(obs, f'관찰 끝 #{self.target} — {elapsed:.0f} s · 위험도 {risk:.1f} < '
                                          f'{o.observe_risk:g}')
        elif state == State.REPORT:
            since = obs.now - self._report_at
            commanded = bool(obs.command) and obs.command == t.start_command
            if commanded or (t.start == 'auto' and since >= t.auto_after_sec):
                self.state = State.TRACKING
                how = f'관제 {t.start_command}' if commanded else f'보고 뒤 {since:.1f} s 자동'
                return Decision(State.TRACKING, Mode.FOLLOW, target_id=self.target, cause='command' if commanded else '',
                                detail=f'추적 시작 #{self.target} — {how}')
            if t.start == 'command' and since >= t.response_timeout_sec:
                self.state, self._observe_at = State.OBSERVE, obs.now
                return Decision(State.OBSERVE, Mode.FOLLOW, target_id=self.target,
                                detail=f'SAFE-07 관제 응답 없음 {since:.0f} s — OBSERVE 로 하향')
        lost = '' if self._lost_at is None else f' · 대상 안 보임 {obs.now - self._lost_at:.1f} s'
        label = {State.OBSERVE: '관찰', State.REPORT: '보고', State.TRACKING: '추적'}[state]
        return Decision(state, Mode.FOLLOW, target_id=self.target, observe_elapsed=shown,
                        detail=f'대상 #{self.target} · {label} · 관찰 {elapsed:.0f} s · 위험도 {risk:.1f}{lost}')

    def _safe_gap(self, obs, s):
        """SAFE-02 — 갭 · 차두시간이 문턱 아래로 safe_violation_sec 이어지면 ABORT 이유, 아니면 ''.

        **문턱은 모드가 정한다**(2026-09-22 결정) — 순찰은 8 m · 0.8 s, 추적은 2 m · 0.2 s.
        제어 노드 follow 와 같은 값이다. 추적에서 5 m 를 목표로 붙는데 위반선이 순찰값이면
        붙는 즉시 ABORT 가 된다.
        """
        o = self.observe
        # **음수 갭은 위반이 아니다.** 대상이 자차 옆이나 뒤에 있다는 뜻이고, 앞에 없는 차를
        # 들이받을 수는 없다. 의심 차량이 차로를 비켜 우리가 지나친 경우가 그것이다 —
        # 그때도 대상은 놓지 않되(target.py 의 risky_back_gap_m) SAFE-02 는 쉬어야 한다.
        if (s is None or s.gap_m is None or s.gap_m < 0.0
                or obs.speed_mps < o.safe_min_speed_mps):
            self._safe_since = None
            return ''
        chasing = self.state in (State.TRACKING, State.HANDOVER)
        gap_floor = o.chase_safe_gap_m if chasing else o.safe_gap_m
        thw_floor = o.chase_safe_thw_sec if chasing else o.safe_thw_sec
        thw = s.gap_m / obs.speed_mps
        if s.gap_m >= gap_floor and thw >= thw_floor:
            self._safe_since = None
            return ''
        if self._safe_since is None:
            self._safe_since = obs.now
        if obs.now - self._safe_since < o.safe_violation_sec:
            return ''
        return (f'SAFE-02 대상 #{self.target} 갭 {s.gap_m:.1f} m · 차두시간 {thw:.2f} s — '
                f'{gap_floor:g} m · {thw_floor:g} s 아래 {o.safe_violation_sec:g} s')

    def _release(self, obs, why, cooldown=False, cause=''):
        if cooldown:
            self.cooldown = {n: until for n, until in self.cooldown.items() if until > obs.now}
            self.cooldown[self.target] = obs.now + self.observe.cooldown_sec
        self._clear_target()
        self.state = State.PATROL
        return Decision(State.PATROL, Mode.PATROL, detail=why, cause=cause)

    def _start_return(self, obs, why):
        """인계를 마치고 경로로 돌아간다 — RETURN 규칙(합류 · 시간 초과 · 멀어짐)을 그대로 쓴다."""
        self._clear_target()
        self.state = State.RETURN
        self._return_at, self._return_start_offset, self._merged_since = obs.now, obs.offset_m, None
        return Decision(State.RETURN, Mode.RETURN, detail=why)

    def _clear_target(self):
        self.target = 0
        self._observe_at = self._report_at = self._handover_at = self._lost_at = self._safe_since = None

    # ── ABORT ──────────────────────────────────────────────
    def _abort(self, reason, final=False):
        self.state = State.ABORT
        self.abort_reason = reason
        self.final = final
        self._clear_target()
        self._stopped_since = None
        return Decision(State.ABORT, Mode.HOLD, abort_reason=reason)

    def _abort_step(self, obs):
        hold = Decision(State.ABORT, Mode.HOLD, abort_reason=self.abort_reason)
        if self.final:
            return hold
        r = self.rules
        if obs.speed_mps is None or obs.speed_mps > r.stop_speed_mps:
            self._stopped_since = None
            return hold
        if self._stopped_since is None:
            self._stopped_since = obs.now
        if obs.now - self._stopped_since < r.abort_hold_sec:
            return hold
        if not obs.route_ready or obs.offset_m is None:
            return hold                 # 경로 · pose 가 돌아올 때까지 선 채로 기다린다
        if obs.offset_m > r.max_offset_m:
            return self._abort(f'{self.abort_reason} — 복귀 불가: 경로에서 {obs.offset_m:.1f} m '
                               f'> {r.max_offset_m:.1f} m', final=True)
        if self.attempts >= r.max_attempts:
            return self._abort(f'{self.abort_reason} — 복귀 {self.attempts} 번 모두 합류 못 함', final=True)
        self.attempts += 1
        self.state = State.RETURN
        self._return_at = obs.now
        self._return_start_offset = obs.offset_m
        self._merged_since = None
        return Decision(State.RETURN, Mode.RETURN,
                        detail=f'복귀 시작 {self.attempts}/{r.max_attempts} · 이탈 {obs.offset_m:.2f} m')

    # ── RETURN ─────────────────────────────────────────────
    def _return_step(self, obs):
        r, lim = self.rules, self.limits
        if obs.speed_mps is not None and obs.speed_mps > lim.speed_mps:
            return self._abort(f'복귀 중 과속 {obs.speed_mps:.2f} m/s > {lim.speed_mps:.2f} m/s')
        elapsed = obs.now - self._return_at
        if elapsed > r.timeout_sec:
            return self._abort(f'복귀 시간 초과 {elapsed:.0f} s > {r.timeout_sec:.0f} s', final=True)
        if not obs.route_ready:
            return Decision(State.RETURN, Mode.HOLD, hold_reason='경로 없음')
        if obs.offset_m is None or obs.speed_mps is None:
            return Decision(State.RETURN, Mode.HOLD, hold_reason='인지 pose 끊김')
        if obs.offset_m > self._return_start_offset + r.max_away_m:
            return self._abort(f'복귀 중 멀어짐 {obs.offset_m:.1f} m (시작 {self._return_start_offset:.1f} m)')

        merged = (obs.offset_m <= r.merge_offset_m and obs.heading_err_deg is not None
                  and abs(obs.heading_err_deg) <= r.merge_heading_deg)
        if not merged:
            self._merged_since = None
        elif self._merged_since is None:
            self._merged_since = obs.now
        elif obs.now - self._merged_since >= r.merge_hold_sec:
            self.state = State.PATROL
            self.attempts = 0
            self.abort_reason = ''
            return Decision(State.PATROL, Mode.PATROL, detail=f'합류 — 복귀 {elapsed:.1f} s')
        return Decision(State.RETURN, Mode.RETURN, detail=f'복귀 {elapsed:.1f} s · 이탈 {obs.offset_m:.2f} m')
