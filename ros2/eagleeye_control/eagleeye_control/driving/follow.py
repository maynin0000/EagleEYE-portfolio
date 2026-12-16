"""대상 차량 추종(FOLLOW) — 종방향 갭 제어. ROS 없이 돈다(S15P21A205-98).

판단 노드가 FollowTarget.mode = FOLLOW · target_id 를 내면 제어 노드는 그 트랙을 앞차로 삼아
**목표 속도의 상한만** 바꾼다. 횡방향은 순찰 경로 추종 그대로다 — 차로를 바꾸지 않는다
(명세 09 §3.8 · OBSERVE 거동). 도로 제한속도(경로 속도 프로파일)는 Driver 가 한 번 더 자른다.

    gap_desired = max(min_gap, thw · v_ego, FollowTarget.desired_gap)
    cap         = min(v_target + speed_margin, v_target + gap_gain · (gap − gap_desired), FollowTarget.desired_speed)

안전 규칙(명세 11 §3.11) —

    SAFE-02  gap ≥ safe_gap 이고 THW ≥ safe_thw   문턱은 모드로 가른다(순찰 8 m · 0.8 s, 추적 2 m · 0.2 s).
                                                 어기면 cap ≤ v_target − safe_decel. 위반이 이어진 시간을
                                                 남긴다 — 3 s 이어지면 ABORT 는 판단 노드 몫
    SAFE-03  대상 추월 · 전방 진입 금지            대상이 자차 앞에 없거나(gap ≤ 0) 붙어 있으면(gap ≤ stop_gap)
                                                   대상 속도 − safe_decel_mps (서지 않고 뒤로 붙는다)
    소실     트랙이 lost_sec 넘게 안 보인다        None. 제어 노드가 **마지막 상한을 그대로 들고** 달린다
                                                 (2026-09-22). 5 s ABORT(SAFE-05)는 판단 노드 몫

**gap 은 순찰 경로를 따라 잰 거리다.** 두 점을 경로에 투영한 호 길이 차에서 자차 앞 길이를 뺀다.
직선거리를 쓰면 반경 7.5 m 곡선(K-City 880 m)에서 실제보다 가깝게 나온다. 레이더 트랙 위치는
앞차 뒷면이라 앞 길이를 빼면 범퍼 사이 거리다.
"""

import math
from dataclasses import dataclass, replace

from eagleeye_common.route import nearest_offset


@dataclass(frozen=True)
class FollowConfig:
    # **차간은 모드로 가른다**(2026-09-22 결정). 아래 넷은 순찰(관찰 · 보고 포함)에서 쓰고,
    # 추적(TRACKING)에서는 chase_* 짝이 대신 들어간다 — update(chasing=True).
    #
    #   순찰  15 m · THW 1.2 s   앞차가 LiDAR 시야를 가리면 이상 차량을 못 찾는다. 70 km/h 에서는
    #                            THW 가 23 m 로 넓혀 준다. 명세 25 m 는 너무 넓다는 판단이다.
    #   추적   5 m · THW 0.45 s  대상을 놓치지 않는 것이 먼저다. 3~7 m 를 오간다.
    #
    # SAFE-02 문턱도 같이 가른다 — 목표 15 m 인데 위반선이 25 m 면 늘 위반이다.
    min_gap_m: float = 15.0
    thw_sec: float = 1.2
    safe_gap_m: float = 8.0         # SAFE-02 (순찰)
    safe_thw_sec: float = 0.8       # SAFE-02 (순찰)
    stop_gap_m: float = 4.0         # 이만큼 안으로 붙으면 목표 0 (SAFE-03, 순찰)

    chase_min_gap_m: float = 5.0    # 추적 — 사용자 결정(5 m 목표 · 3~7 m 범위)
    chase_thw_sec: float = 0.45     # 40 km/h 에서 5 m
    chase_safe_gap_m: float = 2.0
    chase_safe_thw_sec: float = 0.2
    chase_stop_gap_m: float = 2.0

    # cap ≤ v_target + 이만큼 — 뒤에서 천천히 붙는다. 명세는 +1.0 인데 그러면 **붙지를 못한다**:
    # 인지가 앞차를 잡는 것은 40~55 m 부터라(2026-09-22 KIAPI 실측 관찰 진입 갭 41~55 m) 목표 15 m 까지
    # 25~40 s 가 걸리고, 그 사이 곡선·신호에서 한 번만 끊겨도 처음부터다. +3.0 이면 13 s 다.
    # 목표 갭 부근은 이 값이 아니라 갭 오차 항(gap_gain·err)이 잡으므로 붙는 순간은 그대로 부드럽다
    # — err 10 m 에서 이미 0.3×10 = 3.0 으로 같아지고, 그 안쪽은 오차 항이 더 작다.
    speed_margin_mps: float = 3.0
    # TRACKING 에서만 쓰는 여유 속도 (S15P21A205-164). 관찰은 뒤에서 천천히 붙는 게 맞지만 추적에서
    # +1.0 이면 벌어진 50 m 를 좁히는 데 50 초가 걸린다 — 달아나는 차를 사실상 못 따라붙는다.
    # 붙는 구간은 갭 오차 항(gap_gain)이 그대로 깎으므로 이 값을 올려도 목표 갭 부근은 부드럽다.
    chase_margin_mps: float = 4.0
    gap_gain: float = 0.3           # 갭 오차 1 m 당 속도 (m/s). 시정수 약 3 s
    # 목표 갭 ± 이 안에서는 갭을 맞추려 들지 않고 앞차 속도만 따라간다 — 2026-09-22 결정: 5 m 를 목표로
    # 3~7 m 를 오간다. 오차에 비례해 계속 가감속하면 붙었다 떨어졌다를 되풀이해 급제동처럼 보인다.
    gap_band_m: float = 2.0
    gap_settle_m: float = 0.5       # 범위를 벗어나 좁히던 중에는 목표 ± 이 안에 들어야 손을 뗀다 — 범위 가장자리에서 멈추지 않게
    # 상한이 내려갈 때 이 감속도보다 빨리 내리지 않는다 (m/s²). 관찰 진입(앞차+1) · 대상 번호 교체로 상한이
    # 뚝 떨어지면 속도 PID 가 브레이크를 밟는다(2026-09-22 실측 brk 0.92). SAFE-02 · 정지 갭은 이 제한을 건너뛴다.
    cap_decel_mps2: float = 2.0
    safe_decel_mps: float = 2.0     # SAFE-02 위반 동안 cap ≤ v_target − 이만큼
    # 대상이 이만큼 넘게 안 보이면 소실. 0.5 s 였을 때 LiDAR 가 두세 프레임 놓치면 상한을 놓아 최고 속도로
    # 가속했다가(74.6 km/h) 다시 잡히며 브레이크를 밟았다(2026-09-22 KIAPI 실측 톱니). 판단의 SAFE-05 는 5 s 라
    # 그 안에서 직전 상한을 들고 있는 편이 낫다. 인지 LiDAR 유지 시간(2.0 s)보다 짧게 둔다.
    lost_sec: float = 1.5
    # 자차 pose 기준점에서 앞범퍼까지 (m) — GetActorState bounding_box. 신호 정지 · 옆 차로 점유와 같은 값이다.
    ego_front_m: float = 3.7


@dataclass(frozen=True)
class FollowCommand:
    target_id: int
    gap_m: float
    gap_desired_m: float
    thw_sec: float                  # 자차가 거의 서 있으면 inf
    target_speed_mps: float
    speed_cap_mps: float            # Driver 에 넘길 목표 속도 상한
    violation_sec: float = 0.0      # SAFE-02 위반이 이어진 시간. 위반 아니면 0
    note: str = ''                  # '추월 금지 …' · '너무 가깝다 …' · '대상 안 보임 …'


def project(points, x, y, hint, closed, spacing):
    """점을 경로에 투영한다 — (웨이포인트 번호, 경로 위 거리 s, 중심선까지 거리)."""
    idx, offset = nearest_offset(points, x, y, hint, closed=closed)
    return idx, idx * spacing, offset


def along_speed(points, idx, vx, vy, closed):
    """맵 좌표 속도 벡터의 경로 진행 방향 성분 (m/s). 경로를 거슬러 가면 음수."""
    n = len(points)
    if n < 2:
        return math.hypot(vx, vy)
    i, j = idx, idx + 1
    if j >= n:
        i, j = (idx, 0) if closed else (n - 2, n - 1)
    tx, ty = points[j][0] - points[i][0], points[j][1] - points[i][1]
    norm = math.hypot(tx, ty)
    if norm < 1e-9:
        return math.hypot(vx, vy)
    return (vx * tx + vy * ty) / norm


def path_gap(ego_s, target_s, length, closed):
    """경로를 따라 잰 자차 → 대상 거리 (m). 순환 코스는 이음매를 넘어 −L/2 ~ L/2 로 감는다."""
    d = target_s - ego_s
    if closed and length > 0:
        d = (d + length / 2.0) % length - length / 2.0
    return d


def approach_speed(gap, gap_desired, target_v, target_a, decel):
    """목표 차간에 닿을 때 앞차 속도로 맞출 수 있는 가장 빠른 속도(m/s) — 참값 대상 추적의 상한(S15P21A205-238).

        v = √(2 · decel · (gap − gap_desired) + k · v_t²)     k = min(1, decel / |a_t|)  (앞차가 감속 중일 때만 < 1)

    **남은 거리로 속도를 정한다.** 기본 상한(v_t + gap_gain · 오차)은 지금 얼마나 먼가에만 비례해 먼 데서 앞차보다
    5 m/s 넘게 빠르게 달려들었고, 목표 차간에 닿을 때 속도 차를 줄일 거리가 없었다 — SUSPECT 가 신호 앞에서 감속하자
    범퍼 0.5 m 까지 붙었다(2026-09-27 sc_test6). 앞차가 decel 보다 세게 감속하면 k 가 작아져 그 정지 거리만큼만 믿는다.
    목표보다 가까우면 앞차보다 느린 값이 나와 벌린다.
    """
    v_t = max(0.0, float(target_v))
    k = 1.0
    if target_a is not None and target_a < -0.3:
        k = min(1.0, float(decel) / -float(target_a))
    return math.sqrt(max(0.0, 2.0 * float(decel) * (float(gap) - float(gap_desired)) + k * v_t * v_t))


class FollowController:

    def __init__(self, cfg=None):
        self.cfg = cfg or FollowConfig()
        self.reset()

    def reset(self):
        """따라가던 대상을 잊는다 — FOLLOW 가 아닌 틱이나 대상 번호가 바뀔 때."""
        self.target_id = None
        self._seen_at = None
        self._violation_since = None
        self._settling = True           # 목표 갭까지 좁히거나 벌리는 중인가 — 범위 안에 들어 손을 떼면 False
        self._cap_prev = None           # 직전 상한과 그 시각 — 내려갈 때 감속률을 제한한다
        self._cap_at = None
        self.last = None

    def update(self, now, target_id, ego_v, gap=None, target_v=None,
               desired_gap=0.0, desired_speed=0.0, thw_sec=None, chasing=False, approach=None):
        """이번 틱의 명령. gap · target_v 가 None 이면 이번 틱에 대상을 못 봤다는 뜻이다.

        gap 은 앞범퍼 기준(경로 위 앞 거리 − ego_front_m). 못 본 지 lost_sec 안이면 직전 명령을 그대로
        돌려주고, 넘으면 None 이다. 제어 노드는 그동안 자기가 들고 있던 마지막 상한을 계속 쓴다(서지도, 순찰
        최고 속도로 튀어 나가지도 않는다) — 대상 번호가 바뀌면 여기 last 는 reset 이 지우므로 노드가 따로 든다.
        target_id 가 0 이면 따라갈 대상이 없다.
        chasing 이 차간을 가른다 — 순찰(PATROL · OBSERVE · REPORT · RETURN)은 15 m · THW 1.2 s,
        추적(TRACKING · HANDOVER)은 5 m · THW 0.45 s 에 여유 속도도 chase_margin_mps 로 올린다.
        thw_sec 는 부르는 쪽이 차두시간을 지시할 때만 쓴다 — 제어 노드는 주지 않고(모드가 정한다) 판단이
        FollowTarget 으로 지시할 때를 위해 남아 있다. 어느 쪽이든 SAFE-02 하한 아래로는 내리지 않는다.

        approach — (앞차 가속도 m/s², 붙는 감속도 m/s², 가속 여유 m/s) 또는 None. 주면 상한을 approach_speed 와
        자차 속도 + 가속 여유로 한 번 더 자른다(참값 대상 추적 — 앞차 가속도를 알 때만). 상한 하강 제한(cap_decel_mps2)
        보다 뒤에 건다 — 그 제한이 앞차 감속을 늦게 따라가 붙었다.
        """
        c = self.cfg
        if target_id != self.target_id:
            self.reset()
            self.target_id = target_id
        if not target_id:
            return None
        if gap is None or target_v is None:
            if self.last is None or now - self._seen_at > c.lost_sec:
                return None
            return replace(self.last, note=f'대상 안 보임 {now - self._seen_at:.1f} s')
        self._seen_at = now

        v_t = max(0.0, float(target_v))
        ego_v = max(0.0, float(ego_v))
        # **모드가 차간을 정한다**(2026-09-22 결정) — 순찰은 시야를 위해 15 m, 추적은 5 m.
        min_gap, thw_base, safe_gap, safe_thw, stop_gap = (
            (c.chase_min_gap_m, c.chase_thw_sec, c.chase_safe_gap_m, c.chase_safe_thw_sec, c.chase_stop_gap_m)
            if chasing else
            (c.min_gap_m, c.thw_sec, c.safe_gap_m, c.safe_thw_sec, c.stop_gap_m))
        thw_goal = max(safe_thw, thw_base if thw_sec is None else float(thw_sec))
        gap_desired = max(min_gap, thw_goal * ego_v, float(desired_gap or 0.0))
        thw = gap / ego_v if ego_v > 0.5 else math.inf
        margin = c.chase_margin_mps if chasing else c.speed_margin_mps
        # 갭은 **범위로** 잡는다(2026-09-22 결정 — 5 m 를 목표로 3~7 m 를 오간다). 범위를 벗어나면 목표까지
        # 좁히거나 벌리고, 목표 ± gap_settle_m 에 들면 손을 떼 범위 안에서는 앞차 속도만 따라간다. 오차에
        # 비례해 계속 가감속하면 붙었다 떨어졌다를 되풀이해 급제동처럼 보인다. 불감대만 두면 멀리서 오다
        # 범위 가장자리(7 m)에서 멈추므로 히스테리시스로 목표까지 들여보낸다.
        err = gap - gap_desired
        if abs(err) > c.gap_band_m:
            self._settling = True
        elif abs(err) <= c.gap_settle_m:
            self._settling = False
        if not self._settling:
            err = 0.0
        cap = min(v_t + margin, v_t + c.gap_gain * err)
        if desired_speed and desired_speed > 0.0:
            cap = min(cap, float(desired_speed))
        # 상한이 뚝 떨어지면 브레이크가 된다 — **범위 밖 멀리서 다가올 때만** 내려가는 쪽을 cap_decel_mps2 로
        # 기울여 준다(톱니가 난 곳이 34~63 m 였다). 범위 안 · 그 아래에서는 즉시 따른다 — 앞차가 급제동하면
        # 같이 서야 하고, 범위 안에서는 앞차 속도로 바로 맞춰야 한다. 올라갈 때는 언제나 그대로.
        if self._cap_prev is None:
            # 첫 틱 — 상한은 지금 자차 속도에서 출발한다. 75 km/h 로 달리다 관찰에 들어가며 상한이 '앞차 + 1'
            # 로 한 번에 떨어지면 브레이크 1.0 이 된다(실측 brk 1.00). 여기서부터 cap_decel_mps2 로 내린다.
            self._cap_prev, self._cap_at = ego_v, now - 1e-3
        if (gap > gap_desired + c.gap_band_m and now > self._cap_at):
            cap = max(cap, self._cap_prev - c.cap_decel_mps2 * (now - self._cap_at))
        note = ''
        if approach is not None:
            target_a, decel, lead = approach
            limit = min(approach_speed(gap, gap_desired, v_t, target_a, decel), ego_v + float(lead))
            if limit < cap:
                cap = limit
                note = f'붙는 속도 {limit:.1f} m/s (앞차 {target_a:+.1f} m/s²)'

        # 대상이 자차 **뒤**에 있으면(gap ≤ 0) SAFE-02 가 아니다 — 그건 SAFE-03 이 아래에서 받는다.
        # 음수 갭을 위반으로 세면 상태 줄에 엉뚱한 'SAFE-02 위반 N s' 가 쌓인다.
        if gap > 0.0 and (gap < safe_gap or thw < safe_thw):
            if self._violation_since is None:
                self._violation_since = now
            cap = min(cap, v_t - c.safe_decel_mps)
        else:
            self._violation_since = None

        # **SAFE-03 은 「앞지르지 말라」지 「서라」가 아니다.** 전에는 대상이 앞에 없거나 붙으면 상한을 0 으로
        # 박았다 — 대상이 칼치기해 옆 차로에 나란히 오면 도로 한가운데 섰다(2026-09-25 KIAPI 실측:
        # `추종 갭 -2.9 m · 상한 0.0` 으로 brk 1.00). 대상 속도보다 safe_decel_mps 만큼 **늦게** 가면
        # 앞지르지도 서지도 않고 저절로 뒤로 붙는다. 대상이 서면 v_t 가 0 이라 같이 선다.
        if gap <= 0.0:
            cap, note = min(cap, v_t - c.safe_decel_mps), '대상이 옆 · 뒤 — 늦춰서 뒤로 붙는다'
        elif gap <= stop_gap:
            cap, note = min(cap, v_t - c.safe_decel_mps), f'너무 가깝다 {gap:.1f} m — 늦춘다'

        self._cap_prev, self._cap_at = max(0.0, cap), now
        self.last = FollowCommand(
            target_id=target_id, gap_m=gap, gap_desired_m=gap_desired, thw_sec=thw,
            target_speed_mps=v_t, speed_cap_mps=max(0.0, cap),
            violation_sec=0.0 if self._violation_since is None else now - self._violation_since,
            note=note)
        return self.last
