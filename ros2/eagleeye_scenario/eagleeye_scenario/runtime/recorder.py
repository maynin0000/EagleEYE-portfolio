# -*- coding: utf-8 -*-
"""run 산출물 — AI 팀이 학습·평가에 쓰는 기록.

배치와 열 이름은 [`docs/RUN_ARTIFACT.md`](../../docs/RUN_ARTIFACT.md) 가 계약이다.
**AI 검증 코드가 여는 경로를 그대로 쓴다** — 변환 단계를 두지 않기 위해서다.

    ros2/runs/<타임스탬프>-scenario/
    ├── meta.json                 실행 조건 전체
    ├── events.jsonl              행동 구간 · 주입 · 실측 재계산 이벤트
    ├── target_gt/gt.csv          43열 + 시나리오 고유 열
    ├── npc_gt/gt.csv             주변 NPC 참값. **NPC 가 있었던 run 에만 있다**
    └── context/mgeo/             지도 발췌 (W3)

`gt.csv` 는 `collect_suspect.py` 의 43열을 **이름·순서 그대로** 쓴다. 호환 때문만이
아니라 `ai/feature/PREPROCESSING_INTERFACE.md` 의 「GT 비교 권장」이 `rel_x`·`sus_x`·
`sus_speed_kph` 같은 열 이름을 직접 지정하기 때문이다.

**라벨은 실측에서 재계산한다.** 명세 §3.10-(4) — 지령이 곧 결과가 아니므로
"언제 외란을 쐈는가"(`INJECT`) 와 "실제로 무슨 일이 일어났는가"(`HARD_BRAKE` ·
`SWERVE`) 를 따로 남긴다. 둘의 차이가 추종 오차의 정량 지표다.

기록이 주행을 방해하면 안 되므로 실패는 전부 삼키고 계속한다.
"""
from __future__ import annotations

import collections
import csv
import io
import json
import math
import os
import subprocess
import time

from ..paths import find_upwards

# ── gt.csv 43열 ───────────────────────────────────────────
#
# `collect_suspect.py` 의 `Recorder.HEAD` 와 **같아야 한다.** 순서를 바꾸거나
# 이름을 고치면 AI 파트의 `prepare_preprocessed_sample_data.py` 가 조용히
# KeyError 를 낸다.
GT_COLUMNS = [
    't', 't_sim_us', 'tick', 'stage',
    # PATROL (관측 차량)
    'pat_x', 'pat_y', 'pat_z', 'pat_roll', 'pat_pitch', 'pat_yaw',
    'pat_vx', 'pat_vy', 'pat_speed_kph', 'pat_ax', 'pat_ay', 'pat_yaw_rate',
    'pat_throttle', 'pat_brake', 'pat_steer', 'pat_s', 'pat_cte',
    # SUSPECT (대상 차량 참값)
    'sus_x', 'sus_y', 'sus_z', 'sus_roll', 'sus_pitch', 'sus_yaw',
    'sus_vx', 'sus_vy', 'sus_speed_kph', 'sus_ax', 'sus_ay', 'sus_yaw_rate',
    'sus_s', 'sus_cte', 'sus_bbox_len', 'sus_bbox_width', 'sus_bbox_height',
    # PATROL 기준 상대량 — 센서 측정값과 직접 비교할 기준값이다
    'rel_x', 'rel_y', 'rel_range', 'rel_speed_kph', 'rel_heading_deg',
]

# ── 시나리오 노드 고유 열 ──────────────────────────────────
#
# 43열 **뒤에** 붙는다. AI 파서가 DictReader 라 추가 열은 무시된다.
#
# **`pat_throttle`·`pat_brake` 와 이름이 겹치지 않게 `pat_cmd_*` 로 둔다.** 43열
# 쪽은 `vehicle_state` 에서 온 실측이고 이쪽은 우리가 보낸 지령이다. 같은 이름을
# 쓰면 "왜 안 섰는가" 를 사후에 가릴 때 둘이 섞인다.
EXTRA_COLUMNS = [
    'zone',                    # 지금 들어가 있는 주입 구간 index. 없으면 빈칸
    # 시뮬레이터가 보는 SUSPECT 의 현재 MGeo 링크. **주행 판단에는 안 쓴다**
    # (`sim/client.py:link_of` 참고). 차로를 벗어났는지 사후에 확인하는 용도다.
    'sus_link',
    # 회피(lattice) 상태. 회피 기동은 이상주행과 구분되지 않는 횡방향 움직임이라,
    # 이 열이 없으면 **주입 구간 밖 요레이트가 오염됐는지 사후에 가릴 수 없다.**
    'avoid_offset',            # 고른 횡방향 오프셋 [m]. 0 이면 기준 경로
    'avoid_blocked',           # 후보가 전부 막혔으면 1
    'avoid_speed_limit',       # 회피가 건 속도 상한 [m/s]. 없으면 빈칸
    # PATROL 회피. 카메라를 든 쪽이 비껴가면 **SUSPECT 를 담은 구도가 그 구간만
    # 달라진다.** 학습에서 그 구간을 가려내려면 언제 비껴갔는지가 남아야 한다.
    'pat_avoid_offset',
    'pat_avoid_blocked',
    # SUSPECT 쪽 `avoid_speed_limit` 과 짝이다. 이게 없어서 2026-09-15 에
    # "PATROL 이 5 km/h 로 기어간다" 를 기록만으로 못 갈랐다 — 간격 제어가 낮은
    # 목표를 낸 것인지 회피가 상한을 건 것인지 구분이 안 됐다. 재생으로 알아냈다.
    'pat_avoid_speed_limit',   # [m/s]. 없으면 빈칸
    # PATROL 이 **무엇을 지령했는지**. 상태만 남기면 "왜 안 섰는가" 를 사후에
    # 못 가린다 — 2026-09-15 추돌 원인(목표 0 에 스로틀 1.0)을 찾는 데 기록을
    # 컨트롤러에 다시 먹이는 재생이 필요했다.
    'pat_target_kmh',          # 간격·회피가 합의한 목표 속도
    'pat_cmd_throttle',
    'pat_cmd_brake',
    # SUSPECT 가 **PATROL 경로 기준으로** 어느 쪽에 얼마나 떨어져 있는가 [m].
    # 좌측이 양수다. 옆 차선 주행 유형에서만 0 이 아니다 (`runtime/kinds.py`).
    #
    # `sus_cte` 로는 이것을 알 수 없다. 그 열은 SUSPECT **자기 경로** 기준
    # 횡편차, 즉 차선 유지 오차다. 둘을 한 열에 담으면 "차선을 하나 옆으로
    # 잡고 달린 것" 과 "차선을 3.5 m 벗어난 것" 이 구분되지 않는다.
    'sus_lane_offset',
    # 느린 앞차 추월 (S15P21A205-198 에서 켰다). **회피와 같은 이유로 남긴다** —
    # 옆 차로로 나갔다 돌아오는 긴 횡방향 기동이라, 주입 구간 밖에서 튄
    # 요레이트가 이것 때문인지 사후에 가릴 수 있어야 한다.
    #
    # 위 `avoid_offset` 으로는 알 수 없다. 추월 기동 중에는 원본이 회피(lattice)를
    # 쉬게 하므로 그 열은 0 인데 차는 3.5 m 옆에 있다.
    'sus_overtake',            # 기동 상태 (approach/shift/pass/return 등). 없으면 빈칸
    'sus_overtake_offset',     # 기동이 경로를 옆으로 민 양 [m]
]

COLUMNS = GT_COLUMNS + EXTRA_COLUMNS

# ── NPC 참값 — `npc_gt/gt.csv` ─────────────────────────────
#
# **43열에 붙이지 않고 따로 낸다.** NPC 대수는 run 마다 다르므로(대량 수집의
# `npc_count` 는 0~12) 열로 펴면 run 마다 스키마가 달라진다. 한 틱에 NPC 수만큼
# 행을 내면 대수와 무관하게 열이 고정되고, `tick` 으로 `target_gt/gt.csv` 와
# 그대로 붙는다.
#
# 이름은 43열의 `sus_*` 묶음과 같은 순서·같은 출처다 (`_block`). 접두사만 없다 —
# 어느 차의 행인지는 `npc_id` 열이 말한다.
#
# 상대량은 **두 기준**을 낸다. `rel_*` 는 PATROL 기준으로 43열과 같은 규약이고
# (앞이 양수 · 좌측이 양수), `sus_rel_*` 는 SUSPECT 기준이다. 둘 다 필요한
# 까닭은 쓰임이 다르기 때문이다 — 카메라·라이다에 무엇이 담겼는지는 PATROL
# 기준이고, "대상 차량 주변에 차가 몇 대 있었는가" 는 SUSPECT 기준이다.
NPC_COLUMNS = [
    't', 't_sim_us', 'tick',
    'npc_id',                  # npc_1, npc_2 …
    'npc_slot',                # 대량 수집이 놓은 자리 (`runtime/traffic.py`)
    'npc_kind',                # DRIVING · STOPPED
    'npc_arrived',             # 목적지에 닿아 더 안 움직이면 1
    'npc_x', 'npc_y', 'npc_z', 'npc_roll', 'npc_pitch', 'npc_yaw',
    'npc_vx', 'npc_vy', 'npc_speed_kph', 'npc_ax', 'npc_ay', 'npc_yaw_rate',
    'npc_bbox_len', 'npc_bbox_width', 'npc_bbox_height',
    'npc_link',
    # PATROL 기준 — 43열의 rel_* 와 같은 규약
    'rel_x', 'rel_y', 'rel_range', 'rel_speed_kph', 'rel_heading_deg',
    # SUSPECT 기준
    'sus_rel_x', 'sus_rel_y', 'sus_rel_range', 'sus_rel_speed_kph',
]

# 실측에서 이벤트를 재계산할 임계값. 명세 §4.2 의 evidence 코드와 같은 이름을 쓴다.
HARD_BRAKE_MPS2 = -3.0
HARD_ACCEL_MPS2 = 3.0

# ── 사행 판정은 **횡편차**로 한다 (2026-09-17) ─────────────
#
# `docs/spec/08-판단노드.md` 의 증거 표를 그대로 옮긴 값이다.
#
#   SWERVE  횡편차 부호 반전 + 진폭 > 0.3 m, 2초 이내   (가중치 12)
#   ZIGZAG  SWERVE 3회 이상 / 6초                      (가중치 25)
#
# 전에는 요레이트 크기 한 표본으로 봤다 (`abs(yaw_rate) >= 0.20`). **그 값으로는
# 교차로 회전과 사행이 갈리지 않는다** — 실측 비교:
#
#             요레이트 최대   0.20 초과   부호 전환   횡편차 폭
#   주입 사행     +0.64        4.0초        4회       2.22 m
#   교차로 회전   -0.72        3.5초        1회       0.43 m
#   정상 직선      0.02        0초          0회       0.08 m
#
# 크기와 지속 시간은 사실상 같고(회전이 더 크다) 갈리는 것은 **부호 전환 횟수와
# 차선 기준 횡편차**다. 회전하는 차는 자기 경로를 정확히 따라가고, 사행하는 차는
# 경로를 좌우로 벗어난다. 사행은 *경로에 대한 이탈의 반복*이고 회전은 *경로
# 자체가 도는 것*이다.
#
# AI 쪽 정의도 같다 — `ai/docs/MORAI_이상주행_AI_학습_탐지_정의.md` §4.2 의
# `lane_center_offset`·`lateral_reversal_count`, 기법3 가이드 §6.2 의 "월드 절대
# 좌표를 그대로 입력하면 **곡선도로 정상주행을 횡이동으로 오인**할 수 있으므로
# C1·C2·C4 에는 차선 기준 좌표가 필수", §9.2 의 "정상 차로변경 한 번은 C1 로
# 라벨링하지 않는다"(= 반복을 요구하는 ZIGZAG).
#
# 명세 규칙을 기록된 run 에 돌린 결과 — 사행 주입 run 2·4건, 교차로 회전 run
# 7개 전부 **0건**. 요레이트 규칙은 회전 run 마다 2.8~3.9초치를 찍었다.
SWERVE_AMP_M = 0.3
SWERVE_WINDOW_S = 2.0
ZIGZAG_COUNT = 3
ZIGZAG_WINDOW_S = 6.0

# 요레이트를 잴 창 [s]. 뒤로 차분하므로 반응이 창의 절반만큼 늦는다.
#   30 Hz 에서 0.25초면 표본 7~8개다. 더 짧게 잡으면 yaw 의 수치 잡음이 그대로
#   증폭되고, 더 길게 잡으면 회전 진입·이탈이 뭉개진다.
YAW_RATE_WINDOW_S = 0.25


def _repo_runs_dir():
    """ros2/runs. 레포의 `morai/MGeoData` 를 기준점으로 찾는다.

    전에는 "위로 8번 올라가며 이름이 ros2 인 디렉터리" 를 찾았는데, 설치
    공간(`ros2/install/.../site-packages/`)에서는 그 8번이 한계값에 딱 걸쳤고
    레포가 ROS 워크스페이스 아래에 있으면 닿지 못했다. 게다가 `ros2` 라는
    이름은 흔해서 엉뚱한 디렉터리를 잡을 수도 있다.

    지도 데이터를 기준으로 삼으면 **레포 루트가 한 번에 잡힌다.** 못 찾으면
    홈으로 떨어뜨린다 — 기록을 아예 못 남기는 것보다 낫다.
    """
    mgeo = find_upwards('morai', 'MGeoData', start=__file__)
    if mgeo:
        repo = os.path.dirname(os.path.dirname(mgeo))
        return os.path.join(repo, 'ros2', 'runs')
    return os.path.expanduser('~/eagleeye_runs')


def _git_commit(path):
    try:
        out = subprocess.run(['git', '-C', path, 'rev-parse', '--short', 'HEAD'],
                             capture_output=True, text=True, timeout=5)
        return out.stdout.strip() or None
    except Exception:                          # noqa: BLE001
        return None


def _block(state):
    """gRPC ActorState 에서 gt.csv 한 차량분 11개 값을 뽑는다.

    `collect_suspect.py:_row` 의 `blk()` 와 같은 순서·같은 출처다. 돌려주는 것은
    (x, y, z, roll, pitch, yaw, vx, vy, ax, ay, yaw_rate).

    **마지막 값(angular_velocity.z)은 gt.csv 에 쓰지 않는다.** 시뮬레이터가 그
    자리에 차량의 회전 속도를 담아 주지 않는다 — `_YawRate` 머리말의 실측.
    출처를 원본과 맞춰 두려고 뽑는 것만 남긴다.

    **`global_velocity` 를 먼저 본다.** `velocity` 는 이 빌드에서 x 에 속력(km/h)만
    담아 주는 스칼라라 성분으로 쓸 수 없다 (`sim/client.py:speed_kmh` 참고).
    """
    state = state or {}
    loc = (state.get('transform') or {}).get('location') or {}
    rot = (state.get('transform') or {}).get('rotation') or {}
    vel = state.get('global_velocity') or {}
    acc = state.get('acceleration') or {}
    ang = state.get('angular_velocity') or {}
    return (
        loc.get('x', 0.0), loc.get('y', 0.0), loc.get('z', 0.0),
        rot.get('x', 0.0), rot.get('y', 0.0), rot.get('z', 0.0),
        vel.get('x', 0.0), vel.get('y', 0.0),
        acc.get('x', 0.0), acc.get('y', 0.0), ang.get('z', 0.0),
    )


def relative(ego, other):
    """ego 기준 (종방향, 횡방향) [m]. 앞이 양수, **좌측이 양수**.

    `rel_x`·`rel_y` 다. AI 전처리의 `relative_x`·`relative_y` 와 직접 비교되는
    기준값이라 부호 규약이 계약이다 (`PREPROCESSING_INTERFACE.md`).
    """
    a = (ego or {}).get('transform') or {}
    b = (other or {}).get('transform') or {}
    al, ar = a.get('location') or {}, a.get('rotation') or {}
    bl = b.get('location') or {}
    dx = float(bl.get('x', 0.0)) - float(al.get('x', 0.0))
    dy = float(bl.get('y', 0.0)) - float(al.get('y', 0.0))
    yaw = math.radians(float(ar.get('z', 0.0)))
    return (dx * math.cos(yaw) + dy * math.sin(yaw),
            -dx * math.sin(yaw) + dy * math.cos(yaw))


class _YawRate:
    """yaw 이력으로 요레이트를 만든다 [rad/s]. **좌회전이 양수.**

    ## angular_velocity.z 는 회전을 담아 주지 않는다 (실측 2026-09-17)

    `ActorState.angular_velocity.z` 를 그대로 기록하던 열(`sus_yaw_rate`)이
    차가 도는 것과 무관했다. `runs/20260917-142704-batch-turn` 의 교차로 회전
    run 7개에서 —

        · yaw 를 미분한 값과 **상관계수 0.0** (SUSPECT · PATROL 양쪽, 7 run 전부)
        · 크기가 3~8배 작다 (기록 최대 0.15~0.40 vs 실제 0.48~0.73 rad/s)
        · 88도 우회전 도중에 **+0.36**(좌회전)이 찍힌다 — 부호도 안 맞는다

    급조향 같은 **과도에만** 반응하는 값이라 정상 회전 구간에서는 0 에 가깝고
    회전 진입부에서만 튄다. 그래서 사행(`SWERVE`) 판정이 엉뚱한 시점에 찍히고
    (run 당 0~16개) 정작 3초 넘게 도는 구간은 놓쳤다. `gt.csv` 의 요레이트는
    AI 파트가 읽는 열이므로 값이 틀리면 조용히 학습까지 간다.

    **그래서 yaw 를 미분한다.** yaw(`transform.rotation.z`)는 위치와 함께 매
    표본 기록되고 실제 회전과 정확히 맞는다 (위 run 들에서 88·93도 회전이
    경로의 회전각과 일치했다). 흐르는 중에는 앞을 볼 수 없으므로 **뒤로**
    차분하고, 그만큼(창의 절반) 늦게 반응한다.
    """

    def __init__(self, window_s=YAW_RATE_WINDOW_S):
        self.window = float(window_s)
        self.hist = collections.deque()     # (t, 누적 yaw [rad])
        self.total = None                   # 언랩한 yaw. 359 -> 1 도를 이어 준다
        self.last = None

    def update(self, t, yaw_deg):
        """표본 하나를 넣고 지금의 요레이트를 돌려준다. 첫 표본은 0.0."""
        if yaw_deg is None:
            return None
        yaw = math.radians(float(yaw_deg))
        if self.last is None:
            self.total = yaw
        else:
            # 짧은 쪽으로 이어 붙인다. 접지 않으면 ±180 도를 넘는 순간
            # 요레이트가 수백 rad/s 로 튄다.
            self.total += (yaw - self.last + math.pi) % (2.0 * math.pi) - math.pi
        self.last = yaw
        self.hist.append((t, self.total))
        # 창보다 오래된 표본은 버린다. 단, 창을 채울 만큼은 남긴다.
        while len(self.hist) > 2 and t - self.hist[1][0] >= self.window:
            self.hist.popleft()
        t0, y0 = self.hist[0]
        if t - t0 <= 0.0:
            return 0.0
        return (self.total - y0) / (t - t0)


class Recorder:

    def __init__(self, enabled=True, run_dir=None):
        self.ok = False
        self.dir = None
        self._csv = None
        self._writer = None
        self._events = None
        self.started = time.monotonic()
        self.samples = 0
        self.tick = 0
        # 마지막 샘플의 t. `END` 를 이 시각에 적는다 — `time.monotonic()` 기준을
        # 쓰면 **기록 생성부터 주행 시작까지의 준비 시간이 섞인다.** 캡처가 포트를
        # 다 열 때까지 기다리므로 그 차이가 몇 초씩 난다.
        self.last_t = 0.0
        self._prev = None                      # (t, sus_kmh) — 가속도 재계산용
        # 사행 판정 상태 — 마지막 부호 반전 시각 · 차선 중심 근처에 있던 마지막
        # 시각 · 그 뒤의 횡편차 최대값 · 부호
        self._cross_t = None
        self._calm_t = None
        self._peak = 0.0
        self._side = 0
        self._swerves = collections.deque()    # 최근 SWERVE 시각 (ZIGZAG 용)
        self._zigzag_t = None
        # 요레이트는 우리가 만든다 (`_YawRate` 머리말). 차마다 하나씩 둔다.
        self._yaw = {'sus': _YawRate(), 'pat': _YawRate()}
        # NPC 참값. **처음 한 대가 나올 때 판다** — NPC 없이 돈 run 에 머리글만
        # 있는 빈 파일을 남기지 않는다. 파일이 있느냐가 곧 "이 run 에 주변
        # 트래픽이 있었다" 다.
        self._npc_csv = None
        self._npc_writer = None
        self.npc_samples = 0

        if not enabled:
            return
        try:
            base = run_dir or os.environ.get('EAGLEEYE_RUN_DIR') or _repo_runs_dir()
            self.dir = os.path.join(
                base, time.strftime('%Y%m%d-%H%M%S') + '-scenario')
            # AI 검증 코드가 여는 배치 그대로 만든다. 센서 캡처(W2)와 지도
            # 스냅샷(W3)이 같은 run 에 들어오므로 여기서 한 번에 판다.
            for sub in ('target_gt', 'ego', 'target_measurements',
                        'context', os.path.join('context', 'mgeo')):
                os.makedirs(os.path.join(self.dir, sub), exist_ok=True)
            self._csv = io.open(os.path.join(self.dir, 'target_gt', 'gt.csv'),
                                'w', encoding='utf-8', newline='')
            self._writer = csv.writer(self._csv)
            self._writer.writerow(COLUMNS)
            self._events = io.open(os.path.join(self.dir, 'events.jsonl'), 'w',
                                   encoding='utf-8')
            self.ok = True
        except Exception:                      # noqa: BLE001 — 기록 실패로 주행을 막지 않는다
            self.ok = False

    # ── 경로 ───────────────────────────────────────────────
    def path(self, *parts):
        """run 안의 경로. 캡처·지도 스냅샷이 쓴다."""
        return None if not self.dir else os.path.join(self.dir, *parts)

    # ── meta ───────────────────────────────────────────────
    def write_meta(self, config, route, extra=None):
        if not self.ok:
            return
        try:
            meta = {
                'started_at': time.strftime('%Y-%m-%dT%H:%M:%S'),
                'config': config,
                'route': {
                    'length_m': round(route.get('length', 0.0), 2),
                    'points': len(route.get('points') or []),
                    'links': route.get('link_path'),
                    'start': route.get('start'),
                    'goal': route.get('goal'),
                    # 경유 경로에만 찬다. **사후에 확인할 길이 이것뿐이다** —
                    # 정말 그 점들을 지났는가, 정말 옆 차선으로 옮겨 갔는가.
                    # 찍은 좌표 자체는 `config.route.vias` 에 있다.
                    'vias': route.get('vias') or [],
                    'lane_changes': route.get('lane_changes') or [],
                },
                # 단위 규약을 기록에 남긴다. 이 표가 없어서 실제로 틀린 적이 있다
                # (속도에 3.6 을 한 번 더 곱하는 실수).
                'units': {
                    't': 's (주행 시작 기준 경과)',
                    't_sim_us': 'us (epoch. Simulator/GetTimestamp 원본값)',
                    '*_speed_kph': 'km/h — 이미 km/h 다. 3.6 을 곱하지 않는다',
                    '*_yaw': 'deg — 차체 방향(rotation.z). 이동 방향이 아니다',
                    '*_yaw_rate': 'rad/s — 좌회전 양수. *_yaw 를 %.2f초 창으로 '
                                  '미분한 값이다 (angular_velocity.z 는 회전을 '
                                  '담아 주지 않는다)' % YAW_RATE_WINDOW_S,
                    'rel_x': 'm — PATROL 기준, 앞이 양수',
                    'rel_y': 'm — PATROL 기준, 좌측이 양수',
                    '*_cte': 'm — 경로 기준 횡편차, 좌측이 양수',
                },
                'git_commit': _git_commit(os.path.dirname(os.path.realpath(__file__))),
            }
            meta.update(extra or {})
            with io.open(os.path.join(self.dir, 'meta.json'), 'w',
                         encoding='utf-8') as f:
                json.dump(meta, f, ensure_ascii=False, indent=2)
        except Exception:                      # noqa: BLE001
            pass

    # ── 샘플 ───────────────────────────────────────────────
    def sample(self, t, suspect, patrol, gap, gap_target, zone,
               avoid=None, patrol_avoid=None, patrol_cmd=None,
               t_sim_us=None, stage='', npcs=None):
        """한 틱을 남기고, 실측에서 이벤트를 재계산한다.

        **요레이트는 받지 않고 여기서 만든다.** 시뮬레이터가 주는
        `angular_velocity.z` 가 회전과 무관했다 (`_YawRate` 머리말). 가속도를
        속도 이력에서 만드는 것과 같은 자리·같은 방식이다.

        `suspect` · `patrol` 은 **gRPC ActorState 원본을 담은 dict** 다 —
        `{'state': ..., 's': ..., 'cte': ..., 'kmh': ..., 'link': ...}`.
        43열을 채우려면 원본이 필요하다. 미리 뽑은 값만 받으면 z·roll·pitch·
        가속도·bbox 를 채울 수 없다.

        `gap` 은 43열에 들어가지 않는다 — `rel_x` 가 같은 것을 더 정확히 담는다
        (경로 호길이 차이가 아니라 실제 종방향 거리다). 요약에만 쓴다.
        """
        if not self.ok:
            return
        try:
            self.tick += 1
            sus_state = (suspect or {}).get('state') or {}
            pat_state = (patrol or {}).get('state') or {}
            s = _block(sus_state)
            p = _block(pat_state)
            vs = sus_state.get('vehicle_state') or {}
            vp = pat_state.get('vehicle_state') or {}
            ext = ((sus_state.get('bounding_box') or {}).get('extent') or {})

            sus_kmh = (suspect or {}).get('kmh')
            pat_kmh = (patrol or {}).get('kmh')
            # yaw(5번째)를 미분해 만든 요레이트. PATROL 이 없는 틱은 이력에
            # 넣지 않는다 — 빈 상태의 yaw 0 을 넣으면 다음 틱이 튄다.
            sus_rate = self._yaw['sus'].update(t, s[5])
            pat_rate = (self._yaw['pat'].update(t, p[5])
                        if pat_state else None)
            rel_x, rel_y = relative(pat_state, sus_state)
            # 진행 방향 차이는 -180~180 으로 접는다. 접지 않으면 359 도와 -1 도가
            # 다른 값이 되어 사후 통계가 망가진다.
            rel_heading = (s[5] - p[5] + 180.0) % 360.0 - 180.0

            row = [
                _r(t, 3), '' if t_sim_us is None else int(t_sim_us),
                self.tick, stage or '',
                # PATROL
                _r(p[0]), _r(p[1]), _r(p[2]), _r(p[3]), _r(p[4]), _r(p[5]),
                _r(p[6]), _r(p[7]), _r(pat_kmh),
                _r(p[8]), _r(p[9]), _r(pat_rate, 4),
                _r(vp.get('throttle')), _r(vp.get('brake')), _r(vp.get('steer'), 4),
                _r((patrol or {}).get('s')), _r((patrol or {}).get('cte')),
                # SUSPECT
                _r(s[0]), _r(s[1]), _r(s[2]), _r(s[3]), _r(s[4]), _r(s[5]),
                _r(s[6]), _r(s[7]), _r(sus_kmh),
                _r(s[8]), _r(s[9]), _r(sus_rate, 4),
                _r((suspect or {}).get('s')), _r((suspect or {}).get('cte')),
                # extent 는 반치수이고 축이 (폭, 길이, 높이) 순이다. 실측 — G80 의
                # y*2=4.995 가 GetVehicleSpec 의 length 4.995 와 일치했고,
                # x*2=2.138 은 width 1.91 보다 크다(사이드미러 포함).
                _r(_x2(ext.get('y'))), _r(_x2(ext.get('x'))), _r(_x2(ext.get('z'))),
                # 상대량
                _r(rel_x), _r(rel_y), _r(math.hypot(rel_x, rel_y)),
                _r(None if (sus_kmh is None or pat_kmh is None)
                   else float(sus_kmh) - float(pat_kmh)),
                _r(rel_heading),
                # ── 시나리오 고유 ──
                '' if zone is None else zone,
                (suspect or {}).get('link') or '',
                _r((avoid or {}).get('offset'), 3),
                1 if (avoid or {}).get('blocked') else 0,
                _r((avoid or {}).get('speed_limit'), 3),
                _r((patrol_avoid or {}).get('offset'), 3),
                1 if (patrol_avoid or {}).get('blocked') else 0,
                _r((patrol_avoid or {}).get('speed_limit'), 3),
                _r((patrol_cmd or {}).get('target_kmh'), 2),
                _r((patrol_cmd or {}).get('throttle'), 3),
                _r((patrol_cmd or {}).get('brake'), 3),
                _r((suspect or {}).get('lane_offset')),
                (avoid or {}).get('overtake') or '',
                _r((avoid or {}).get('overtake_offset'), 3),
            ]
            self._writer.writerow(row)
            self.samples += 1
            self.last_t = t
            self._detect(t, sus_kmh, (suspect or {}).get('cte'))
            # **같은 틱 번호로 남긴다.** `tick` 이 두 파일을 잇는 열쇠이므로
            # 여기서 부르는 것이 계약이다 — 따로 부르면 순서가 어긋난 run 이
            # 생기고, 그것은 파일을 열어 보기 전에는 드러나지 않는다.
            if npcs:
                self._write_npcs(t, t_sim_us, npcs, pat_state, sus_state)
        except Exception:                      # noqa: BLE001
            pass

    # ── NPC 참값 ───────────────────────────────────────────
    def _open_npcs(self):
        """`npc_gt/gt.csv` 를 처음 쓸 때 연다. 열지 못하면 거짓.

        NPC 가 한 대도 없던 run 에는 이 파일이 아예 없다 — 있고 없음이 곧
        "주변 트래픽이 있었는가" 다 (`NPC_COLUMNS` 머리말).
        """
        if self._npc_writer is not None:
            return True
        try:
            folder = os.path.join(self.dir, 'npc_gt')
            os.makedirs(folder, exist_ok=True)
            self._npc_csv = io.open(os.path.join(folder, 'gt.csv'), 'w',
                                    encoding='utf-8', newline='')
            self._npc_writer = csv.writer(self._npc_csv)
            self._npc_writer.writerow(NPC_COLUMNS)
            return True
        except Exception:                      # noqa: BLE001 — 기록 실패로 주행을 막지 않는다
            self._npc_writer = None
            return False

    def _write_npcs(self, t, t_sim_us, npcs, pat_state, sus_state):
        """이번 틱의 NPC 를 한 대당 한 행씩. 실패는 삼킨다.

        `npcs` 는 `runtime/npc.py:observed` 가 만든 목록이다 — 사라진 차는 이미
        빠져 있고, 속도와 링크는 거기서 뽑아 온다.
        """
        if not self._open_npcs():
            return
        stamp = '' if t_sim_us is None else int(t_sim_us)
        pat_kmh = _kmh_of(pat_state)
        sus_kmh = _kmh_of(sus_state)
        pat_yaw = _block(pat_state)[5] if pat_state else None
        for npc in npcs:
            state = npc.get('state') or {}
            n = _block(state)
            ext = ((state.get('bounding_box') or {}).get('extent') or {})
            kmh = npc.get('kmh')
            # 요레이트는 차마다 이력이 따로다. yaw 를 미분해 만드는 것은
            # SUSPECT·PATROL 과 같은 까닭이다 (`_YawRate` 머리말).
            yaw = self._yaw.get(npc['id'])
            if yaw is None:
                yaw = self._yaw[npc['id']] = _YawRate()
            rate = yaw.update(t, n[5])
            rel_x, rel_y = relative(pat_state, state)
            sus_x, sus_y = relative(sus_state, state)
            # 진행 방향 차이는 -180~180 으로 접는다 (43열의 `rel_heading_deg` 와
            # 같은 규약). 접지 않으면 359도와 -1도가 다른 값이 된다.
            rel_heading = (None if pat_yaw is None
                           else (n[5] - pat_yaw + 180.0) % 360.0 - 180.0)
            self._npc_writer.writerow([
                _r(t, 3), stamp, self.tick,
                npc['id'], npc.get('slot') or '', npc.get('kind') or '',
                1 if npc.get('done') else 0,
                _r(n[0]), _r(n[1]), _r(n[2]), _r(n[3]), _r(n[4]), _r(n[5]),
                _r(n[6]), _r(n[7]), _r(kmh), _r(n[8]), _r(n[9]), _r(rate, 4),
                _r(_x2(ext.get('y'))), _r(_x2(ext.get('x'))), _r(_x2(ext.get('z'))),
                npc.get('link') or '',
                _r(rel_x), _r(rel_y), _r(math.hypot(rel_x, rel_y)),
                _r(None if (kmh is None or pat_kmh is None)
                   else float(kmh) - float(pat_kmh)),
                _r(rel_heading),
                _r(sus_x), _r(sus_y), _r(math.hypot(sus_x, sus_y)),
                _r(None if (kmh is None or sus_kmh is None)
                   else float(kmh) - float(sus_kmh)),
            ])
            self.npc_samples += 1

    def _detect(self, t, kmh, cte):
        """지령이 아니라 **실측**에서 이벤트를 재계산한다."""
        if kmh is not None:
            if self._prev is not None:
                dt = t - self._prev[0]
                if dt > 0.05:
                    accel = (kmh - self._prev[1]) / 3.6 / dt
                    if accel <= HARD_BRAKE_MPS2:
                        self.event(t, 'HARD_BRAKE', accel_x=round(accel, 2))
                    elif accel >= HARD_ACCEL_MPS2:
                        self.event(t, 'HARD_ACCEL', accel_x=round(accel, 2))
                    self._prev = (t, kmh)
            else:
                self._prev = (t, kmh)
        self._detect_swerve(t, cte)

    def _detect_swerve(self, t, cte):
        """경로 횡편차의 **왕복**을 본다 — 위 SWERVE_AMP_M 머리말의 근거.

        부호가 뒤집힐 때마다, 뒤집히기 전까지 벌어진 최대 편차(진폭)와 걸린
        시간을 본다. 진폭이 문턱을 넘고 창 안에 일어났으면 `SWERVE` 하나다.
        그것이 창 안에 `ZIGZAG_COUNT` 번 쌓이면 `ZIGZAG` 다.

        **근거를 이벤트에 같이 싣는다** (`amplitude`·`seconds`·`reversals`) —
        판정만 남기면 나중에 문턱을 바꿀 때 기존 run 을 다시 볼 수 없다.
        """
        if cte is None:
            return
        side = 0 if cte == 0.0 else (1 if cte > 0.0 else -1)
        if abs(cte) > abs(self._peak):
            self._peak = cte
        if abs(cte) <= SWERVE_AMP_M and abs(self._peak) <= SWERVE_AMP_M:
            # 아직 차선 중심 근처를 벗어나지 않았다. 왕복은 여기서 **나가는
            # 순간**부터 시작한 것으로 보므로, 나간 뒤에는 이 시각을 굳힌다 —
            # 굳히지 않으면 부호가 뒤집히는 표본(횡편차가 0 근처다)에서 다시
            # 갱신돼 경과가 늘 0 이 된다.
            self._calm_t = t
        if self._side == 0:                    # 첫 표본
            self._side, self._cross_t = side, t
            return
        if side == 0 or side == self._side:
            return

        # **언제부터 잰 왕복인가.** 이전 부호 반전부터만 재면, 그 앞에서 오래
        # 직진했을 때 첫 왕복이 늘 탈락한다 — 경과가 "직진한 시간" 이 되기
        # 때문이다(실측 `20260916-161409` 에서 13초가 나왔다). 차선 중심 근처를
        # 벗어난 시각이 더 나중이면 그것을 시작으로 본다.
        #   `or` 로 쓰면 안 된다 — 첫 표본의 0.0 이 falsy 다 (시험이 잡았다).
        swing = abs(self._peak)
        start = self._cross_t
        if self._calm_t is not None and (start is None or self._calm_t > start):
            start = self._calm_t
        elapsed = 0.0 if start is None else t - start
        self._side, self._cross_t, self._peak = side, t, cte
        if swing <= SWERVE_AMP_M or elapsed > SWERVE_WINDOW_S:
            # 미세한 흔들림이거나, 천천히 한 번 넘어간 것(정상 차로변경)이다
            return
        self.event(t, 'SWERVE', amplitude=round(swing, 2),
                   seconds=round(elapsed, 2))

        self._swerves.append(t)
        while self._swerves and t - self._swerves[0] > ZIGZAG_WINDOW_S:
            self._swerves.popleft()
        if len(self._swerves) < ZIGZAG_COUNT:
            return
        # 한 번 몰린 구간에서 매 표본 찍지 않는다. 창 하나에 하나만 남긴다.
        if self._zigzag_t is not None and t - self._zigzag_t < ZIGZAG_WINDOW_S:
            return
        self._zigzag_t = t
        self.event(t, 'ZIGZAG', reversals=len(self._swerves),
                   seconds=round(t - self._swerves[0], 2))

    # ── 이벤트 ─────────────────────────────────────────────
    def event(self, t, name, **fields):
        if not self.ok:
            return
        try:
            row = {'t': round(t, 3), 'event': name}
            row.update(fields)
            self._events.write(json.dumps(row, ensure_ascii=False) + '\n')
            self._events.flush()
        except Exception:                      # noqa: BLE001
            pass

    def flush(self):
        """버퍼를 비운다. **매 틱 부르지 않는다.**

        30 Hz 로 flush 를 걸면 디스크 I/O 가 제어 루프에 들어온다. 정상 종료와
        ABORT 는 `close()` 를 거치므로 그때 비워지고, 강제 종료에서만 버퍼에
        남은 몇 행을 잃는다. 검증기와 테스트가 주행 중 파일을 읽을 때 쓴다.
        """
        if not self.ok:
            return
        try:
            self._csv.flush()
            self._events.flush()
            if self._npc_csv is not None:
                self._npc_csv.flush()
        except Exception:                      # noqa: BLE001
            pass

    def close(self, summary=None):
        if not self.ok:
            return None
        try:
            if summary:
                # 마지막 샘플과 같은 시계다. `events.jsonl` 안에서 t 의 뜻이
                # 하나여야 구간을 잘라 쓸 수 있다.
                self.event(self.last_t, 'END', **summary)
            self._csv.close()
            self._events.close()
            if self._npc_csv is not None:
                self._npc_csv.close()
        except Exception:                      # noqa: BLE001
            pass
        self.ok = False
        return self.dir


def _kmh_of(state):
    """ActorState 의 속력 [km/h]. 없으면 None.

    `sim/client.py:speed_kmh` 와 같은 값이지만 **여기서 다시 뽑는다** — 기록기는
    시뮬레이터 모듈을 import 하지 않는다 (시뮬레이터 없이 시험할 수 있어야 한다).
    `velocity.x` 는 이 빌드에서 이미 km/h 다. 3.6 을 곱하지 않는다.
    """
    if not state:
        return None
    vel = state.get('velocity') or {}
    return None if vel.get('x') is None else float(vel['x'])


def _r(value, digits=3):
    return '' if value is None else round(float(value), digits)


def _x2(value):
    """반치수 → 전체 치수. 없으면 None 이라 빈칸이 된다."""
    return None if value is None else float(value) * 2.0
