# -*- coding: utf-8 -*-
"""시나리오 실행기 — 관리 페이지의 시작 버튼이 실제로 하는 일.

    기동  ① SUSPECT 스폰 · 경로 시작점에 배치 (링크 진행 방향으로)
          ② PATROL 을 추적 간격만큼 뒤에 배치
          ③ 기어 D · 물리 · 일시정지 해제 (gRPC)
          ④ 차량 제원 조회 (베껴 적지 않는다)
          ⑤ 환경 적용 후 되읽기
          ⑥ SUSPECT 경로 전달 · 주행 시작
          ⑦ 주행 루프

**순서가 틀리면 차가 엉뚱한 곳에서 출발한다.** 배치보다 주행 시작이 먼저면
SUSPECT 가 스폰 지점에서부터 달린다.

## SUSPECT 를 누가 어떻게 모는가

    transport='ros2'  suspect_driver 노드가 몬다 (기본). 경로를 ROS 2 로 보내고
                      enable 서비스를 부른다. 참값 AD 가 그 안에서 돈다
    transport='grpc'  이 실행기가 같은 참값 AD(`ad/driver.py`)를 직접 돌리고
                      gRPC 로 내보낸다. ROS 2 링크가 막혔을 때 쓰는 폴백이다

두 경로 모두 **같은 주행 로직**을 쓴다. 다른 것은 전송뿐이다. 그래서 전송이
바뀌어도 주행 데이터의 성격이 달라지지 않는다.

## PATROL

수집 모드에서만 이 실행기가 몬다. 시연 모드에서는 손대지 않는다 — 센서 기반 AD
스택이 ROS 2 로 몰고 있고, 두 주체가 같은 차에 제어를 넣으면 서로 싸운다.
"""
from __future__ import annotations

import collections
import io
import json
import math
import os
import queue
import subprocess
import sys
import threading
import time
import uuid

from ..ad import ObjectInfo, VehicleState, stoplines
from ..ad.driver import SuspectDriver
from ..mgeo.graph import cumulative_length, heading_at, lateral_offset, map_dir
from ..mgeo.lanes import LaneMap
from ..paths import (ENV_WIN_PYTHON, find_windows_python, is_wsl,
                     to_windows_path)
from ..sim import world as W
from ..sim.client import (SIMULATOR, SimClient, SimError, link_of, speed_kmh,
                          type_of, xy_of, yaw_of, z_of)
from . import config as cfgmod
from . import context as ctxmod
from .cues import CueRunner
from .demo_monitor import STAGE_LABELS, DemoMonitor
from .escorts import EscortTraffic, is_escort
from .lights import LightReader
from .npc import NpcTraffic, vehicle_id
from .patrol import PatrolFollower
from .signal_plan import SignalPlanRunner
from .signal_plan import resolve as resolve_signal_plan
from .recorder import Recorder
from .zones import ZoneRunner

# 이 속도 아래로 이만큼 지나면 "안 움직인다" 로 보고 원인을 알린다.
#   기어 D 크리핑이 2 km/h 쯤이라 그보다 낮게 잡는다.
STALL_KMH = 1.5
STALL_SEC = 15.0

# 경로에서 이만큼 벗어나면 주행을 끝낸다 [m].
#   없으면 차가 엉뚱한 데를 달리는 동안 루프가 영원히 돌고 기록만 쌓인다.
ABORT_OFFSET_M = 8.0

# 경로 끝 판정 [m]. 여기 들어오면 도착이다.
END_REACH_M = 2.0
# **참값 AD 는 마지막 점에 서지 못한다.** 마지막 점 1.8~2.9 m 앞에 멈춘다
# (실측 `runs/20260917-142704-batch-turn` — 교차로 회전 run 7개 전부). 도착을
# 거리로만 보던 판에서는 그 차이가 성패를 갈랐다: 1.8·1.9·2.1 m 는 끝났고
# 2.4·2.7·2.9 m 는 **다 온 차를 옆에 두고** 배치 시간 초과까지 루프가 돌았다
# (주행 26초 · 루프 95~106초). 그래서 끝 부근에서 멈춰 있으면 도착으로 본다.
END_NEAR_M = 8.0
END_STOP_SEC = 1.5

# 신호 색 읽기는 `runtime/lights.py` 로 옮겼다 — **차마다 한 벌씩** 들어야 해서다
#   (동행 차량, `runtime/escorts.py`). 주기와 포기 횟수도 거기 있다.

# 센서 캡처가 포트를 다 열 때까지 기다리는 한도 [s].
#   안 기다리면 프로세스가 뜨는 동안 나간 패킷이 사라져 주행 첫머리가 빈다.
#   넘겨도 주행은 시작한다 — 센서가 빈 run 이 되고 검증기가 그것을 잡는다.
CAPTURE_READY_SEC = 5.0

# 캡처가 요약을 쓰고 끝날 때까지 기다리는 한도 [s].
#   넘기면 강제 종료하고, 그러면 `capture_summary.json` 이 남지 않는다.
CAPTURE_STOP_SEC = 10.0

# PATROL 은 시뮬레이터가 처음 띄우는 Ego 다. **이름이 상황마다 다르다.**
#   UI 나 런처로 띄우면 'Ego', gRPC `Simulation/Start` 로 띄우면 `ego_setting.ego_id`
#   값(우리는 '0')이 된다. 하나로 박으면 한쪽에서 조용히 PATROL 을 못 찾고
#   추종이 통째로 건너뛰어진다 — 기록의 pat_* 열이 전부 비는 것으로만 드러난다.
PATROL_ID = ''          # 비우면 자동으로 찾는다
PATROL_CANDIDATES = ('Ego', '0', 'ego', 'EGO')
SUSPECT_ID = '1'

# SUSPECT 를 누가 모는가. **이 둘뿐이다.**
#   예전에는 'grpc' 가 아니면 전부 ROS 2 로 보냈다. 그래서 오타 하나가 조용히
#   전송을 바꿨다 — 2026-09-15 실측(`runs/20260915-154922-scenario`)에서
#   `suspect.transport:=grp` 가 gRPC 대신 ROS 2 를 타, MORAI ROS 2 채널이 없는
#   환경에서 아무도 SUSPECT 를 몰지 않았다. 두 차가 기어 D 크리핑(2 km/h)으로
#   33 초를 굴러간 기록만 남았다. 모르는 값이면 시작 전에 멈춘다.
TRANSPORTS = ('ros2', 'grpc')

# 시연 추적 — 힌트를 보낸 뒤 SUSPECT 참값 위치를 내보내는 간격(주행 루프 30 Hz 의 매 틱)과, 판단 대상과의 거리를 기록하는 간격 [s].
# 판단 · 제어가 이 위치를 **대상 자체로** 따라간다(S15P21A205-238) — 2 Hz 로는 제어가 0.5 s 묵은 자리를 속도로 밀어야 했다.
FIX_SEC = 0.03
MATCH_SEC = 1.0
# SUSPECT 속도 · 가속도는 **실제 시간 기준**으로 보낸다(_update_motion). 시뮬레이터가 주는 속도는 시뮬 1 초당 m 라,
# 시뮬레이터가 실시간보다 느리게 돌면(RTF 0.5~0.75 — 2026-09-27 시연 실행들) 실제 시간으로 재는 순찰 스택(GPS 스탬프 ·
# 제어 주기)보다 1.3~2 배 크게 나온다. 그대로 보냈더니 제어가 「SUSPECT 가 나보다 빠르다」로 보고 가속해 추돌했다(sc_test6 —
# 자차 5.9 m/s · SUSPECT 12.2 m/s 로 봤는데 실제로는 PATROL 이 더 빨랐다).
# **위치 차분은 쓰지 않는다** — 주행 루프가 밀리면(12~18 Hz) 같은 자리가 되풀이되다 한 번에 몰려 0.3 s 차분이 2.6~8.3 m/s ·
# ±14 m/s² 로 튀었다. 매끄러운 속도 필드에 RTF(창 안 실제 이동 거리 ÷ 속도 필드 적분)를 곱한다.
RTF_WINDOW_SEC = 2.0
RTF_MIN_M = 1.0                     # 창 안 속도 적분이 이만큼 안 되면(거의 섰다) RTF 를 새로 재지 않는다
ACCEL_DT_SEC = 0.1                  # 가속도 — 속력을 이 간격으로 차분하고 반씩 섞는다(30 Hz 차분은 튄다)
ACCEL_ALPHA = 0.5
# 참값 대상 번호 — eagleeye_common.suspect_fix.TRUTH_ID 와 같다. 이 모듈은 윈도우 파이썬에서도 돌아 거기를 못 읽는다.
TRUTH_ID = 900_000


class ScenarioRunner:
    """시나리오 한 번을 끝까지 돌린다. 스레드 하나가 주행 루프를 돈다."""

    def __init__(self, sim: SimClient, rate_hz=30.0, log=print,
                 suspect_transport='ros2', ros_bridge=None,
                 patrol_id=PATROL_ID, suspect_id=SUSPECT_ID,
                 signal_control=None):
        if suspect_transport not in TRANSPORTS:
            raise ValueError('모르는 SUSPECT 전송이다: %r. %s 중 하나여야 한다'
                             % (suspect_transport, ' · '.join(TRANSPORTS)))
        self.sim = sim
        self.rate = float(rate_hz)
        self.log = log
        self.transport = suspect_transport
        self.ros = ros_bridge          # set_path/enable 을 아는 객체. gRPC 모드면 None
        # 신호를 거는 객체(`runtime/signals.SignalControl`). 없으면 신호 계획이
        # 통째로 꺼진다 — 관리 페이지 없이 실행기만 쓰는 경우가 그렇다.
        self.signals = signal_control
        self.patrol_id = patrol_id
        self.suspect_id = suspect_id
        self.graph = None              # start() 가 받는다. 차선 정보를 읽는 데만 쓴다
        self.npcs = None               # NpcTraffic. 시나리오마다 새로 만든다
        self.escorts = None            # EscortTraffic. 우리가 모는 주변 차량

        # 시뮬레이터에 떠 있다고 **아는** 맵. 우리가 띄웠으면 그 이름이고,
        # 아직 모르면 None 이다. None 을 "맞다" 로 보면 안 된다 — `_map_check`.
        self.started_map = None
        self.lock = threading.RLock()
        self.thread = None
        self.stop_flag = threading.Event()
        self.finished = False          # 루프가 스스로 끝났는지 (경로 끝 · 실패)
        # 루프가 **왜** 끝났는지. 대량 수집이 run 하나의 성패를 이것으로 가른다 —
        # 로그만 남기면 사람이 읽어야 알 수 있고, 배치는 사람 없이 돈다.
        #   END(경로 끝) · ABORT_OFFSET(이탈) · SUSPECT_GONE · ERROR · STOPPED
        self.outcome = None
        self.recorder = None
        self.snapshot_data = {}
        self.error = None
        self.capture_proc = None       # 센서 캡처. 별도 프로세스다
        self.capture_log = None        # 캡처의 stderr. run 안에 남긴다
        # 시뮬 시계 — `gt.csv` 의 `t_sim_us` 와 센서 `.bin` 의 `host_epoch_ns` 를
        # 붙이는 기준이다. `_sim_time_us` 참고.
        self._clock_us = None
        self._clock_at = None
        self._last_sim_time_us = None
        # gRPC 폴백이 참값 AD 에 넘길 신호를 읽는다. **SUSPECT 전용 한 벌이다** —
        # 동행 차량은 저마다 따로 든다 (`runtime/lights.py` 머리말).
        self.lights = LightReader(sim, log=self.log, label='SUSPECT')
        # 신호 계획이 건 신호. 끝날 때 **이것만** 푼다 — 사람이 손으로 걸어 둔
        # 것까지 풀면 화면에서 고정해 둔 신호가 시나리오가 끝나는 순간 교차로
        # 주기로 돌아간다 (2026-09-24 Sangam 실측).
        self._plan_lights = []
        # 밖에서 들어온 차량 큐 신호 (`fire_external`). **웹 스레드가 넣고 주행
        # 루프가 뺀다.** 큐를 거치는 까닭은 `fire_external` 머리말에 있다.
        self._external = queue.Queue()
        # 시연 추적 힌트를 내보내는 손잡이 — dict 하나를 받는다(`scenario_node` 가 `/scenario/track_hint` 로 낸다).
        # **`self.ros` 와 따로 둔다.** gRPC 폴백(`suspect.transport:=grpc`)이면 `self.ros` 가 None 인데, 시연은
        # 그 모드로 돈다. None 이면 힌트를 못 보낸다(로그만 남긴다).
        self.hint_sink = None
        self.last_hint = None          # 마지막으로 보낸 힌트 — 관리 페이지 추적 카드가 보인다
        # 힌트를 보낸 뒤로 SUSPECT 참값 위치를 FIX_SEC 마다 내보내는 손잡이(`/scenario/suspect_fix`). 판단 · 제어가 쫓는
        # 트랙이 정말 SUSPECT 인지 이것으로 확인한다(eagleeye_common.suspect_fix). None 이면 보내지 않는다.
        self.fix_sink = None
        # 판단이 지금 쫓는 트랙 자리를 묻는 손잡이 — (상태 이름, 번호, x, y) 또는 None. 1 초마다 SUSPECT 와의 거리를
        # 기록에 남긴다(`TRACK_MATCH`) — 쫓은 차가 SUSPECT 였는지 주행 뒤에 숫자로 가린다.
        self.tracking_probe = None
        self._fix_sent_at = None
        self._match_at = None
        self._sus_hist = collections.deque()    # (t, x, y, 속도 필드 m/s) — RTF 를 재는 창(_update_motion)
        self._rtf = 1.0                 # 시뮬레이터가 실제 시간 1 초에 도는 시간 — 속도 · 가속도에 곱한다
        self._sus_vel = None            # 잰 (vx, vy) m/s — 실제 시간 기준
        self._sus_speed = None          # (t, 속력 m/s) — 가속도를 재는 직전 표본
        self._sus_accel = 0.0           # 거른 진행 방향 가속도 m/s²
        self._track_now = threading.Event()     # 관리 페이지 「지금 SUSPECT 추적」 — 다음 틱에 보낸다
        # 관제 표시 모의 AI(`runtime/demo_monitor.py`) — 프레임 dict 를 받는 손잡이(`scenario_node` 가
        # `/scenario/demo_monitor` 로 낸다). None 이면 모의 AI 를 돌리지 않는다(`demo_monitor:=true` 가 아닐 때).
        self.demo_sink = None
        self.demo = None                # 이번 주행의 DemoMonitor. 시작할 때 새로 만든다
        self._stage_now = queue.Queue()     # 관리 페이지 「의심 · 확정」 버튼 — 다음 틱에 올린다

    # ── 외부 신호 ───────────────────────────────────────────
    def fire_external(self, name):
        """밖에서 차량 큐를 켠다 (`EXTERNAL` 트리거). 시연 9~10단계의 진입점이다.

        지금은 관리 페이지 버튼이 부르고, 관제 연동이 붙으면 백엔드가 같은
        `/api/cue/fire` 를 부른다. 그래서 **여기서 gRPC 를 부르지 않는다.**
        부르는 쪽은 HTTP 핸들러 스레드인데, 그 스레드가 `SimClient` 락을 잡으면
        30 Hz 주행 루프의 제어 명령이 그만큼 밀린다 (`runtime/signals.py` 가
        읽기를 1 Hz 로 묶어 둔 것과 같은 까닭). 이름만 큐에 넣고 다음 틱에
        루프가 집어 간다.

        **주행 중이 아니면 버린다.** 쌓아 두면 다음 시나리오가 시작하자마자
        지난번 버튼이 발동한다.
        """
        name = str(name or '').strip()
        if not name:
            raise cfgmod.ConfigError('외부 신호 이름이 없다')
        if name not in cfgmod.EXTERNAL_NAMES:
            raise cfgmod.ConfigError('모르는 외부 신호다: %r' % (name,))
        if self.finished or self.thread is None or not self.thread.is_alive():
            return False
        self._external.put(name)
        return True

    def track_now(self):
        """관리 페이지 「지금 SUSPECT 추적」 — 다음 틱에 힌트를 보낸다. 주행 중이 아니면 False.

        `fire_external` 과 같은 까닭으로 여기서 보내지 않는다 — 웹 스레드에서 보내면 한 틱 전 SUSPECT 자리를
        써야 하고, 주행 루프는 이번 틱의 참값을 들고 있다.
        """
        if self.finished or self.thread is None or not self.thread.is_alive():
            return False
        self._track_now.set()
        return True

    def ai_stage_now(self, stage):
        """관리 페이지 「의심 · 확정」 — 다음 틱에 모의 AI 단계를 올린다. 주행 중이 아니거나 모의 AI 가 꺼졌으면 False."""
        if self.demo is None or self.finished or self.thread is None or not self.thread.is_alive():
            return False
        self._stage_now.put(stage)
        return True

    def demo_view(self):
        """추적 카드의 모의 AI 줄. 꺼져 있으면 None."""
        demo = self.demo
        return None if demo is None else demo.view()

    def _set_ai_stage(self, t, stage, source, zone=None):
        """모의 AI 단계를 올린다. 올렸으면 True — 이미 그 단계거나 모의 AI 가 꺼졌으면 False."""
        if self.demo is None:
            self.log('모의 AI 단계 %s — 모의 AI 가 꺼져 있다(demo_monitor:=true 로 띄워야 관제에 간다)'
                     % STAGE_LABELS.get(stage, stage))
            return False
        changed = self.demo.set_stage(stage)
        view = self.demo.view()
        self.recorder.event(t, 'AI_STAGE', stage=stage, source=source, zone=zone, changed=changed,
                            suspect=view['suspect'], score=view['score'])
        self.log('모의 AI %s — SUSPECT %s · 점수 %s (%s)'
                 % ('%s 단계로' % STAGE_LABELS[stage] if changed else '이미 %s 단계' % STAGE_LABELS[self.demo.stage],
                    view['suspect'] or '번호 전', '-' if view['score'] is None else view['score'],
                    '구간 %d 뒤' % (zone + 1) if zone is not None else source))
        return changed

    def _demo_tick(self, t, states, zone_type):
        """모의 AI 한 틱 — 눌린 단계 버튼을 먼저 받고, FRAME_SEC 마다 프레임을 내보낸다. 실패해도 주행을 끊지 않는다."""
        while True:
            try:
                stage = self._stage_now.get_nowait()
            except queue.Empty:
                break
            self._set_ai_stage(t, stage, 'manual')
        frame = self.demo.step(t, states, self.patrol_id, self.suspect_id, zone_type=zone_type,
                               rtf=self._rtf, suspect_velocity=self._sus_vel)
        if frame is None:
            return
        try:
            self.demo_sink(frame)
        except Exception as exc:                # noqa: BLE001 — 주행을 끊지 않는다
            self.log('모의 AI 프레임 보내기 실패: %s' % exc)

    def _send_track_hint(self, t, sus, source, zone=None):
        """SUSPECT 참값 위치로 시연 추적 힌트를 내보낸다. 보냈으면 True.

        속도 벡터는 진행 방향(yaw)과 속력으로 만든다 — 판단이 힌트를 받는 사이 SUSPECT 가 간 거리를 민다.
        """
        if sus is None:
            self.log('추적 힌트 — SUSPECT 가 없어 보내지 않았다')
            return False
        sx, sy = xy_of(sus)
        vx, vy, _ = self._motion(sus)           # 위치 변화 ÷ 실제 시간(MOTION_WINDOW_SEC 주석)
        v = math.hypot(vx, vy)
        hint = {'hint_id': uuid.uuid4().hex, 'x': round(sx, 2), 'y': round(sy, 2),
                'vx': round(vx, 2), 'vy': round(vy, 2),
                'sent_at': time.time(), 'zone': zone, 'source': source}
        if self.hint_sink is None:
            self.log('추적 힌트 — 보낼 곳이 없다(ROS 연결 없음). 판단 노드에 전하지 못했다')
            return False
        try:
            self.hint_sink(hint)
        except Exception as exc:                # noqa: BLE001 — 주행을 끊지 않는다
            self.log('추적 힌트 — 보내기 실패: %s' % exc)
            return False
        with self.lock:
            self.last_hint = dict(hint, t=round(t, 1))
        self.recorder.event(t, 'TRACK_HINT', source=source, zone=zone, x=hint['x'], y=hint['y'],
                            hint_id=hint['hint_id'])
        self.log('추적 힌트 보냄 — SUSPECT (%.1f, %.1f) · %.0f km/h · %s'
                 % (sx, sy, v * 3.6, '구간 %d 뒤' % (zone + 1) if zone is not None else source))
        return True

    def _update_motion(self, t, sus):
        """SUSPECT 속력 · 가속도를 **실제 시간 기준**으로 잰다 — 순찰 스택과 같은 시계다(RTF_WINDOW_SEC 주석).

        RTF = 창(RTF_WINDOW_SEC) 안 실제 이동 거리 ÷ 속도 필드 적분(실제 시간). 속력 = RTF × 속도 필드, 가속도 = RTF × 속도
        필드의 실제 시간 차분(거른 것 · 진행 방향 · 감속이 음수). 1 초 넘게 끊겼으면 처음부터 잰다. 매 틱 부른다.
        """
        if sus is None:
            return
        x, y = xy_of(sus)
        v_sim = speed_kmh(sus) / 3.6
        hist = self._sus_hist
        if hist and t - hist[-1][0] > 1.0:
            hist.clear()
            self._sus_speed, self._sus_accel, self._sus_vel = None, 0.0, None
        hist.append((t, x, y, v_sim))
        while len(hist) > 2 and hist[0][0] < t - RTF_WINDOW_SEC:
            hist.popleft()
        moved = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(hist, list(hist)[1:]))
        expected = sum(0.5 * (a[3] + b[3]) * (b[0] - a[0]) for a, b in zip(hist, list(hist)[1:]))
        if expected >= RTF_MIN_M:
            self._rtf = max(0.1, min(1.2, moved / expected))
        prev = self._sus_speed
        if prev is None:
            self._sus_speed = (t, v_sim)
        elif t - prev[0] >= ACCEL_DT_SEC:
            self._sus_accel += ACCEL_ALPHA * ((v_sim - prev[1]) / (t - prev[0]) - self._sus_accel)
            self._sus_speed = (t, v_sim)
        yaw = math.radians(yaw_of(sus))
        v = self._rtf * v_sim
        self._sus_vel = (v * math.cos(yaw), v * math.sin(yaw))

    def _motion(self, sus):
        """(vx, vy, 가속도) — _update_motion 이 잰 실제 시간 기준 값. 아직 없으면 시뮬레이터 속도(진행 방향 · 속력)로 채운다."""
        if self._sus_vel is not None:
            return self._sus_vel[0], self._sus_vel[1], self._rtf * self._sus_accel
        yaw = math.radians(yaw_of(sus))
        v = speed_kmh(sus) / 3.6
        return v * math.cos(yaw), v * math.sin(yaw), 0.0

    def _tracking_tick(self, t, sus, pat=None):
        """힌트를 보낸 뒤 — SUSPECT 위치를 FIX_SEC 마다 내보내고, MATCH_SEC 마다 판단 대상과의 거리를 기록한다.

        대상이 참값 대상(TRUTH_ID)이면 대상 자리가 곧 SUSPECT 라 거리 대신 **PATROL 과 SUSPECT 사이 거리**를 남긴다
        (`mode: truth` · `gap`) — 추적이 붙어 있었는지를 이것으로 가린다.
        """
        self._update_motion(t, sus)
        if self.last_hint is None or sus is None:
            return
        sx, sy = xy_of(sus)
        if self.fix_sink is not None and (self._fix_sent_at is None or t - self._fix_sent_at >= FIX_SEC):
            vx, vy, a = self._motion(sus)
            try:
                self.fix_sink({'x': round(sx, 2), 'y': round(sy, 2), 'vx': round(vx, 2), 'vy': round(vy, 2),
                               'a': round(a, 2), 'sent_at': time.time()})
            except Exception as exc:            # noqa: BLE001 — 주행을 끊지 않는다
                self.log('SUSPECT 위치 보내기 실패: %s' % exc)
            self._fix_sent_at = t
        if self.tracking_probe is not None and (self._match_at is None or t - self._match_at >= MATCH_SEC):
            self._match_at = t
            try:
                probe = self.tracking_probe()
            except Exception:                   # noqa: BLE001
                probe = None
            if probe is None:
                self.recorder.event(t, 'TRACK_MATCH', state=None, target=0, distance=None)
                return
            state, number, x, y = probe
            if number == TRUTH_ID:
                gap = None
                if pat is not None:
                    px, py = xy_of(pat)
                    gap = round(math.hypot(px - sx, py - sy), 2)
                self.recorder.event(t, 'TRACK_MATCH', state=state, target=number, mode='truth', gap=gap,
                                    suspect_x=round(sx, 2), suspect_y=round(sy, 2))
                return
            d = None if x is None else round(math.hypot(x - sx, y - sy), 2)
            self.recorder.event(t, 'TRACK_MATCH', state=state, target=number, distance=d,
                                target_x=None if x is None else round(x, 2),
                                target_y=None if y is None else round(y, 2),
                                suspect_x=round(sx, 2), suspect_y=round(sy, 2))

    def _drain_external(self):
        """이번 틱에 들어온 외부 신호 이름들. 큐를 비운다."""
        names = set()
        while True:
            try:
                names.add(self._external.get_nowait())
            except queue.Empty:
                return names

    # ── 기동 ────────────────────────────────────────────────
    def resolve_patrol(self):
        """PATROL 액터 id 를 찾는다. 못 찾으면 None.

        이름이 상황마다 다르므로(`PATROL_CANDIDATES` 참고) 후보를 훑고,
        그래도 없으면 SUSPECT 가 아닌 액터 하나를 집는다.
        """
        states = self.sim.states()
        if self.patrol_id and self.patrol_id in states:
            return self.patrol_id
        for name in PATROL_CANDIDATES:
            if name in states:
                return name
        # NPC 와 동행 차량은 후보에서 뺀다. 넣으면 PATROL 이 하나로 좁혀지지
        # 않아 못 찾고, 최악에는 **동행 차량을 PATROL 로 잡아** 그 차에 추종
        # 제어를 건다.
        others = [v for v in states
                  if v != self.suspect_id and not v.startswith('npc_')
                  and not is_escort(v)]
        return others[0] if len(others) == 1 else None

    def start(self, config, route, graph=None, suspect_route=None,
              run_dir=None, extra_meta=None, patrol_start=None):
        """관리 페이지가 부른다. 실패하면 예외를 올린다.

        `graph` 는 경로를 만든 `LinkGraph` 다. 차선 정보를 읽는 데만 쓴다 — 없으면
        회피 없이 달린다.

        `suspect_route` 가 있으면 **SUSPECT 는 그 경로를 탄다.** 옆 차선 주행
        시나리오가 이것으로 만들어진다 (`runtime/kinds.py`). 없으면 지금까지처럼
        두 차가 같은 경로를 탄다 — 수동 실행의 동작은 달라지지 않는다.

        `run_dir` 은 기록을 담을 **기준** 디렉터리다. 대량 수집이 배치 디렉터리를
        넘기면 그 아래에 run 이 쌓인다. `extra_meta` 는 `meta.json` 에 그대로
        합쳐진다 (배치 번호 · 의도 라벨 · run seed).
        """
        if self.thread and self.thread.is_alive():
            raise RuntimeError('이미 실행 중이다')
        self.finished = False
        self.outcome = None
        # 지난 시나리오의 추적 힌트 · 눌러 둔 버튼을 들고 가지 않는다.
        self.last_hint = None
        self._track_now.clear()
        while not self._stage_now.empty():
            self._stage_now.get_nowait()
        # 모의 AI 는 주행마다 새로 — 번호(TRACK-n) · 단계 · 점수를 지난 주행에서 들고 오지 않는다. 난수는 시나리오 seed.
        self.demo = DemoMonitor(seed=config.get('seed')) if self.demo_sink is not None else None
        self._fix_sent_at = self._match_at = self._sus_speed = self._sus_vel = None
        self._sus_accel, self._rtf = 0.0, 1.0
        self._sus_hist.clear()
        self.graph = graph
        # Run 경계에서 이전 시나리오의 기준시각을 재사용하지 않는다.
        self._clock_us = None
        self._clock_at = None
        self._last_sim_time_us = None
        # 지난 주행에서 읽은 신호는 뜻을 잃는다 (맵도 경로도 바뀔 수 있다).
        self.lights.reset()
        self._plan_lights = []

        points = route['points']
        if len(points) < 2:
            raise RuntimeError('경로에 점이 부족하다')
        cum = cumulative_length(points)
        # SUSPECT 경로. 없으면 기준 경로를 같이 탄다.
        sus_route = suspect_route or route
        sus_points = sus_route['points']
        if len(sus_points) < 2:
            raise RuntimeError('SUSPECT 경로에 점이 부족하다')
        sus_cum = cumulative_length(sus_points)
        mode = config.get('mode', cfgmod.MODE_COLLECT)
        gap = float(config['patrol']['gap_m'])
        map_name = config.get('map')

        # ⓪ 필요할 때만 맵을 띄운다. 로딩이 1~3분 걸려 매번 하면 반복 실행이 느려진다.
        #   현재 맵을 묻는 RPC 가 없으므로 **이 세션에서 우리가 띄운 맵**만 안다.
        #   남이 띄워 둔 맵이 config 와 다르면 알아낼 방법이 없다.
        self._ensure_simulation(map_name, points, config)

        found = self.resolve_patrol()
        if found and found != self.patrol_id:
            self.log('PATROL 을 id=%s 로 찾았다' % found)
            self.patrol_id = found
        elif not found:
            self.log('PATROL 을 찾지 못했다. 추종 없이 SUSPECT 만 달린다')

        # ① PATROL 은 경로 시작점에, SUSPECT 는 그 앞 gap 만큼.
        #
        #   **둘 다 경로 위에 놓는다.** 전에는 PATROL 을 시작점 뒤쪽 gap 만큼
        #   경로 밖에 놓았는데, 그 자리가 하필 경로가 나중에 지나는 곳이면
        #   호길이 투영이 그쪽으로 붙어 간격이 음수(-175 m)로 나왔다.
        #   collect_suspect.py 도 같은 이유로 PATROL 을 기준선 위에 두고
        #   SUSPECT 를 그 앞에 스폰한다.
        patrol_state = self.sim.states().get(self.patrol_id)
        ground_z = z_of(patrol_state) if patrol_state else 0.0

        # SUSPECT 는 **자기 경로에서** 추적 간격만큼 앞에 놓는다. 기준 경로에서
        # 잡으면 옆 차선 시나리오에서 차선 폭만큼 어긋난 곳에 놓여, 텔레포트
        # 직후 경로를 되찾느라 첫 구간이 망가진다.
        sus_index = self._index_at(sus_cum, min(gap, sus_cum[-1] * 0.5))
        sus_xy = sus_points[sus_index]
        sus_heading = heading_at(sus_points, sus_index)

        self._place_patrol(mode, patrol_state, points, ground_z, patrol_start)

        change = (suspect_route or {}).get('lane_change')
        self.log('SUSPECT 배치 — %s %.0f m 지점 (%.1f, %.1f) heading %.1f도'
                 % ('차선 변경 경로' if change else
                    '옆 차선 경로' if suspect_route else '경로',
                    sus_cum[sus_index], sus_xy[0], sus_xy[1], sus_heading))
        if change is not None:
            self.log('SUSPECT 는 경로 %.0f m 지점부터 %.0f m 에 걸쳐 %s 쪽으로 '
                     '차선을 바꾼다 — 링크 %s'
                     % (change['start_s'], change['length_m'],
                        change.get('side') or '?',
                        ' '.join(suspect_route['link_path'][:4])))
        elif suspect_route is not None:
            self.log('SUSPECT 는 %s 쪽 옆 차선을 탄다 — 링크 %s'
                     % (suspect_route.get('lane_side') or '?',
                        ' '.join(suspect_route['link_path'][:4])))
        suspect = W.spawn_suspect(
            self.sim, self.suspect_id,
            [sus_xy[0], sus_xy[1], ground_z], sus_heading, log=self.log)

        # ③ 지령을 받으면 굴러가는 상태로
        W.activate(self.sim, self.suspect_id, log=self.log)
        if mode == cfgmod.MODE_COLLECT and patrol_state is not None:
            W.activate(self.sim, self.patrol_id, log=self.log)

        # ③-a NPC 교통. SUSPECT 를 띄운 뒤에 놓는다 — 먼저 놓으면 SUSPECT 스폰이
        #      막혀 NOT_CREATE_OBJECT 가 나거나 조용히 안 만들어진다.
        self.npcs = NpcTraffic(self.sim, log=self.log)
        self.npcs.spawn(config.get('npcs') or [], ground_z=ground_z)
        self._report_cues(config)

        # ③-b 센서 확인 — 수집 모드의 목적이 이것이다. **붙이지는 않는다.**
        #     센서를 만드는 것은 ⓪ 의 `Simulation/Start` 뿐이고, 여기서는 결과만
        #     본다. `AddSensor` 로 붙이면 포트가 없어 0 패킷이 되는데, 목록에는
        #     나타나서 "붙었다" 로 잘못 읽힌다.
        if mode == cfgmod.MODE_COLLECT and patrol_state is not None:
            self._report_sensors()

        # ④ 제원은 조회해서 쓴다. 베껴 적으면 조용히 틀린다
        sus_spec = W.vehicle_spec(self.sim, self.suspect_id) or {}
        pat_spec = W.vehicle_spec(self.sim, self.patrol_id) or {}
        if sus_spec:
            self.log('SUSPECT 제원 — 축거 %.3f · 최대조향 %.3f도'
                     % (sus_spec.get('wheelbase', 0), sus_spec.get('max_steering', 0)))

        # ⑤ 환경
        applied = W.set_environment(
            self.sim, config['environment']['weather'],
            config['environment']['hour'], log=self.log)

        # ⑤-a 차선 정보. **SUSPECT 와 PATROL 이 같은 것을 쓴다** — 둘 다 이 경로를
        #     타므로 회피가 갈 수 있는 방향도 같다. 없으면 횡방향 회피가 꺼진다.
        lane_map = self._lane_map(route)
        # SUSPECT 가 다른 경로를 타면 차선 정보도 그 경로 것이어야 한다. 기준
        # 경로의 차선 허가를 보고 회피하면 이미 옆 차선에 있는 상태에서 또 한 칸
        # 옆으로 나간다.
        sus_lane_map = lane_map if suspect_route is None else self._lane_map(sus_route)

        # ⑤-a' 신호 정지선. SUSPECT 만 쓴다 — PATROL 은 제 신호 판정기가 있다
        #      (`eagleeye_control.driving.signal_gate`). 없으면 적색을 지나간다.
        sus_stop_lines = self._stop_line_map(sus_route, map_name)

        # ⑤-a″ 신호 계획. 발동 지점을 정지선에서 얻는다(`runtime/signal_plan`).
        signal_plan = self._signal_plan(config, sus_stop_lines)

        # ⑤-b 회피 시작 거리. **두 차에 같은 값을 내려보낸다** — 시작 시점이 갈리면
        #     PATROL 만 뒤늦게 급감속해 간격이 무너진다. 참값 AD 는 이 값을 점 개수로
        #     받으므로 경로 간격으로 환산한다 (맵·설정마다 간격이 다르다).
        avoid_start_m = float(config.get('avoid_start_m')
                              or cfgmod.DEFAULTS['avoid_start_m'])
        local_path_size = self._points_for(cum, avoid_start_m)
        self.log('회피 시작 거리 %.0f m (경로점 %d개)' % (avoid_start_m, local_path_size))

        # ⑥ SUSPECT 주행 준비
        driver = None
        if self.transport == 'grpc':
            driver = SuspectDriver(None, {
                'sampling_rate': self.rate,
                'max_velocity': config['suspect']['max_velocity_kmh'],
                'is_closed_path': False,
                'avoid': bool(config['suspect'].get('avoid', True)),
                # 느린 앞차 추월. 관리 페이지에 손잡이가 없어 기본이 켬이고,
                # 한 주행만 끄려면 MORAI_OVERTAKE=0 으로 띄운다.
                'overtake': bool(config['suspect'].get('overtake', True)),
                'local_path_size': local_path_size,
                **{k: v for k, v in sus_spec.items()},
            })
            # 차선 정보를 같이 넘겨야 회피·추월이 갈 수 있는 방향만 고른다.
            # 없으면 둘 다 꺼진다 (`ad/driver.py:set_path`). 정지선 지도도 마찬가지로
            # 없으면 신호 정지가 꺼진다 (`ad/stoplines.py`).
            driver.set_path(sus_points, is_closed_path=False, lane_map=sus_lane_map,
                            stop_line_map=sus_stop_lines)
            self.log('SUSPECT 를 이 노드가 gRPC 로 몬다 (ROS 2 폴백)')
            self.log('회피 %s · 추월 %s'
                     % ('켬' if driver.lattice_planner is not None else '끔',
                        '켬' if driver.overtake_planner is not None else '끔'))
        elif self.ros is not None:
            # 경로(`nav_msgs/Path`)에는 링크 id 를 실을 자리가 없어 회피·추월이
            # 꺼진다. 신호 정지는 링크 꼬리표를 파라미터로 따로 보내 살린다
            # (`ad/stoplines.pack`) — 받는 쪽이 정지선 지도를 스스로 만든다.
            self.ros.set_path(sus_points, config['suspect']['max_velocity_kmh'],
                              sus_spec, local_path_size=local_path_size,
                              route_links=sus_route.get('link_of_point'),
                              map_name=map_name)
            self.ros.enable(True)
            self.log('SUSPECT 경로를 ROS 2 로 보내고 주행을 켰다 (회피·추월 없음)')
        else:
            raise RuntimeError('SUSPECT 를 몰 방법이 없다 (ROS 연결도 gRPC 폴백도 없다)')

        # ⑥-a 동행 차량 — **우리가 모는 주변 차량** (`runtime/escorts.py`).
        #
        #     **맨 마지막에 띄운다.** NPC 스폰은 반경 6 m 의 `npc_*` 를 치우므로
        #     (`npc._clear_spot`) 먼저 놓으면 지워질 수 있고, 이쪽은 아무것도
        #     치우지 않으므로 나중에 놓아도 남의 차를 지우지 않는다. 신호 정지선
        #     정지선 지도는 **차마다 제 경로에서** 만든다 — SUSPECT 것을
        #     물려주면 남의 경로에서 잰 거리로 선다 (`escorts._stop_lines`).
        self.escorts = EscortTraffic(self.sim, graph=self.graph,
                                     rate_hz=self.rate, log=self.log)
        self.escorts.spawn(config.get('escorts') or [], ground_z=ground_z,
                           default_kmh=config['suspect']['max_velocity_kmh'])

        follower = None
        if mode == cfgmod.MODE_COLLECT and patrol_state is not None:
            avoid = bool(config['patrol'].get('avoid', True))
            follower = PatrolFollower(
                points, cum, gap,
                {
                    'max_speed_kmh': config['patrol']['max_speed_kmh'],
                    **{k: v for k, v in pat_spec.items()
                       if k in ('wheelbase', 'vehicle_length')},
                },
                avoid=avoid, lane_map=lane_map, sampling_rate=self.rate,
                avoid_start_m=avoid_start_m)
            # 횡방향 회피는 차선 정보가 있어야 돈다. 없으면 종방향(ACC)만 남아
            # 앞을 막은 차 앞에서 서기는 한다 — 그 차이를 로그로 구분해 둔다.
            self.log('PATROL 회피 %s' % (
                '켬' if avoid and lane_map is not None else
                '종방향만 (차선 정보가 없어 비껴가지 못한다)' if avoid else '끔'))
        else:
            self.log('시연 모드 — PATROL 은 센서 기반 AD 스택이 몬다. 손대지 않는다')

        self.recorder = Recorder(enabled=config.get('record', True),
                                 run_dir=run_dir)

        # context/ — 지도·센서 구성 스냅샷. **meta 보다 먼저** 채워서 무엇이
        # 빠졌는지를 meta 에 적는다. 조용히 빠지면 학습 단계에서야 드러난다.
        sensor_file = W.default_sensor_file()
        snapshot = ctxmod.write_all(
            self.recorder.dir,
            self.graph.dir if self.graph is not None else None,
            sensor_file, log=self.log) if self.recorder.ok else None

        meta_extra = {
            'mode': mode,
            # 주변 트래픽 명부. **무엇을 놓았고 무엇이 먹었는지**를 같이 남긴다 —
            # 경로·속도 지정이 안 먹은 run 은 NPC 가 제멋대로 달린 run 이고,
            # 기록에 그 구분이 없으면 사후에 가릴 수 없다 (`runtime/npc.py`).
            'npcs': self.npcs.roster() if self.npcs is not None else [],
            # 동행 차량 명부. NPC 와 **따로 남긴다** — 모는 주체가 달라 거동도
            # 다르고, `npc_gt/gt.csv` 에서는 `npc_kind` 로만 갈린다
            # (`runtime/escorts.py:observed`).
            'escorts': (self.escorts.roster()
                        if self.escorts is not None else []),
            'environment_applied': applied,
            'suspect_transport': self.transport,
            'vehicle_spec': {'suspect': sus_spec, 'patrol': pat_spec},
            'sim_build': self.sim.version(),
            'sampling_rate_hz': self.rate,
            'context': snapshot,
        }
        if suspect_route is not None:
            # SUSPECT 가 다른 경로를 탔다는 사실은 기록에 남아야 한다. 없으면
            # `sus_cte` 가 왜 자기 경로 기준인지 사후에 알 수 없다.
            meta_extra['suspect_route'] = {
                'lane_side': suspect_route.get('lane_side'),
                'links': suspect_route.get('link_path'),
                'bridge_links': suspect_route.get('bridge_links'),
                'length_m': round(suspect_route.get('length', 0.0), 2),
                # 차선 변경 유형에서만 채워진다 — **어디서 몇 m 에 걸쳐**
                # 바꿨는지가 남아야 `sus_cte` 의 움직임을 사후에 읽을 수 있다.
                'lane_change': change,
            }
        meta_extra.update(extra_meta or {})
        self.recorder.write_meta(config, route, meta_extra)

        # ⑦-a 센서 캡처. **수집 모드에서만** — 시연 모드에서는 PATROL 에 센서를
        # 붙이지도 않는다. 별도 프로세스라 여기서 실패해도 주행은 시작된다.
        # 대량 수집에서는 캡처를 끌 수 있다 — 초당 2 MB 라 100회면 12 GB 다.
        if mode == cfgmod.MODE_COLLECT and config.get('capture', True):
            self._start_capture()
        elif mode == cfgmod.MODE_COLLECT:
            self.log('센서 캡처를 끈 채 달린다 (설정). GT 만 남는다')

        # ⑦ 주행 루프
        self.stop_flag.clear()
        self.error = None
        self.thread = threading.Thread(
            target=self._loop,
            args=(points, cum, config, driver, follower, gap,
                  sus_points, sus_cum, suspect_route is not None, signal_plan),
            name='scenario-run', daemon=True)
        self.thread.start()
        return self.recorder.dir

    @staticmethod
    def _points_for(cum, metres):
        """경로에서 `metres` 를 덮는 점 개수. 간격은 맵·설정마다 다르다."""
        if not cum or len(cum) < 2 or cum[-1] <= 0:
            return 3
        spacing = cum[-1] / (len(cum) - 1)
        return max(3, int(round(float(metres) / max(spacing, 1e-3))))

    def _place_patrol(self, mode, patrol_state, points, ground_z, patrol_start=None):
        """PATROL 을 놓는다. 놓았으면 True.

        데이터 수집 — **SUSPECT 경로 시작점에.** 이 노드가 PATROL 을 몰고 간격도 경로 시작점 기준으로 잰다.

        실제 시연 — **순찰 경로의 출발 위치가 주어졌을 때만 거기에**(`patrol_start` — 관리 페이지 시작, 설정
        `patrol_route`). 관제에서 순찰을 시작할 때 관제 연동이 옮기는 자리와 같다. 주어지지 않으면 옮기지 않는다
        (S15P21A205-136) — 관제 연동이 부른 시작이 그렇다. 그 차는 순찰 스택이 이미 제 코스로 몰고 있어, 여기서
        옮기면 코스를 돌던 차가 순간이동해 관제 화면에서 튄다. SUSPECT 경로는 순찰 코스 위, 순찰차 앞쪽에 짠다.
        """
        if patrol_state is None:
            self.log('PATROL 이 없다. 배치를 건너뛴다')
            return False
        if mode == cfgmod.MODE_DEMO:
            if patrol_start:
                x, y = patrol_start['position']
                self.log('PATROL 배치 — 순찰 경로 %s 출발 위치 %.0f m 지점 (%.1f, %.1f) heading %.1f도'
                         % (patrol_start.get('route_code') or '?', patrol_start.get('start_m', 0.0),
                            x, y, patrol_start['heading_deg']))
                W.place(self.sim, self.patrol_id, [x, y, ground_z], patrol_start['heading_deg'])
                return True
            self.log('PATROL 은 옮기지 않는다 — 실제 시연은 순찰 스택이 제 코스를 돈다. SUSPECT 경로를 순찰 '
                     '코스 위에 짠다')
            return False
        self.log('PATROL 배치 — 경로 시작점 (%.1f, %.1f) heading %.1f도'
                 % (points[0][0], points[0][1], heading_at(points, 0)))
        W.place(self.sim, self.patrol_id,
                [points[0][0], points[0][1], ground_z], heading_at(points, 0))
        return True

    def _ensure_simulation(self, map_name, points, config):
        """맵·PATROL·센서가 맞지 않으면 시뮬레이션을 새로 시작한다.

        맵 로딩은 1~3분 걸린다. 이미 맞는 것이 떠 있으면 건너뛴다.
        `Simulation/Start` 는 PATROL(첫 Ego)을 만들면서 **센서도 함께 만든다.**

        **떠 있는 맵이 설정과 같은지는 `_map_check` 가 가린다.** 같다고 확인된
        것만 건너뛴다 — 다르거나 모르면 새로 시작한다.

        **센서가 모자란 것도 새로 시작할 사유다.** 수집 모드에서 센서가 없으면
        받을 것이 없는데, 그걸 되살릴 다른 수단이 없기 때문이다 — `AddSensor` 로
        만든 센서는 포트가 없어 한 패킷도 보내지 않는다 (`_sensor_gap` 참고).
        전에는 PATROL 만 보고 건너뛰어서, 센서가 사라진 채 54초를 달리고 GT 만
        남기는 일이 났다.
        """
        mode = config.get('mode', cfgmod.MODE_COLLECT)
        have_patrol = self.resolve_patrol() is not None
        missing = self._sensor_gap() if (have_patrol and mode == cfgmod.MODE_COLLECT) else []
        check = self._map_check(map_name)

        if have_patrol and check is True and not missing:
            self.log('맵 %s 가 떠 있다. 맵 로드를 건너뛴다%s'
                     % (map_name, '' if self.started_map else ' (차가 밟고 있는 링크로 확인했다)'))
            # 건너뛸 때도 진행 상태로 만든다. Simulation/Start 가 하던 일이라
            # 빼먹으면 정지된 시뮬에서 차가 안 움직이고 단서가 안 남는다.
            W.resume(self.sim, log=self.log)
            return

        if not have_patrol:
            why = '차량이 없다'
        elif check is False and self.started_map is not None:
            why = '맵이 %s 에서 %s 로 바뀐다' % (self.started_map, map_name)
        elif check is False:
            why = '떠 있는 맵이 %s 가 아니다' % map_name
        elif check is None:
            why = '떠 있는 맵이 %s 인지 확인할 수 없다' % map_name
        else:
            why = '센서가 모자라다 (%s)' % ' · '.join(
                t.replace('SENSOR_TYPE_', '') for t in missing)
        self.log('시뮬레이션을 새로 시작한다 — %s. 맵 로딩에 1~3분 걸린다' % why)
        self._start_simulation(map_name, points, config)
        if mode == cfgmod.MODE_COLLECT:
            self._report_sensors()

    def _start_simulation(self, map_name, points, config, retry=True):
        """`Simulation/Start` 로 맵을 올리고 **바뀌었는지 확인한다.**

        안 바뀌었으면 한 번은 내렸다 올린다. 이미 떠 있는 시뮬에 다른 맵으로
        Start 를 보내도 씬을 그대로 두는 빌드가 있기 때문이다. 그래도 아니면
        예외를 올린다 — 엉뚱한 맵에서 달린 run 은 좌표부터 틀려 쓸 수 없고,
        조용히 남으면 나중에 사람이 그걸 정상 데이터로 읽는다.
        """
        heading = heading_at(points, 0)
        W.start_simulation(
            self.sim, map_name, self.patrol_id or 'Ego',
            [points[0][0], points[0][1], 0.5], heading,
            sensor_setting_name=config.get('sensor_setting_name') or '',
            log=self.log)
        self.started_map = map_name
        # 방금 만든 차는 링크를 잡는 데 잠깐 걸린다. 몇 번 더 본다.
        if self._probe_map(map_name, tries=5, wait=1.0) is not False:
            return
        self.started_map = None
        if not retry:
            raise SimError(
                '맵이 %s 로 바뀌지 않았다. 시뮬레이터에서 직접 맵을 올린 뒤 다시 시작할 것'
                % map_name)
        self.log('맵이 바뀌지 않았다. 시뮬레이션을 내리고 다시 올린다')
        W.stop_simulation(self.sim, log=self.log)
        self._start_simulation(map_name, points, config, retry=False)

    # ── 떠 있는 맵 가리기 ──────────────────────────────────
    #
    # 현재 맵을 묻는 RPC 는 없다. 대신 **차가 밟고 있는 MGeo 링크 id** 가 상태에
    # 같이 온다 (`ActorState.vehicle_state.current_link_info`, `gt.csv` 의
    # `sus_link` 가 그 값이다). 링크 id 는 맵마다 다르므로 그것으로 가린다.
    def _map_check(self, map_name):
        """떠 있는 맵이 `map_name` 인가 — True · False · None(모름).

        **모르는 것을 맞다고 보면 안 된다.** 전에는 우리가 띄운 기억이 없으면
        맞다고 보고 넘어가서, 관리 페이지에서 맵을 바꿔도 이전 맵에서 그대로
        달렸다 (사용자 보고 2026-09-17). 노드를 새로 띄운 뒤 첫 시작이 늘
        그랬다.
        """
        if self.started_map is not None:
            return self.started_map == map_name
        return self._probe_map(map_name)

    def _probe_map(self, map_name, tries=1, wait=0.0):
        """차가 밟고 있는 링크로 맵을 가린다. 근거가 없으면 None.

        `self.graph` 가 그 맵의 MGeo 다 — 다른 맵의 것이면 비교할 수 없다.
        """
        graph = self.graph
        if graph is None or getattr(graph, 'map_name', None) != map_name:
            return None
        for step in range(max(1, int(tries))):
            try:
                states = self.sim.states()
            except Exception:                   # noqa: BLE001 — 로딩 중 실패는 정상
                return None
            if not states:
                return None                     # 차가 없다. 가릴 근거가 없다
            seen = [lid for lid in (link_of(s) for s in states.values()) if lid]
            if seen:
                if any(lid in graph.links for lid in seen):
                    return True
                self.log('차가 밟고 있는 링크가 %s 에 없다 — %s'
                         % (map_name, ' '.join(sorted(set(seen))[:3])))
                return False
            if wait > 0 and step + 1 < tries:
                time.sleep(wait)
        return None

    def _sensor_gap(self):
        """수집에 필요한데 PATROL 에 없는 센서 타입. 전부 있으면 빈 목록.

        구성 파일을 못 읽으면 판단하지 않는다(빈 목록) — 파일이 없다고 맵을 다시
        로드해 봤자 나아지지 않는다.
        """
        path = W.default_sensor_file()
        if not path:
            return []
        try:
            want = {s['type'] for s in W.load_sensor_config(path)
                    if s['type'] in W.CAPTURE_TYPES}
        except Exception:                   # noqa: BLE001
            return []
        vid = self.resolve_patrol() or self.patrol_id
        return sorted(want - set(W.attached_types(self.sim, vid)))

    def _report_sensors(self):
        """센서가 실제로 붙었는지 보고한다. **없으면 사람이 할 일을 알려 준다.**

        `Simulation/Start` 가 센서를 만드는 것은 **시뮬레이터가 센서 구성을 들고
        있을 때뿐이다.** 그 구성은 MORAI GUI 의 센서 편집 화면에서 JSON 을 한 번
        불러와야 생긴다 — gRPC 로는 넣을 수 없다 (2026-09-16 실측:
        `Sensor/LoadSensorFile` 은 SUCCESS 를 돌려주고도 센서를 지웠고,
        `AddSensor` 는 포트 없는 센서를 만들어 0 패킷이었다).

        그래서 여기서 막지 않고 **경고만 하고 주행은 보낸다.** GT 만 있는 run 도
        Oracle 실험에는 쓸모가 있고, 무엇이 빠졌는지는 기록에 남는다.
        """
        missing = self._sensor_gap()
        vid = self.resolve_patrol() or self.patrol_id
        have = W.attached_types(self.sim, vid)
        if not missing:
            self.log('PATROL 센서 %d개 확인' % len(have))
            return
        self.log('센서가 없다 (%s). **MORAI 센서 편집 화면에서 %s 를 불러온 뒤 '
                 '다시 시작할 것** — 이대로 달리면 GT 만 남는다'
                 % (' · '.join(t.replace('SENSOR_TYPE_', '') for t in missing),
                    os.path.basename(W.default_sensor_file() or 'sensor_revise.json')))

    # ── 주행 루프 ───────────────────────────────────────────
    def _loop(self, points, cum, config, driver, follower, gap,
              sus_points=None, sus_cum=None, own_path=False, signal_plan=None):
        """주행 루프.

        **두 경로를 구분해 투영한다.** SUSPECT 가 옆 차선을 탈 때 무엇을 어느
        경로에서 재는지가 갈린다.

            주입 구간 · 추적 간격   기준(PATROL) 경로 — 사람이 찍은 경로이고
                                    간격 제어가 pat_s 와 같은 축에서 재야 한다
            진행 · 경로 이탈 · cte  SUSPECT 자기 경로 — 그 차가 따라가는 길이다

        한 경로에서 다 재면 옆 차선 주행이 3.5 m 상시 이탈로 읽히거나(이탈 판정),
        차선 유지 오차가 차선 폭에 묻힌다(cte).
        """
        zones = ZoneRunner(config.get('zones') or [])
        plans = SignalPlanRunner(signal_plan or [])
        cues = CueRunner(config.get('cues') or [])
        period = 1.0 / self.rate
        t0 = time.monotonic()
        last = t0
        if sus_points is None:
            sus_points, sus_cum, own_path = points, cum, False
        # SUSPECT 의 s 추적 전용. 자기 경로용과 기준 경로용을 따로 둔다.
        sus_follower = PatrolFollower(sus_points, sus_cum, 0.0)
        base_follower = (PatrolFollower(points, cum, 0.0) if own_path
                         else sus_follower)

        stalled_since = None
        end_stop_since = None           # 경로 끝 부근에서 멈춘 시각
        patrol_blocked = False          # 직전 틱에 PATROL 이 막혀 있었는가
        try:
            while not self.stop_flag.is_set():
                now = time.monotonic()
                dt = now - last
                last = now
                t = now - t0

                states = self.sim.states(timeout=1.0)
                sus = states.get(self.suspect_id)
                pat = states.get(self.patrol_id)
                if sus is None:
                    self.log('SUSPECT 가 사라졌다. 주행을 멈춘다')
                    self.outcome = 'SUSPECT_GONE'
                    break

                sx, sy = xy_of(sus)
                sus_kmh = speed_kmh(sus)
                sus_s, sus_index = sus_follower.project(sx, sy)
                # 기준 경로 위의 위치 — 구간 판정과 간격 제어가 쓴다
                base_s, base_index = ((sus_s, sus_index) if not own_path
                                      else base_follower.project(sx, sy))
                lane_offset = (lateral_offset(points, base_index, (sx, sy))
                               if own_path else None)

                # SUSPECT — gRPC 폴백일 때만 여기서 몬다
                if driver is not None:
                    control, _local = driver.execute(
                        VehicleState(sx, sy, math.radians(yaw_of(sus)), sus_kmh / 3.6),
                        self._objects(states), self._traffic_light(driver, sx, sy))
                    W.control(self.sim, self.suspect_id,
                              throttle=control.accel, brake=control.brake,
                              steer_rad=control.steering_angle)

                # NPC 도착 감시 — 목적지에 닿았으면 정차하거나 사라진다
                npcs = None
                if self.npcs is not None:
                    for done in self.npcs.step(states):
                        self.log('NPC %s 도착 (%.1f m, %.1f km/h) — %s'
                                 % (done['id'], done['distance'],
                                    done['speed_kmh'], done['action']))
                        self.recorder.event(t, 'NPC_ARRIVED', **done)
                    # **도착 감시 뒤에 모은다.** 이번 틱에 도착한 차는 아직
                    # 상태가 있고, `done` 이 선 채로 한 행 남는다 — 어느 틱에
                    # 멈췄는지가 기록에서 끊기지 않는다.
                    npcs = self.npcs.observed(states)

                # 동행 차량 — **여기서 몬다.** SUSPECT 와 같은 참값 AD 한 주기씩이고
                # (`runtime/escorts.py`), 기록에는 NPC 와 같은 줄로 들어간다.
                if self.escorts is not None:
                    for done in self.escorts.step(states):
                        self.log('동행 차량 %s 도착 (%.1f m, %.1f km/h) — 정차'
                                 % (done['id'], done['distance'], done['speed_kmh']))
                        self.recorder.event(t, 'ESCORT_ARRIVED', **done)
                    seen = self.escorts.observed(states)
                    if seen:
                        npcs = (npcs or []) + seen

                # 이상주행 주입 — 경로상 위치로 판정한다
                shot = zones.step(base_s)
                if shot is not None:
                    W.inject(self.sim, self.suspect_id, shot['situation'],
                             shot['magnitude'], shot['duration'])
                    if self.demo is not None:
                        self.demo.pulse()
                    self.recorder.event(t, 'INJECT', zone=shot['index'],
                                        type=shot['type'],
                                        magnitude=round(shot['magnitude'], 3),
                                        duration=shot['duration'],
                                        s=round(shot['s'], 1))

                # 신호 계획 — 주입과 같은 자로 잰다(경로상 위치)
                order = plans.step(base_s, sus_kmh)
                if order is not None:
                    self._run_signal_order(t, order)

                # 차량 큐 — **신호 계획 뒤에 둔다.** `AFTER_SIGNAL` 트리거가
                # 이번 틱의 `order` 를 보기 때문이다. 순서가 뒤집히면 한 틱
                # 늦는 게 아니라 영영 안 걸린다 (`runtime/cues.py`).
                # 구간 빠져나옴(`zones.exited`)은 위에서 주입을 판정한 이번 틱의 것이다 — 그 틱에만 있다.
                cue = cues.step(base_s, sus_kmh, order, self._drain_external(),
                                zone_exits=zones.exited)
                if cue is not None:
                    self._run_cue(t, cue, sus)
                if self._track_now.is_set():
                    self._track_now.clear()
                    self._send_track_hint(t, sus, 'manual')
                self._tracking_tick(t, sus, pat)
                if self.demo is not None:
                    # 속도는 _tracking_tick 이 이번 틱에 잰 실제 시간 기준 값을 쓴다 — 그래서 그 뒤에 둔다.
                    self._demo_tick(t, states, None if zones.active is None
                                    else (config.get('zones') or [])[zones.active].get('type'))

                # PATROL — 수집 모드에서만
                pat_s, pat_gap, pat_avoid, pat_cmd = None, None, None, None
                if follower is not None and pat is not None:
                    px, py = xy_of(pat)
                    cmd = follower.step(
                        (px, py, yaw_of(pat), speed_kmh(pat)), base_s, sus_kmh, dt,
                        # 따라갈 차를 장애물로 보면 안 된다. 자기 자신도 뺀다 —
                        # 안 빼면 제 위치에 장애물이 있다고 보고 급제동한다.
                        objects=self._objects(states, self.patrol_id,
                                              self.suspect_id))
                    W.control(self.sim, self.patrol_id,
                              throttle=cmd['throttle'], brake=cmd['brake'],
                              steer_rad=cmd['steer_rad'])
                    pat_s, pat_gap, pat_avoid, pat_cmd = (
                        cmd['s'], cmd['gap'], cmd['avoid'], cmd)
                    # 비껴갈 곳이 없어진 순간만 남긴다. 매 틱 남기면 30 Hz 로 쌓인다.
                    blocked = bool((pat_avoid or {}).get('blocked'))
                    if blocked != patrol_blocked:
                        patrol_blocked = blocked
                        self.recorder.event(t, 'PATROL_BLOCKED', blocked=blocked,
                                            gap=round(pat_gap, 1))
                        if blocked:
                            self.log('PATROL 이 비껴갈 곳을 찾지 못했다. '
                                     '감속으로 버틴다 (간격 %.0f m)' % pat_gap)

                self._record(t, sus, pat, sus_s, pat_s, pat_gap, gap,
                             zones.active,
                             avoid=self._avoid_state(driver),
                             patrol_avoid=pat_avoid, patrol_cmd=pat_cmd,
                             points=points, sus_index=sus_index,
                             pat_index=(None if pat_s is None
                                        else follower._index_at(pat_s)),
                             t_sim_us=self._sim_time_us(now),
                             sus_points=sus_points, lane_offset=lane_offset,
                             npcs=npcs, cues=cues.summary())

                # 지령을 보내는데도 안 움직이면 원인을 짚어 준다. 이 조합은 실제로
                # 자주 난다 — 시뮬 재시작 뒤 Network Settings 를 다시 Load·Connect
                # 하지 않으면 ROS 2 채널이 없어 명령이 어디에도 닿지 않는다.
                if sus_kmh < STALL_KMH:
                    if stalled_since is None:
                        stalled_since = now
                    elif now - stalled_since > STALL_SEC:
                        self._warn_stalled()
                        stalled_since = now + STALL_SEC     # 다시 알리기까지 두 배
                else:
                    stalled_since = None

                # 경로 끝에 닿으면 끝난다 (SUSPECT 자기 경로 기준)
                remain = sus_cum[-1] - sus_s
                if remain <= END_REACH_M:
                    self.log('경로 끝에 도달했다')
                    self.outcome = 'END'
                    break

                # **참값 AD 는 마지막 점 앞에 선다.** 끝 부근에서 멈춰 있으면
                # 도착으로 본다 — 거리만 보면 다 온 차를 두고 루프가 시간
                # 초과까지 돈다 (위 END_NEAR_M 의 실측).
                if remain <= END_NEAR_M and sus_kmh < STALL_KMH:
                    if end_stop_since is None:
                        end_stop_since = now
                    elif now - end_stop_since >= END_STOP_SEC:
                        self.log('경로 끝 %.1f m 앞에서 멈췄다. 도착으로 본다'
                                 % remain)
                        self.recorder.event(t, 'END_NEAR',
                                            remain=round(remain, 2))
                        self.outcome = 'END'
                        break
                else:
                    end_stop_since = None

                # 경로를 크게 벗어나면 끝낸다. 안 그러면 차가 엉뚱한 데를 달리는 동안
                # 루프가 영원히 돌고 기록만 쌓인다.
                off = math.dist(sus_points[sus_follower._index_at(sus_s)], (sx, sy))
                if off > ABORT_OFFSET_M:
                    self.log('경로에서 %.1f m 벗어났다. 주행을 멈춘다' % off)
                    self.recorder.event(t, 'ABORT', reason='경로 이탈',
                                        offset=round(off, 2))
                    self.outcome = 'ABORT_OFFSET'
                    break

                sleep = period - (time.monotonic() - now)
                if sleep > 0:
                    time.sleep(sleep)
        except Exception as exc:                # noqa: BLE001 — 화면에 그대로 띄운다
            self.error = '%s: %s' % (type(exc).__name__, exc)
            self.log('주행 루프 실패 — %s' % self.error)
            self.outcome = 'ERROR'
        finally:
            if self.outcome is None:
                # 루프를 밖에서 세웠다 (종료 버튼 · 배치의 시간 초과)
                self.outcome = 'STOPPED'
            self.finished = True
            self._shutdown()

    def _warn_stalled(self):
        """SUSPECT 가 지령을 받고도 안 움직일 때 볼 곳을 알려준다."""
        if self.transport == 'grpc':
            self.log('SUSPECT 가 %.0f초째 거의 멈춰 있다. 기어 D · 물리 · 제어모드를 '
                     '확인할 것' % STALL_SEC)
        else:
            self.log('SUSPECT 가 %.0f초째 거의 멈춰 있다. ROS 2 제어가 닿지 않는 것으로 '
                     '보인다 — 시뮬레이터 Network Settings 를 Load 후 Connect 하고, '
                     '`ros2 topic list | grep ego_2` 로 채널이 있는지 볼 것' % STALL_SEC)

    def _lane_map(self, route):
        """경로점 번호 -> 차선 정보. 만들지 못하면 None 이고 회피가 꺼진다.

        경로를 만든 `graph.route_between` 이 점마다 링크 id 를 같이 준다. 좌표로
        링크를 되찾는 방법은 못 쓴다 — 회피로 벌어져 있으면 옆 차선을 가리킨다.
        """
        labels = route.get('link_of_point')
        if not labels or self.graph is None:
            self.log('경로에 차선 정보가 없다. 회피 없이 달린다')
            return None
        try:
            return LaneMap(labels, self.graph.links,
                           is_closed=bool(route.get('closed')))
        except Exception as exc:                # noqa: BLE001 — 회피는 없어도 달린다
            self.log('차선 정보를 만들지 못했다 (%s). 회피 없이 달린다' % exc)
            return None

    def _stop_line_map(self, route, map_name):
        """경로 위 정지선. 만들지 못하면 None 이고 신호 정지가 꺼진다.

        차선 정보와 같은 재료를 쓴다 — 점마다의 링크 id 다. 다른 것은 정지선
        폴리라인과 신호-링크 대응을 맵 폴더에서 더 읽는다는 점뿐이다
        (`ad/stoplines.build`).
        """
        labels = route.get('link_of_point')
        if not labels:
            self.log('경로에 링크 정보가 없다. 신호를 지키지 않고 달린다')
            return None
        folder = self.graph.dir if self.graph is not None else map_dir(map_name)
        try:
            smap = stoplines.build(folder, route['points'], labels,
                                   is_closed=bool(route.get('closed')))
        except Exception as exc:                # noqa: BLE001 — 신호는 없어도 달린다
            self.log('정지선을 찾지 못했다 (%s). 신호를 지키지 않고 달린다' % exc)
            return None
        if not smap.stop_lines:
            self.log('경로 위에 정지선이 없다. 신호 정지는 일어나지 않는다')
        else:
            self.log('경로 위 정지선 %d 곳 — %s'
                     % (len(smap.stop_lines),
                        ' · '.join('%.0f m' % line.s for line in smap.stop_lines[:6])))
        return smap

    def _signal_plan(self, config, stop_line_map):
        """계획에 발동 지점을 채운다. 걸 수 없으면 빈 목록.

        신호를 **거는 쪽이 없으면 계획도 없다.** 관리 페이지 없이 실행기만 쓰는
        경우(테스트 · 스크립트)가 그렇다 — 조용히 건너뛰지 않고 까닭을 남긴다.
        """
        plans = config.get('signal_plan') or []
        if not plans:
            return []
        if self.signals is None:
            self.log('신호를 걸 수단이 없어 신호 계획 %d개를 건너뛴다' % len(plans))
            return []
        seated = resolve_signal_plan(plans, stop_line_map)
        live = [p for p in seated if p.get('s_trigger') is not None]
        for plan in seated:
            if plan.get('s_trigger') is None:
                self.log('신호 계획을 건너뛴다 — 경로 위에 %s 의 정지선이 없다'
                         % plan['lights'][0]['id'])
                continue
            back = ('%s 뒤 %.0f초에 되돌린다'
                    % ('정지' if plan['from_stop'] else '발동', plan['hold_sec'])
                    if plan.get('timer', True)
                    else '되돌리지 않는다 (타이머 끔) — 시나리오가 끝날 때 풀린다')
            self.log('신호 계획 — %s 를 %.0f m 지점에서 걸고 (정지선 %.0f m) %s'
                     % (' · '.join(light['id'] for light in plan['lights']),
                        plan['s_trigger'], plan['s_stop_line'], back))
        # **색 읽기를 켜지 않는다.** 붙들기는 화면과 무관하게 돌고
        # (`runtime/signals` 머리말), 읽기는 제어기 한 바퀴만큼 `SimClient` 락을
        # 잡는다 — Sangam 은 교차로 51곳이라 한 바퀴가 30 Hz 루프의 여러 틱을
        # 먹는다. 색을 보고 싶으면 화면에서 `신호 제어` 모드를 켜면 된다.
        return live

    def _run_signal_order(self, t, order):
        """계획이 내린 지시를 실제로 건다. 실패해도 주행을 끊지 않는다."""
        done = []
        for light in order['lights']:
            try:
                self.signals.set(light['id'], light['color'])
            except Exception as exc:            # noqa: BLE001 — 한 신호가 죽어도 나머지는 건다
                self.log('신호 %s 를 걸지 못했다 — %s' % (light['id'], exc))
                continue
            done.append(light['id'])
            if light['id'] not in self._plan_lights:
                self._plan_lights.append(light['id'])
        self.recorder.event(t, 'SIGNAL', plan=order['index'], phase=order['phase'],
                            lights=' '.join(done), s=round(order['s'], 1),
                            waited=order.get('waited'),
                            timed_out=bool(order.get('timed_out')))
        if order['phase'] == 'RED':
            self.log('신호 계획 발동 — %s 를 적색으로 (%.0f m 지점)'
                     % (' · '.join(done), order['s']))
        elif order.get('timed_out'):
            self.log('신호 계획 복귀 — %s (SUSPECT 가 서지 않아 상한에서 되돌렸다)'
                     % ' · '.join(done))
        else:
            self.log('신호 계획 복귀 — %s 를 진행 신호로' % ' · '.join(done))

    def _report_cues(self, config):
        """걸린 차량 큐를 알리고, **대상이 실제로 떴는지 지금 짚는다.**

        스폰 지점이 막히면 시뮬레이터가 성공을 돌려주고도 차를 안 만든다
        (`runtime/npc.py` 머리말). 그 차를 기다리는 큐는 주행 중에 조용히
        아무 일도 못 하는데, 그때는 이미 늦다 — 시작 직후라면 다시 시작하면 된다.
        """
        cues = config.get('cues') or []
        if not cues:
            return
        missing = sorted({vehicle_id(c['target']) for c in cues
                          if c['target'] is not None
                          and self.npcs.car(vehicle_id(c['target'])) is None})
        self.log('차량 큐 %d개 — %s' % (
            len(cues),
            ' · '.join('%d:%s %s' % (i + 1,
                                     cfgmod.CUE_TRIGGERS[c['trigger']]['label'],
                                     cfgmod.CUE_ACTIONS[c['action']]['label'])
                       for i, c in enumerate(cues))))
        if missing:
            self.log('**큐가 기다리는 차가 안 떴다 — %s.** 그 큐는 발동해도 '
                     '아무 일도 하지 않는다' % ' · '.join(missing))

    def _run_cue(self, t, cue, sus=None):
        """차량 큐가 내린 지시를 실제로 건다. 실패해도 주행을 끊지 않는다.

        **먹었는지를 기록에 남긴다.** 안 먹은 명령이 성공으로 적히면 나중에
        장면이 안 나온 까닭을 기록에서 찾을 수 없다 — 지금까지 NPC 지령이
        `meta.json` 에 `routed`·`speed_limited` 로 남아 온 것과 같은 규약이다.

        `TRACK_SUSPECT` 는 NPC 가 아니라 SUSPECT(`sus` — 이번 틱 상태)에 건다.
        """
        action, ok = cue['action'], False
        if action in cfgmod.CUE_AI_STAGES:
            ok = self._set_ai_stage(t, cfgmod.CUE_AI_STAGES[action], 'cue', cue.get('zone'))
            self.recorder.event(t, 'CUE', cue=cue['index'], target='SUSPECT',
                                action=action, trigger=cue['trigger'],
                                s=round(cue['s'], 1) if cue['s'] is not None else None,
                                waited=cue.get('waited'), ok=ok)
            return
        if action == 'TRACK_SUSPECT':
            ok = self._send_track_hint(t, sus, 'cue', cue.get('zone'))
            self.recorder.event(t, 'CUE', cue=cue['index'], target='SUSPECT',
                                action=action, trigger=cue['trigger'],
                                s=round(cue['s'], 1) if cue['s'] is not None else None,
                                waited=cue.get('waited'), ok=ok)
            self.log('차량 큐 %d — SUSPECT 추적 %s (%s · 사건 뒤 %.1f초)'
                     % (cue['index'] + 1, '지시' if ok else '실패',
                        cfgmod.CUE_TRIGGERS[cue['trigger']]['label'], cue.get('waited') or 0.0))
            return
        vid = vehicle_id(cue['target'])
        if self.npcs is None:
            self.log('차량 큐 %d — NPC 가 없다. 건너뛴다' % (cue['index'] + 1))
        elif action == 'GO':
            ok = self.npcs.go(vid, cue.get('speed_kmh'))
        elif action == 'STOP':
            ok = self.npcs.halt(vid)
        elif action == 'SPEED':
            ok = self.npcs.set_speed(vid, cue['speed_kmh'])
        elif action == 'DESTROY':
            ok = self.npcs.remove(vid)
        else:
            self.log('차량 큐 %d — 모르는 동작이다: %s' % (cue['index'] + 1, action))

        self.recorder.event(t, 'CUE', cue=cue['index'], target=vid,
                            action=action, trigger=cue['trigger'],
                            s=round(cue['s'], 1) if cue['s'] is not None else None,
                            waited=cue.get('waited'), ok=ok)
        label = cfgmod.CUE_ACTIONS[action]['label'] if action in cfgmod.CUE_ACTIONS \
            else action
        if ok:
            self.log('차량 큐 %d — %s 에 %s (%s · 사건 뒤 %.1f초)'
                     % (cue['index'] + 1, vid, label,
                        cfgmod.CUE_TRIGGERS[cue['trigger']]['label'],
                        cue.get('waited') or 0.0))
        else:
            # **조용히 넘기지 않는다.** 대기 차량이 스폰에 실패했거나 이미
            # 달리고 있으면 여기로 온다. 화면에 안 뜨면 왜 장면이 빠졌는지
            # 시연이 끝난 뒤에야 알게 된다.
            self.log('차량 큐 %d — %s 에 %s 를 걸지 못했다 (그 차가 없거나 '
                     '이미 그 상태다)' % (cue['index'] + 1, vid, label))

    def _traffic_light(self, driver, x, y):
        """SUSPECT(gRPC 폴백)가 `execute` 에 넘길 신호. 판정은 `runtime/lights.py`."""
        return self.lights.read(driver, x, y)

    def _objects(self, states, *exclude):
        """회피·ACC 가 볼 주변 객체. SUSPECT(gRPC 폴백)와 PATROL 이 같이 쓴다.

        **종류를 시뮬레이터가 준 대로 넣는다.** 전에는 전부 1(차량)로 넘겼는데,
        ACC 는 이 값으로 정지 거리를 고르고(사람 8 m · 차량 5 m) 회피도 차량만
        비껴간다. NPC 교통을 넣으면 종류가 섞이므로 하드코딩이 그대로 오작동이 된다.

        `exclude` 로 뺄 차량 id 를 준다. 자기 자신은 항상 빼야 한다 — 안 빼면 제
        위치에 장애물이 있다고 보고 급제동한다. PATROL 은 SUSPECT 도 뺀다
        (`runtime/patrol.py` 머리말).
        """
        skip = set(exclude) or {self.suspect_id}
        out = []
        for vid, state in states.items():
            if vid in skip:
                continue
            x, y = xy_of(state)
            out.append(ObjectInfo(x, y, speed_kmh(state) / 3.6,
                                  type_of(state), name=vid))
        return out

    @staticmethod
    def _avoid_state(driver):
        """회피·추월이 지금 무엇을 하고 있는지. gRPC 폴백이 아니면 None.

        기록에만 쓴다. 둘 다 이상주행과 구분되지 않는 횡방향 움직임이라, 이 값이
        없으면 주입 구간 밖에서 튄 요레이트의 출처를 사후에 가릴 수 없다.

        **추월과 회피는 따로 남긴다.** 추월 기동 중에는 원본이 회피(lattice)를
        쉬게 하므로 회피 오프셋은 0 인데 차는 옆 차로에 있다.
        """
        if driver is None:
            return None
        lattice = getattr(driver, 'lattice_planner', None)
        overtake = getattr(driver, 'overtake_planner', None)
        if lattice is None and overtake is None:
            return None
        state = {'offset': 0.0, 'blocked': False, 'speed_limit': None}
        if lattice is not None:
            state.update(offset=lattice.selected_offset,
                         blocked=lattice.is_blocked,
                         speed_limit=lattice.speed_limit)
        if overtake is not None and overtake.active:
            state.update(overtake=overtake.state, overtake_offset=overtake.offset)
        return state

    # ── 센서 캡처 (별도 프로세스) ───────────────────────────
    def _start_capture(self):
        """`python -m eagleeye_scenario.capture` 를 띄운다.

        **한 프로세스에 합치지 않는다.** 초당 2 MB 쓰기가 30 Hz 제어 루프와 같은
        GIL 을 쓰면 `slow_ticks` 가 늘고, 캡처에서 난 예외가 주행을 끊는다.
        패키지 README 가 웹과 주행을 나눈 것과 같은 논지다.

        실패해도 주행은 간다 — GT 만 남는 run 이 되고, 검증기가 그것을 잡는다.
        """
        run_dir = self.recorder.dir if self.recorder is not None else None
        if not run_dir:
            return
        # `-m eagleeye_scenario.capture` 가 되려면 **패키지의 부모**가 sys.path 에
        # 있어야 한다. `-m` 은 cwd 를 sys.path 에 넣으므로 cwd 로 맞춘다.
        #
        # **환경변수로 넘기지 않는다.** WSL 은 `PYTHONPATH` 를 Windows 프로세스로
        # 전달하지 않는다 (`WSLENV` 에 등록해야 한다). 실측 2026-09-16 — 자식이
        # 본 값은 `None` 이었고, 임포트에 실패해 **returncode 1 로 죽었다.**
        # 게다가 구분자도 갈린다 (WSL `:` · Windows `;`).
        #
        # colcon --symlink-install 에서는 `__file__` 이 빌드 디렉터리의 심볼릭
        # 링크라 realpath 로 풀어야 레포 안 실제 경로가 나온다.
        parent = os.path.dirname(os.path.dirname(os.path.dirname(
            os.path.realpath(__file__))))
        python, cwd, run_arg, where = self._capture_host(parent, run_dir)

        # 캡처의 stderr 를 run 에 남긴다. DEVNULL 로 버리면 자식이 왜 죽었는지
        # 알 길이 없다 — 위의 임포트 실패를 찾는 데 그래서 오래 걸렸다.
        log_path = os.path.join(run_dir, 'context', 'capture.log')
        try:
            os.makedirs(os.path.dirname(log_path), exist_ok=True)
            self.capture_log = open(log_path, 'w', encoding='utf-8')
        except OSError:
            self.capture_log = None

        try:
            self.capture_proc = subprocess.Popen(
                [python, '-m', 'eagleeye_scenario.capture',
                 '--out', run_arg, '--stop-on-stdin'],
                cwd=cwd,
                # stdin 을 쥐고 있어야 우리가 죽을 때 캡처도 따라 죽는다.
                # 고아 캡처가 포트를 물고 있으면 다음 run 이 0 패킷이 된다.
                stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=(self.capture_log or subprocess.DEVNULL), text=True)
        except Exception as exc:                # noqa: BLE001
            self.capture_proc = None
            self.log('센서 캡처를 띄우지 못했다 — %s. GT 만 남는다' % exc)
            return

        # 바인드가 끝날 때까지 기다린다. 기다리지 않고 주행을 시작하면 프로세스가
        # 뜨는 동안 나간 패킷이 사라져 **주행 첫머리가 빈다.**
        ready = self._wait_capture_ready(CAPTURE_READY_SEC)
        if ready is None:
            self.log('센서 캡처가 %.0f초 안에 준비되지 않았다. 주행은 계속한다 '
                     '— 앞부분 센서가 빌 수 있다' % CAPTURE_READY_SEC)
        else:
            self.log('센서 캡처 시작 (%s · pid %d) — %s'
                     % (where, self.capture_proc.pid, ' · '.join(ready) or '없음'))

    def _capture_host(self, parent, run_dir):
        """(파이썬, cwd, --out 값, 어디서) 를 고른다.

        **cwd 는 WSL 경로 그대로, `--out` 은 Windows 경로다.** `Popen(cwd=)` 는
        WSL 쪽이 exec 전에 chdir 하므로 WSL 경로여야 하고, `--out` 은 Windows
        프로세스가 직접 여는 값이라 Windows 경로여야 한다.
        """
        """캡처를 **어느 OS 에서** 돌릴지 고른다.

        WSL2 는 NAT 모드라 자기 루프백을 갖는다. MORAI 센서의 destinationIP 가
        `127.0.0.1` 이므로 **WSL 안에서는 센서 UDP 를 한 패킷도 받을 수 없다**
        (실측 — Windows 에서 127.0.0.1 로 쏜 20발 중 WSL 수신 0발, WSL IP 로 쏜
        20발은 20발 전부 수신). gRPC 는 나가는 방향이라 게이트웨이로 우회되지만
        센서는 들어오는 방향이라 그 우회가 통하지 않는다.

        그래서 WSL 에서는 **캡처만 Windows 프로세스로 띄운다.** 레포가 /mnt/c 에
        있어 두 쪽이 같은 run 디렉터리를 본다. 캡처는 표준 라이브러리만 쓰므로
        Windows python 에서 그대로 돈다.

        PC-B 가 진짜 Ubuntu 인 3대 배치로 가면 destinationIP 가 그 PC 의 주소가
        되므로 이 분기는 쓰이지 않는다.

        무엇 하나라도 없으면 WSL python 으로 떨어진다 — 센서는 못 받지만 GT 는
        남고, 그 사정이 로그와 `capture_summary.json` 에 드러난다.
        """
        if not is_wsl():
            return sys.executable, parent, run_dir, '이 호스트'

        python = find_windows_python()
        if not python:
            self.log('WSL 인데 Windows python 을 찾지 못했다. WSL 에서 캡처하지만 '
                     'MORAI 가 127.0.0.1 로 보내므로 센서는 비게 된다 — '
                     '환경변수 %s 로 지정할 것' % ENV_WIN_PYTHON)
            return sys.executable, parent, run_dir, 'WSL(센서 못 받음)'

        win_run = to_windows_path(run_dir)
        if not win_run:
            self.log('WSL 경로를 Windows 경로로 바꾸지 못했다 (%s). WSL 에서 '
                     '캡처하지만 센서는 비게 된다' % run_dir)
            return sys.executable, parent, run_dir, 'WSL(센서 못 받음)'
        # cwd 는 **WSL 경로 그대로** 둔다 — chdir 은 WSL 쪽에서 일어난다.
        return python, parent, win_run, 'Windows'

    def _wait_capture_ready(self, timeout):
        """`READY [...]` 한 줄을 기다린다. 못 받으면 None.

        **읽기 스레드는 EOF 까지 계속 돈다.** READY 만 읽고 멈추면 캡처가 끝내면서
        내는 요약 줄을 아무도 읽지 않아, 파이프 버퍼가 차는 순간 캡처가 쓰기에서
        멈춘다 — 그러면 정지 때 `wait()` 가 한도까지 걸리고 강제 종료로 끝나
        `capture_summary.json` 을 잃는다.
        """
        proc = self.capture_proc
        found = threading.Event()
        result = {}

        def _drain():
            try:
                for line in proc.stdout:
                    if not found.is_set() and line.startswith('READY '):
                        try:
                            result['tags'] = json.loads(line[6:])
                        except ValueError:
                            result['tags'] = []
                        found.set()
                    # 나머지 줄은 버린다. 요약은 디스크에도 남는다.
            except Exception:                   # noqa: BLE001
                pass
            finally:
                found.set()                     # 프로세스가 죽어도 기다림을 푼다

        threading.Thread(target=_drain, daemon=True).start()
        found.wait(timeout=timeout)
        return result.get('tags')

    def _stop_capture(self):
        """**stdin 을 닫아서 세운다. `terminate()` 가 아니다.**

        윈도우에서 `Popen.terminate()` 는 `TerminateProcess` 라 파이썬 시그널
        핸들러가 돌지 않는다. 그러면 캡처가 `capture_summary.json` 을 쓰지 못한
        채 죽고, **누락 구간을 모르는 데이터가 남는다** — AI 가 `valid_mask` 를
        채울 수 없으니 그 run 은 못 쓴다.

        캡처는 stdin 이 닫히는 것을 정지 신호로 본다. 이 경로는 리눅스와 윈도우가
        같고, 부모가 갑자기 죽었을 때도 같은 방식으로 동작한다.
        """
        proc = self.capture_proc
        self.capture_proc = None
        if proc is None:
            return
        try:
            if proc.poll() is None:
                try:
                    proc.stdin.close()          # 정지 신호
                except Exception:               # noqa: BLE001
                    pass
                try:
                    proc.wait(timeout=CAPTURE_STOP_SEC)
                except subprocess.TimeoutExpired:
                    # 여기까지 오면 요약 없이 죽는다. 검증기가 그 run 을 잡아낸다.
                    proc.kill()
                    self.log('센서 캡처가 %.0f초 안에 끝나지 않아 강제 종료했다 '
                             '— 누락 구간 기록이 없다' % CAPTURE_STOP_SEC)
            elif self.recorder is not None:
                # 주행 중에 이미 죽어 있었다. 그 구간 센서가 비었다는 뜻이라
                # 기록에 남겨야 사후에 가릴 수 있다.
                self.recorder.event(self.recorder.last_t, 'CAPTURE_DOWN',
                                    returncode=proc.returncode)
                self.log('센서 캡처가 주행 중에 멈춰 있었다 (코드 %s) — %s'
                         % (proc.returncode, self._capture_error() or
                            'context/capture.log 를 볼 것'))
        except Exception:                       # noqa: BLE001
            pass
        finally:
            if self.capture_log is not None:
                try:
                    self.capture_log.close()
                except Exception:               # noqa: BLE001
                    pass
                self.capture_log = None

    def _capture_error(self):
        """캡처가 남긴 마지막 오류 줄. 없으면 None.

        자식이 왜 죽었는지를 **관리 페이지에 바로 띄우기 위한 것**이다. 로그
        파일만 남기면 아무도 안 본다.
        """
        if self.capture_log is None or self.recorder is None:
            return None
        try:
            self.capture_log.flush()
            path = os.path.join(self.recorder.dir, 'context', 'capture.log')
            with io.open(path, encoding='utf-8', errors='replace') as f:
                lines = [ln.strip() for ln in f if ln.strip()]
            return lines[-1][:200] if lines else None
        except Exception:                       # noqa: BLE001
            return None

    def _sim_time_us(self, now):
        """epoch 마이크로초. **1초마다 재동기하고 사이는 외삽한다.**

        매 틱 `GetTimestamp` 를 부르면 30 Hz 제어 루프에 gRPC 왕복이 하나 더
        얹힌다. 시뮬 시계와 host 단조시계는 같은 속도로 가므로 1초에 한 번만
        맞추면 충분하다 — 정합은 게이트 G-b (시차 < 100 ms) 로 확인한다.

        한 번도 못 받았으면 `None` 이고 `t_sim_us` 는 빈칸이 된다. 빈칸이면
        센서와 붙일 수 없으므로 검증기가 이것을 잡는다.
        """
        if self._clock_at is None or now - self._clock_at >= 1.0:
            res = self.sim.soft(SIMULATOR + 'GetTimestamp', timeout=0.2)
            value = (res or {}).get('value')
            if value is not None:
                synchronized = int(value)
                if (self._last_sim_time_us is not None and
                        synchronized <= self._last_sim_time_us):
                    synchronized = self._last_sim_time_us + 1
                self._clock_us = synchronized
                self._clock_at = now
            elif self._clock_at is None:
                # 못 받았으면 다음 틱에 또 시도하지 않는다. 매 틱 실패 왕복을
                # 하면 그것이야말로 루프를 밀리게 한다.
                self._clock_at = now
        if self._clock_us is None:
            return None
        candidate = int(self._clock_us + (now - self._clock_at) * 1e6)
        if self._last_sim_time_us is not None:
            candidate = max(candidate, self._last_sim_time_us + 1)
        self._last_sim_time_us = candidate
        return candidate

    def _record(self, t, sus, pat, sus_s, pat_s, gap, gap_target, zone,
                avoid=None, patrol_avoid=None, patrol_cmd=None,
                points=None, sus_index=None, pat_index=None,
                t_sim_us=None, stage='', sus_points=None, lane_offset=None,
                npcs=None, cues=None):
        sx, sy = xy_of(sus)
        # SUSPECT 의 cte 는 **자기 경로** 기준이다 (차선 유지 오차). 기준 경로와의
        # 관계는 `sus_lane_offset` 열이 따로 담는다.
        sus_path = sus_points if sus_points is not None else points
        # **원본 상태를 그대로 넘긴다.** gt.csv 43열은 z·roll·pitch·가속도·
        # bounding_box 까지 요구하므로 미리 뽑은 값만으로는 채울 수 없다.
        suspect = {
            'state': sus, 'x': sx, 'y': sy, 'yaw': yaw_of(sus),
            'kmh': speed_kmh(sus), 's': sus_s, 'link': link_of(sus),
            'cte': (None if sus_path is None or sus_index is None
                    else lateral_offset(sus_path, sus_index, (sx, sy))),
            'lane_offset': lane_offset,
        }
        patrol = {}
        if pat is not None:
            px, py = xy_of(pat)
            patrol = {
                'state': pat, 'x': px, 'y': py, 'yaw': yaw_of(pat),
                'kmh': speed_kmh(pat), 's': pat_s,
                'cte': (None if points is None or pat_index is None
                        else lateral_offset(points, pat_index, (px, py))),
            }
        # 요레이트는 기록기가 yaw 이력에서 만든다 (`recorder._YawRate`) —
        # 시뮬레이터의 angular_velocity.z 는 회전을 담아 주지 않는다.
        self.recorder.sample(t, suspect, patrol, gap, gap_target, zone,
                             avoid=avoid, patrol_avoid=patrol_avoid,
                             patrol_cmd=patrol_cmd,
                             t_sim_us=t_sim_us, stage=stage, npcs=npcs)
        with self.lock:
            self.snapshot_data = {
                'vehicles': {
                    'suspect': {'x': sx, 'y': sy, 'yaw': yaw_of(sus),
                                'speed_kmh': speed_kmh(sus)},
                    'patrol': ({'x': patrol['x'], 'y': patrol['y'],
                                'yaw': patrol['yaw'], 'speed_kmh': patrol['kmh']}
                               if patrol else None),
                },
                'gap': None if gap is None else round(gap, 1),
                'active_zone': zone,
                'samples': self.recorder.samples,
                # 주변 트래픽이 **실제로 몇 대 살아 있는가.** 설정에 건 대수와
                # 다를 수 있다 — 스폰 지점이 막히면 시뮬레이터가 성공을
                # 돌려주고도 차를 안 만든다 (`sim/world.py`). 대량 수집이 이
                # 값을 run 기록에 남긴다.
                #
                # **이름이 `npcs` 면 안 된다** — `app.state()` 가 이 dict 를
                # 상태에 합치는데, 설정의 `npcs`(NPC 목록)와 이름이 겹친다.
                'npcs_live': 0 if not npcs else len(npcs),
                # 차량 큐가 어디까지 왔는가 (ARMED / WAITING·남은 초 / FIRED).
                # **이름이 `cues` 면 안 된다** — `npcs_live` 와 같은 까닭으로
                # 설정의 `cues`(큐 목록)를 덮는다.
                'cue_state': cues or [],
            }

    # ── 정지 ────────────────────────────────────────────────
    def stop(self):
        self.stop_flag.set()
        thread = self.thread
        if thread and thread.is_alive():
            thread.join(timeout=5.0)
        self._shutdown()

    def _shutdown(self):
        """차를 세우고 기록을 닫는다. 두 번 불려도 안전하다."""
        for vid in (self.suspect_id, self.patrol_id):
            try:
                W.control(self.sim, vid, throttle=0.0, brake=1.0, steer_rad=0.0)
            except Exception:                   # noqa: BLE001
                pass
        if self.ros is not None:
            try:
                self.ros.enable(False)
            except Exception:                   # noqa: BLE001
                pass
        for vid in (self.suspect_id, self.patrol_id):
            try:
                W.release(self.sim, vid)
            except Exception:                   # noqa: BLE001
                pass
        # 계획이 건 신호를 푼다. 남겨 두면 다음 시나리오가 지난 판의 현시로 시작한다.
        # **사람이 손으로 건 것은 건드리지 않는다** — 인자 없는 `release()` 는
        # 붙들어 둔 것을 통째로 비우는데, 그러면 화면에서 녹색으로 고정해 둔
        # 신호까지 시나리오가 끝나는 순간 교차로 주기로 돌아간다.
        # **원래 현시로 되돌리지는 못한다** — 무엇이었는지 알 길이 없다
        # (`runtime/signals.release` 머리말).
        for lid in self._plan_lights:
            if self.signals is None:
                break
            try:
                self.signals.release(lid)
            except Exception:                   # noqa: BLE001
                pass
        self._plan_lights = []
        # NPC 는 시나리오가 만든 것이므로 시나리오가 치운다. 남겨 두면 다음 실행의
        # 스폰 지점을 막아 SUSPECT 가 조용히 안 만들어진다.
        if self.npcs is not None:
            try:
                self.npcs.cleanup()
            except Exception:                   # noqa: BLE001
                pass
        # 동행 차량도 같은 까닭으로 치운다. **남기면 다음 실행의 SUSPECT 스폰을
        # 막는데**, 그 실패는 조용하다 (`sim/world.py` 머리말).
        if self.escorts is not None:
            try:
                self.escorts.cleanup()
            except Exception:                   # noqa: BLE001
                pass
        # **캡처를 기록보다 먼저 내린다.** 요약이 `context/` 에 떨어져야 하고,
        # 포트를 놓지 않으면 다음 run 이 조용히 0 패킷이 된다.
        self._stop_capture()
        if self.recorder is not None and self.recorder.ok:
            path = self.recorder.close({'samples': self.recorder.samples})
            if path:
                self.log('기록 저장 — %s' % path)

    # ── 상태 ────────────────────────────────────────────────
    def snapshot(self):
        with self.lock:
            out = dict(self.snapshot_data)
        if self.error:
            out['message'] = self.error
        out['outcome'] = self.outcome
        return out

    @staticmethod
    def _index_at(cum, target):
        """호길이 target 에 해당하는 점 번호."""
        target = max(0.0, min(cum[-1], float(target)))
        lo, hi = 0, len(cum) - 1
        while lo < hi:
            mid = (lo + hi) // 2
            if cum[mid] < target:
                lo = mid + 1
            else:
                hi = mid
        return lo
