# -*- coding: utf-8 -*-
"""관제 표시 모의 AI — 시연에서 주변 차량별 속도 · 이상 점수 · 의심/확정 단계를 참값으로 만든다. ROS 없이 돈다.

관제 화면 「주변 차량 정보」 는 원래 카메라 차량 ID(camera_tracks · YOLO)와 TCN 이상 점수(anomaly_node)로 채운다
(S15P21A205-221 · stack.sh `monitor_cameras` · `monitor_ai`). 그 길이 시연 PC 에서 안 서면 이것으로 바꿔 끼운다
(`demo_monitor:=true`). **순찰차 주행에는 닿지 않는다** — 판단 · 제어는 이 값을 받지 않고, 관제 연동(comm)만 받는다.

    토픽   /scenario/demo_monitor · std_msgs/String(JSON) · 5 Hz · RELIABLE · VOLATILE · depth 10
    본문   {"source": "demo_monitor", "sent_at": 1790482728.21, "stage": "SUSPECT",
            "suspect": {"track_id": "TRACK-23", "risk_score": 51.3, "reason": "SWERVE", "visible": true},
            "targets": [{"track_id": "TRACK-17", "speed_kph": 42.1, "risk_score": 12.3, "stage": null},
                        {"track_id": "TRACK-23", "speed_kph": 38.4, "risk_score": 51.3, "stage": "SUSPECT"}]}

    risk_score   0~100. None 이면 아직 점수 전(TCN 은 25 표본 = 5 s 를 모아야 첫 점수를 낸다 — WARMUP_SEC)
    stage        NORMAL → SUSPECT(의심) → CONFIRMED(확정). 차량 큐 AI_SUSPECT · AI_CONFIRM 이나 추적 카드 버튼이 올린다
    suspect      SUSPECT 한 대의 점수 — 카메라에 안 보여도 싣는다. comm 이 확정 사건의 점수 이력을 이것으로 쌓는다

**보이는 차**는 PATROL 앞 카메라에 들어오는 차다. comm 이 카메라 박스와 센서 위치를 짝지을 때 쓰는 투영
(eagleeye_comm/risk_matching.py — 640×480 · 초점 320 px · 카메라 1.76 m 앞 · 높이 1.08 m)과 같은 값으로 박스 중심이
화면 안에 드는지 본다. 가림은 보지 않는다. 한 번 보인 차는 HOLD_SEC 동안 목록에 남긴다 — 경계에서 깜박이지 않게.
**SUSPECT 는 한 번 번호를 받으면 주행 내내 목록에 둔다** — 순찰차가 쫓는 대상이고, 관제 상세 로그의 실시간 점수가 목록에서
그 번호를 찾는다. 60 m 밖으로 벌어질 때마다 빠지면 목록이 비었다 찼다 한다(S15P21A205-251).

**번호**는 처음 보인 순서로 TRACK-n 을 주고 주행이 끝날 때까지 바꾸지 않는다. n 은 1 · 2 · 3 으로 잇지 않고 추적기가
지나간 트랙을 버린 것처럼 띄엄띄엄 오른다(LABEL_FIRST · LABEL_STEP — 예: TRACK-17 · TRACK-23 · TRACK-26). 0 을 앞에
채우지 않는다(comm payload.track_label 이 `TRACK-08` 을 이름표로 안 읽는다). 사건의 track_id 도 SUSPECT 의 이 번호다 —
관제 상세 로그의 「실시간 위험 점수」 가 목록에서 같은 번호를 찾는다.

**점수 곡선**(SUSPECT) — 목표값으로 1차 지연(RISE_TAU)하며 따라가고, 잔떨림(NOISE)과 주입 한 발마다 튀는 값(PULSE)을 더한다.

    단계 \\ 자리       구간 밖            구간 안(주입 중)
    NORMAL           LEVEL_NORMAL 14    LEVEL_NORMAL_ZONE 40   1차 구간 — 오르지만 NORMAL_CAP(60) 을 넘지 않는다
    SUSPECT(의심)     LEVEL_SUSPECT 52   LEVEL_SUSPECT_ZONE 74  2차 구간 — 확정 기준(65)을 넘는다
    CONFIRMED(확정)   LEVEL_CONFIRMED 80

색 경계(comm payload RISK_MEDIUM 25 · RISK_HIGH 65)에 맞춰 두었다 — 의심은 주황, 확정은 빨강으로 보인다. 단계를 올리는
순간 점수가 그 단계 바닥(SUSPECT_FLOOR · CONFIRMED_FLOOR)보다 낮으면 바닥으로 올린다. 구간이 짧아 덜 올랐어도 확정 사건의
점수가 기준 아래로 나가지 않게 한다. 다른 차는 차마다 정한 바탕값(BASE_RANGE) 둘레에서 떤다. 난수는 시나리오 seed 로
고정한다 — 같은 설정이면 같은 곡선이 나온다.
"""
from __future__ import annotations

import math
import random
import time

from ..sim.client import speed_kmh, xy_of, yaw_of

TOPIC = '/scenario/demo_monitor'
SOURCE = 'demo_monitor'

NORMAL = 'NORMAL'
SUSPECT = 'SUSPECT'
CONFIRMED = 'CONFIRMED'
STAGES = (NORMAL, SUSPECT, CONFIRMED)
STAGE_LABELS = {NORMAL: '정상', SUSPECT: '의심', CONFIRMED: '확정'}

FRAME_SEC = 0.2                 # 5 Hz — camera_tracks · TCN 과 같은 주기

# 카메라 — eagleeye_comm/risk_matching.associate_camera_states 와 같은 값이다. 한쪽을 바꾸면 같이 바꾼다.
IMAGE_W, IMAGE_H = 640, 480
FOCAL_PX = 320.0
CAMERA_AHEAD_M = 1.76           # PATROL 참값 자리(뒤축)에서 카메라까지
CAMERA_HEIGHT_M = 1.08
MIN_DEPTH_M = 1.0
MAX_DEPTH_M = 60.0              # 이보다 먼 차는 YOLO 가 못 잡는다고 본다
LABEL_FIRST = (5, 24)           # 첫 번호를 이 안에서 고른다
LABEL_STEP = (2, 9)             # 다음 번호는 이만큼 건너뛴다
HOLD_SEC = 3.0                  # 화면 밖으로 나가도 이만큼 목록에 남긴다(SUSPECT 는 계속 남는다)
WARMUP_SEC = 5.0                # 처음 보인 뒤 점수가 나오기까지 — TCN 25 표본(5 Hz)

BASE_RANGE = (6.0, 18.0)        # SUSPECT 가 아닌 차의 바탕 점수
LEVEL_NORMAL = 14.0
LEVEL_NORMAL_ZONE = 40.0
LEVEL_SUSPECT = 52.0
LEVEL_SUSPECT_ZONE = 74.0
LEVEL_CONFIRMED = 80.0
SUSPECT_FLOOR = 45.0
CONFIRMED_FLOOR = 70.0
RISE_TAU = 2.5                  # 목표값을 따라가는 시간 상수 [s]
PULSE = 4.0                     # 주입 한 발에 더하는 값 — 0.7 s 간격이면 쌓여 +10 안팎
PULSE_TAU = 1.5                 # 튄 값이 가라앉는 시간 상수 [s]
NORMAL_CAP = 60.0               # 의심 전에는 이보다 올리지 않는다 — 1차 구간에서 확정 색(65)이 먼저 보이지 않게
NOISE = 1.5                     # 잔떨림 [점/√s]
SCORE_MAX = 99.0
SPEED_NOISE_KPH = 0.3


class _Car:
    __slots__ = ('label', 'first_seen', 'last_seen', 'score', 'base', 'bump', 'at')

    def __init__(self, label, t, base):
        self.label = label
        self.first_seen = t
        self.last_seen = t
        self.base = base
        self.score = base
        self.bump = 0.0
        self.at = t


class DemoMonitor:
    """한 주행의 모의 AI. 주행 루프가 매 틱 `step` 을 부르고, FRAME_SEC 마다 한 번 프레임(dict)을 돌려받는다.

    단계 · 번호는 주행마다 새로 만든다(실행기가 시작할 때 새 객체를 만든다).
    """

    def __init__(self, seed=None, wall=None):
        self.rng = random.Random(0 if seed is None else seed)
        # 번호는 따로 뽑는다 — 점수 곡선 난수열을 건드리지 않게.
        self._label_rng = random.Random('label:%s' % (0 if seed is None else seed))
        self._wall = wall or time.time
        self.stage = NORMAL
        self.cars = {}                  # 차량 id → _Car
        self.next_number = self._label_rng.randint(*LABEL_FIRST)
        self.reason = 'SWERVE'          # 마지막으로 지난 구간의 주입 종류 — 사건 근거
        self._frame_at = None
        self._pulses = 0
        self.last = None                # 마지막 프레임 — 관리 페이지 추적 카드가 보인다

    # ── 밖에서 ──────────────────────────────────────────────
    def set_stage(self, stage):
        """단계를 올린다. 앞으로만 간다(NORMAL → SUSPECT → CONFIRMED). 바뀌었으면 True."""
        if stage not in STAGES:
            raise ValueError('모르는 단계다: %r' % (stage,))
        if STAGES.index(stage) <= STAGES.index(self.stage):
            return False
        self.stage = stage
        return True

    def pulse(self):
        """SUSPECT 에 주입이 한 발 나갔다 — 다음 프레임에 점수가 튄다."""
        self._pulses += 1

    # ── 주행 루프 ───────────────────────────────────────────
    def step(self, t, states, patrol_id, suspect_id, zone_type=None, rtf=1.0, suspect_velocity=None):
        """이번 틱. FRAME_SEC 가 안 지났으면 None, 지났으면 프레임 dict.

            states            시뮬레이터 차량 상태 {id: state} (`SimClient.states`)
            zone_type         SUSPECT 가 지금 들어가 있는 주입 구간의 종류. 구간 밖이면 None
            rtf               시뮬레이터 실시간 비 — 다른 차 속도를 실제 시간 기준으로 바꾼다(runner._update_motion)
            suspect_velocity  SUSPECT (vx, vy) m/s 실제 시간 기준. 없으면 시뮬레이터 속도 × rtf
        """
        if zone_type:
            self.reason = str(zone_type)
        if self._frame_at is not None and t - self._frame_at < FRAME_SEC - 1e-6:
            return None
        self._frame_at = t
        pat = states.get(patrol_id) if patrol_id else None
        sus = states.get(suspect_id)
        seen = {} if pat is None else self._visible(pat, states, patrol_id)
        # SUSPECT 는 안 보여도 점수를 이어 간다 — 확정 사건의 점수 이력이 끊기지 않게.
        if sus is not None and suspect_id not in self.cars:
            if suspect_id in seen or self.stage != NORMAL:
                self._car(suspect_id, t)
        for vid in seen:
            car = self._car(vid, t)
            car.last_seen = t
        for vid, car in self.cars.items():
            self._advance(car, t, vid == suspect_id, zone_type is not None)
        self._pulses = 0

        targets = []
        for vid, depth in sorted(seen.items(), key=lambda kv: kv[1]):
            targets.append(self._target(vid, states[vid], t, vid == suspect_id, rtf, suspect_velocity))
        for vid, car in self.cars.items():     # 방금 화면 밖으로 나간 차 — HOLD_SEC 동안, SUSPECT 는 계속 남긴다
            if vid in seen or vid not in states:
                continue
            if vid != suspect_id and t - car.last_seen > HOLD_SEC:
                continue
            targets.append(self._target(vid, states[vid], t, vid == suspect_id, rtf, suspect_velocity))

        suspect = None
        car = self.cars.get(suspect_id)
        if car is not None:
            suspect = {'track_id': car.label, 'risk_score': self._value(car), 'reason': self.reason,
                       'visible': suspect_id in seen}
        self.last = {'source': SOURCE, 'sent_at': self._wall(), 'stage': self.stage,
                     'suspect': suspect, 'targets': targets}
        return self.last

    def view(self):
        """관리 페이지 추적 카드용 요약."""
        frame = self.last or {}
        suspect = frame.get('suspect') or {}
        return {'stage': self.stage, 'stage_label': STAGE_LABELS[self.stage],
                'suspect': suspect.get('track_id'), 'score': suspect.get('risk_score'),
                'suspect_visible': bool(suspect.get('visible')), 'visible': len(frame.get('targets') or [])}

    # ── 안쪽 ────────────────────────────────────────────────
    def _car(self, vid, t):
        car = self.cars.get(vid)
        if car is None:
            car = _Car('TRACK-%d' % self.next_number, t, self.rng.uniform(*BASE_RANGE))
            self.next_number += self._label_rng.randint(*LABEL_STEP)
            self.cars[vid] = car
        return car

    def _level(self, is_suspect, in_zone, base):
        if not is_suspect:
            return base
        if self.stage == CONFIRMED:
            return LEVEL_CONFIRMED
        if self.stage == SUSPECT:
            return LEVEL_SUSPECT_ZONE if in_zone else LEVEL_SUSPECT
        return LEVEL_NORMAL_ZONE if in_zone else LEVEL_NORMAL

    def _advance(self, car, t, is_suspect, in_zone):
        dt = max(0.0, t - car.at)
        car.at = t
        level = self._level(is_suspect, in_zone, car.base)
        if dt > 0:
            car.score += (level - car.score) * (1.0 - math.exp(-dt / RISE_TAU))
            car.score += self.rng.gauss(0.0, NOISE * math.sqrt(dt))
            car.bump *= math.exp(-dt / PULSE_TAU)
        if is_suspect:
            car.bump += PULSE * self._pulses
            floor = {SUSPECT: SUSPECT_FLOOR, CONFIRMED: CONFIRMED_FLOOR}.get(self.stage)
            if floor is not None and car.score < floor:
                car.score = floor + self.rng.uniform(0.0, 3.0)
        car.score = max(0.0, min(SCORE_MAX, car.score))

    def _value(self, car):
        """보이는 점수 — 바탕 + 튄 값. 목록과 사건이 같은 값을 쓴다."""
        cap = NORMAL_CAP if self.stage == NORMAL else SCORE_MAX
        return round(max(0.0, min(cap, car.score + car.bump)), 1)

    def _score(self, car, t):
        if t - car.first_seen < WARMUP_SEC:
            return None
        return self._value(car)

    def _target(self, vid, state, t, is_suspect, rtf, suspect_velocity):
        car = self.cars[vid]
        if is_suspect and suspect_velocity is not None:
            kph = math.hypot(*suspect_velocity) * 3.6
        else:
            kph = speed_kmh(state) * rtf
        kph = max(0.0, kph + (self.rng.gauss(0.0, SPEED_NOISE_KPH) if kph > 1.0 else 0.0))
        return {'track_id': car.label, 'speed_kph': round(kph, 1), 'risk_score': self._score(car, t),
                'stage': self.stage if is_suspect else None}

    @staticmethod
    def _visible(pat, states, patrol_id):
        """PATROL 앞 카메라에 박스 중심이 드는 차 {id: 깊이 m}."""
        px, py = xy_of(pat)
        yaw = math.radians(yaw_of(pat))
        fx, fy = math.cos(yaw), math.sin(yaw)
        out = {}
        for vid, state in states.items():
            if vid == patrol_id:
                continue
            x, y = xy_of(state)
            dx, dy = x - px, y - py
            depth = fx * dx + fy * dy - CAMERA_AHEAD_M
            if not MIN_DEPTH_M < depth < MAX_DEPTH_M:
                continue
            left = -fy * dx + fx * dy
            u = FOCAL_PX * (-left / depth) + IMAGE_W / 2.0
            v = FOCAL_PX * (CAMERA_HEIGHT_M / depth) + IMAGE_H / 2.0
            if 0.0 <= u <= IMAGE_W and 0.0 <= v <= IMAGE_H:
                out[vid] = depth
        return out
