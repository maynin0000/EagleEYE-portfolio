# -*- coding: utf-8 -*-
"""관제 표시 모의 AI → 관제 — 시나리오 프레임으로 주변 차량 정보를 채우고, 확정 단계에서 사건을 등록한다. ROS 없이 돈다.

시연에서 카메라 차량 ID · TCN 점수(S15P21A205-221, stack.sh `monitor_cameras` · `monitor_ai`)가 안 설 때 바꿔 끼우는 길이다
(`demo_monitor:=true`). 시나리오 노드가 참값으로 만든 프레임(`/scenario/demo_monitor` · eagleeye_scenario
runtime/demo_monitor.py)을 받아, **관제 형식은 여기서 입힌다** — risk_level 경계 · behavior 문구 · 사건 timeline 규칙을
아는 곳이 comm 뿐이다. 판단 · 제어는 이 값을 모른다.

    주변 차량   프레임의 targets → `target.risk_updated`. 번호는 TRACK-n 이다 — 프런트는 CAM- 이 아닌 번호의 점수를 문구와
               상관없이 보인다(frontend services/targetMeasurements.ts). 그래서 **점수 전(risk_score None) 차는 싣지 않는다** —
               0 을 채워 보내면 「점수 대기」 가 아니라 0 점으로 보인다. 문구는 의심 · 확정 차가 이상 주행 종류(REASONS),
               나머지가 「특이 행동 없음」 이다
    사건       **확정(CONFIRMED) 프레임이 와야 올린다.** 판단은 시연 힌트(1차 구간 끝)에 바로 REPORT 로 들어가 사건을 낸다 —
               그대로 올리면 「의심」 단계에 관제 알림이 뜬다. 그래서 REPORT 를 들고 있다가(hold_report) 확정에 그 event_id 로
               올린다. 대상을 놓으면(ABORT) 닫기 흐름이 그 번호로 그대로 돈다. REPORT 없이 확정이 오면(힌트 실패) 새 번호로 올린다
    끊김       프레임이 비었거나(보이는 차 없음) 늦으면(주행 루프 지연 · 주행 끝) **마지막으로 보낸 목록을 HOLD_SEC 동안
               다시 보낸다.** 프런트는 받은 목록으로 통째로 바꾸므로 빈 목록 한 장에 패널이 사라지고 고른 차도 풀린다
               (S15P21A205-251). HOLD_SEC 이 지나면 비운다 — 주행이 끝난 뒤 멈춘 값이 남지 않게
    대상 번호   사건 · 상태의 track_id 는 SUSPECT 의 TRACK 번호다 — 관제 상세 로그의 실시간 점수가 목록에서 같은 번호를 찾는다.
               판단의 참값 대상 번호(eagleeye_common.suspect_fix.TRUTH_ID)를 그 번호로 바꿔 보낸다(label_for)

점수 이력(timeline)은 프레임의 SUSPECT 점수를 1 초 단위로 쌓는다(anomaly_event.ScoreBuffer) — 확정 전 60 초의 곡선이 관제
「이상 점수 추이」 가 된다. 기준(65) 넘은 초에는 근거 코드를 단다.
"""

from __future__ import annotations

import json
import math
import uuid

from . import anomaly_event, payload

TOPIC = '/scenario/demo_monitor'
FRESH_SEC = 2.0                 # 이보다 늙은 프레임은 없는 것으로 본다(comm CAMERA_STALE_SEC 와 같다)
HOLD_SEC = 15.0                 # 빈 · 늦은 프레임에도 마지막 목록을 이만큼 더 보낸다
RETRY_SEC = 5.0                 # 사건 등록이 실패하면 이만큼 뒤에 다시 — NO_ACTIVE_SESSION(관제 순찰 전)이 흔하다
MODEL_VERSION = 'tcn-sensor-v1-demo'

STAGES = ('NORMAL', 'SUSPECT', 'CONFIRMED')
STAGE_TEXT = {'SUSPECT': '의심', 'CONFIRMED': '확정'}
BEHAVIOR_NORMAL = '특이 행동 없음'

# 주입 종류(시나리오 DISTURBANCE_TYPES) → 표준 근거 코드(명세 12 §4.2 · decision fusion.STANDARD_CODES) · 관제 문구.
REASONS = {
    'SWERVE': ('SWERVE', '차선 내 좌우 흔들림'),
    'HARD_BRAKE': ('HARD_BRAKE', '급감속 반복'),
    'HAND_BRAKE': ('HARD_BRAKE', '급감속 반복'),
    'HARD_ACCEL': ('HARD_ACCEL', '급가속 반복'),
}
UNKNOWN = ('UNKNOWN', '이상 주행 패턴')


class FrameError(ValueError):
    """모의 AI 프레임으로 읽을 수 없는 글."""


def _score(value):
    if value is None:
        return None
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise FrameError('점수가 수가 아니다: %r' % (value,))
    return max(0.0, min(100.0, float(value)))


def parse(raw):
    """JSON 글 → dict {stage, suspect: {track_id, risk_score, reason} | None, targets: [...]}. 못 읽으면 FrameError."""
    try:
        frame = json.loads(raw)
    except (TypeError, ValueError) as exc:
        raise FrameError('JSON 이 아니다 — %s' % exc) from exc
    if not isinstance(frame, dict) or not isinstance(frame.get('targets'), list):
        raise FrameError('targets 목록이 없다')
    stage = frame.get('stage')
    if stage not in STAGES:
        raise FrameError('모르는 단계다: %r' % (stage,))
    targets = []
    for item in frame['targets'][:100]:
        if not isinstance(item, dict) or not isinstance(item.get('track_id'), str) or not item['track_id']:
            raise FrameError('차량 항목이 잘못됐다: %r' % (item,))
        speed = item.get('speed_kph')
        if speed is not None and (isinstance(speed, bool) or not isinstance(speed, (int, float))
                                  or not math.isfinite(speed) or speed < 0):
            speed = None
        targets.append({'track_id': item['track_id'][:100], 'speed_kph': speed,
                        'risk_score': _score(item.get('risk_score')),
                        'stage': item.get('stage') if item.get('stage') in STAGES else None})
    suspect = frame.get('suspect')
    if isinstance(suspect, dict) and isinstance(suspect.get('track_id'), str) and suspect['track_id']:
        suspect = {'track_id': suspect['track_id'][:100], 'risk_score': _score(suspect.get('risk_score')),
                   'reason': str(suspect.get('reason') or '')}
    else:
        suspect = None
    return {'stage': stage, 'suspect': suspect, 'targets': targets}


def reason_of(kind):
    """주입 종류 → (표준 근거 코드, 관제 문구)."""
    return REASONS.get(kind, UNKNOWN)


def entries(frame):
    """프레임 → `payload.targets` 에 넣을 차량 목록. 점수 전 차는 빠진다."""
    text = reason_of((frame.get('suspect') or {}).get('reason'))[1]
    out = []
    for item in frame['targets']:
        score = item['risk_score']
        if score is None:
            continue
        out.append({'track_id': item['track_id'], 'speed_kph': item['speed_kph'],
                    'risk_score': round(score, 2), 'risk_level': payload.risk_level(score),
                    'behavior': text if item['stage'] in STAGE_TEXT else BEHAVIOR_NORMAL})
    return out


class DemoLink:
    """프레임 · 들고 있는 REPORT · 확정 사건 등록 상태. comm 노드가 하나 든다.

    시각은 부르는 쪽 단조 시계(초)다. 주행이 새로 시작하면(단계가 뒤로 가거나 SUSPECT 번호가 바뀌면) 처음부터 다시 센다.
    """

    def __init__(self, truth_id, fresh_sec=FRESH_SEC, retry_sec=RETRY_SEC, hold_sec=HOLD_SEC):
        self.truth_id = int(truth_id)
        self.fresh_sec = float(fresh_sec)
        self.hold_sec = float(hold_sec)
        self.retry_sec = float(retry_sec)
        self._reset()
        self.report = None              # 들고 있는 판단 REPORT (event_id, 트랙 번호, 근거 코드들, 관찰 시작 시각)
        self._own_id = False            # report 가 판단 것이 아니라 여기서 뽑은 번호인가(due)

    def _reset(self):
        self.frame = None
        self.at = None
        self.buffer = anomaly_event.ScoreBuffer()
        self.started_at = None          # 사건 summary.observation_started_at — 의심 단계에 들어간 시각
        self.posted = None              # 올린 event_id — 한 주행에 한 번
        self._tried_at = None
        self._kept = None               # 마지막으로 보낸 비지 않은 목록과 그 시각 (entries, t) — 끊김을 메운다

    # ── 입력 ────────────────────────────────────────────────
    def receive(self, raw, now):
        """프레임 한 장. 읽었으면 그 dict, 못 읽으면 FrameError."""
        frame = parse(raw)
        before = self.frame
        if before is not None:
            label = (before.get('suspect') or {}).get('track_id')
            fresh_label = (frame.get('suspect') or {}).get('track_id')
            if (STAGES.index(frame['stage']) < STAGES.index(before['stage'])
                    or (label and fresh_label and label != fresh_label)):
                self._reset()           # 새 주행 — 지난 이력 · 등록을 들고 가지 않는다
                self.report, self._own_id = None, False
        if frame['stage'] != 'NORMAL' and self.started_at is None:
            self.started_at = payload.now_iso()
        suspect = frame['suspect']
        if suspect is not None and suspect['risk_score'] is not None:
            score = suspect['risk_score']
            code = reason_of(suspect['reason'])[0] if score >= anomaly_event.THRESHOLD else ''
            self.buffer.add(now, score, code)
        self.frame, self.at = frame, float(now)
        return frame

    def hold_report(self, event_id, track_id, codes=(), started_at=None):
        """판단 REPORT — 확정 전이면 들고 있는다. 이미 올렸으면 False(그 사건은 하나다)."""
        if self.posted is not None or self._own_id:
            return False                # 이미 올렸거나, 판단 REPORT 없이 뽑은 번호로 올리는 중이다
        self.report = (str(event_id), int(track_id), list(codes), started_at)
        return True

    def drop_report(self, event_id):
        """판단이 대상을 놓았다(ABORT). 아직 안 올린 REPORT 면 버리고 True — 관제에 닫을 사건이 없다."""
        if self.report is not None and self.report[0] == event_id and self.posted != event_id:
            self.report, self._own_id = None, False
            return True
        return False

    # ── 출력 ────────────────────────────────────────────────
    def fresh(self, now):
        return self.frame is not None and now - self.at <= self.fresh_sec

    def entries(self, now):
        """보낼 주변 차량 목록.

        프레임이 살아 있고 차가 있으면 그 목록. 비었거나 늙었으면 HOLD_SEC 안에 보낸 마지막 목록을 다시 준다.
        그것도 없으면 살아 있는 프레임엔 빈 목록, 늙은 프레임엔 None — 부르는 쪽이 원래 길(카메라 매칭)로 간다.
        """
        fresh = self.fresh(now)
        out = entries(self.frame) if fresh else None
        if out:
            self._kept = (out, float(now))
            return out
        if self._kept is not None and now - self._kept[1] <= self.hold_sec:
            return self._kept[0]
        self._kept = None
        return out

    def suspect_label(self):
        return None if self.frame is None else (self.frame.get('suspect') or {}).get('track_id')

    def label_for(self, target_id):
        """판단 대상 번호 → 관제 track_id. 참값 대상이고 SUSPECT 번호를 알면 그 TRACK 번호, 아니면 번호 그대로."""
        label = self.suspect_label()
        if label and int(target_id or 0) == self.truth_id:
            return label
        return target_id

    def due(self, now):
        """지금 올릴 확정 사건 dict 또는 None — 확정 단계 · 아직 안 올림 · 재시도 간격 지남."""
        frame = self.frame
        if (frame is None or frame['stage'] != 'CONFIRMED' or self.posted is not None
                or frame['suspect'] is None or frame['suspect']['risk_score'] is None):
            return None
        if self._tried_at is not None and now - self._tried_at < self.retry_sec:
            return None
        self._tried_at = float(now)
        suspect = frame['suspect']
        code = reason_of(suspect['reason'])[0]
        from_report = self.report is not None and not self._own_id
        if self.report is None:
            # 판단 REPORT 없이 확정 — 새 번호를 **들고 있는다.** 재시도마다 새로 뽑으면 첫 요청이 응답만 늦고 등록됐을 때
            # 같은 차에 사건이 두 번 열린다(백엔드 DUPLICATE_OPEN_EVENT).
            self.report = (str(uuid.uuid4()), self.truth_id, [], None)
            self._own_id = True
        event_id, track_id, codes, started = self.report
        codes = [code] + [c for c in codes if c != code]
        return {'event_id': event_id, 'track_id': track_id, 'label': suspect['track_id'],
                'score': suspect['risk_score'], 'codes': codes,
                'started_at': self.started_at or started, 'from_report': from_report}

    def body(self, vehicle_code, due):
        """`due` → 사건 등록 본문(anomaly_event.body 와 같은 모양, track_id 만 TRACK 번호)."""
        return anomaly_event.body(vehicle_code, due['event_id'], due['track_id'], due['score'], self.buffer,
                                  codes=due['codes'], model_version=MODEL_VERSION,
                                  started_at=due['started_at'], label=due['label'])

    def mark_posted(self, due):
        self.posted = due['event_id']
