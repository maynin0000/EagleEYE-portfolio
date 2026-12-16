# -*- coding: utf-8 -*-
"""이상주행 사건을 관제에 등록한다 — `POST /api/v1/internal/anomaly-events`. ROS 없이 돈다(S15P21A205-231).

판단 노드는 `/decision/event`(SuspectEvent)로 REPORT · UPDATE · HANDOVER · ABORT 를 낸다. 관제 API 는
**확정 사건만** 받으므로 REPORT 한 건만 REST 로 올린다 — 그것이 관제 화면의 사건 카드가 된다.

**백엔드 검증이 까다롭다**(`backend/src/services/anomalyEvents.ts`). evidence 를 실으면 셋을 다 맞춰야 400 이
아니다 — 하나라도 어긋나면 사건이 등록되지 않는다.

    timeline 길이 == summary.window_sec
    timeline[i].t == i                         0 부터 1 초 간격
    timeline[-1].score == confirmed_score      마지막 값이 확정 점수

그래서 **1 초 단위 점수 이력을 우리가 들고 있어야 한다.** 판단 노드는 순간 위험도만 내므로 여기서 모은다
(`ScoreBuffer`) — REST 형식을 아는 곳이 comm 뿐이라 버퍼도 여기 둔다.

`track_id` 는 백엔드가 **문자열**이다(`TRACK-17`). 우리 `TrackedObject.id` 는 uint32 라 payload.track_label 로
바꾼다 — 그 표기는 텔레메트리 · 사건에서 같아야 관제가 같은 차로 묶는다.
"""

from __future__ import annotations

import collections

from . import payload

PATH = '/api/v1/internal/anomaly-events'

# 사건에 실을 관측 구간 길이(초). timeline 이 이 길이와 **정확히** 같아야 한다.
WINDOW_SEC = 60
# 확정으로 볼 점수 문턱. 판단의 REPORT 문턱(report_risk 65)과 같은 눈금이다.
THRESHOLD = 65.0
# 이 비율 넘게 문턱 위였으면 확정 — 백엔드 summary.required_ratio 로 그대로 보낸다.
REQUIRED_RATIO = 0.5


class ScoreBuffer:
    """트랙별 1 초 단위 위험도 이력. 사건을 올릴 때 timeline 을 만든다.

    판단 상태는 10 Hz 로 오는데 백엔드는 1 초 간격을 요구한다. 같은 초에 여러 번 오면 **마지막 값**을
    쓴다 — 확정 시각의 점수가 곧 confirmed_score 라 마지막이 맞다.
    """

    def __init__(self, window_sec=WINDOW_SEC):
        self.window_sec = int(window_sec)
        self.rows = collections.deque()         # [(초, 점수, 사유)]
        self._last_sec = None

    def add(self, now, score, reason=''):
        """now 는 단조 시계(초). 같은 초면 덮어쓴다."""
        sec = int(now)
        if self._last_sec == sec and self.rows:
            self.rows[-1] = (sec, float(score), reason)
        else:
            self.rows.append((sec, float(score), reason))
            self._last_sec = sec
        while len(self.rows) > self.window_sec:
            self.rows.popleft()

    def timeline(self, confirmed_score):
        """백엔드가 받는 timeline — 길이 window_sec · t 는 0..n-1 · 마지막이 confirmed_score.

        표본이 모자라면 **가장 오래된 값으로 앞을 채운다**. 순찰을 막 시작해 60 초가 안 됐을 때도
        사건을 올릴 수 있어야 한다 — 빈 채로 보내면 백엔드가 400 으로 거절한다.
        """
        rows = list(self.rows)
        if not rows:
            rows = [(0, float(confirmed_score), '')]
        while len(rows) < self.window_sec:
            rows.insert(0, rows[0])
        rows = rows[-self.window_sec:]
        out = []
        for index, (_, score, reason) in enumerate(rows):
            item = {'t': index, 'score': round(float(score), 2)}
            if reason:
                item['reason'] = reason
            out.append(item)
        out[-1]['score'] = round(float(confirmed_score), 2)     # 마지막은 확정 점수여야 한다
        return out

    def summary(self, confirmed_score, primary_reason, model_version, started_at=None):
        rows = list(self.rows) or [(0, float(confirmed_score), '')]
        above = sum(1 for _, score, _ in rows if score >= THRESHOLD)
        counts = collections.Counter(reason for _, _, reason in rows if reason)
        out = {
            'threshold': THRESHOLD,
            'window_sec': self.window_sec,
            'above_sec': min(above, self.window_sec),
            'above_ratio': round(min(above / float(self.window_sec), 1.0), 4),
            'required_ratio': REQUIRED_RATIO,
            'primary_reason': primary_reason or 'UNKNOWN',
            # 백엔드는 각 값이 window_sec 을 넘으면 거절한다.
            'reason_counts': {k: min(v, self.window_sec) for k, v in counts.items()},
            'model_version': model_version or 'rule_baseline_v1',
        }
        if started_at:
            out['observation_started_at'] = started_at
        return out


class OpenEvent:
    """관제 사건을 **닫게 할 것**을 든다 — 백엔드가 사건을 닫을 `status_changed` 를 언제 · 무엇으로 보낼지.

    백엔드는 `vehicle.status_changed` 의 reason 이 TARGET_LOST 이고 상태가 TRACKING 이 아닐 때만 열린
    사건을 닫는다. 찾는 열쇠는 event_id, 없으면 그 메시지의 target_track_id 다(`backend/src/realtime/
    server.ts`). 그런데 대상을 놓는 순간 판단의 대상 번호는 이미 0 이고, 추적 중에는 번호를 옮긴다 —
    event_id 없이는 사건이 **닫히지 않았다**. 그러면 다음 사건이 DUPLICATE_OPEN_EVENT 로 막힌다.

    판단은 관제 명령이 아닌 이유(대상 소실 · 안전 ABORT · 관찰 끝)로 대상을 놓을 때 같은 번호로 ABORT 사건을
    낸다 — 그것을 **닫기 대기**에 올린다(`released`). 대기는 상태 전이와 떨어져 있다: 연결돼 있고 추적 중이
    아니면 언제든 내보낸다(`due` → 보낸 뒤 `done`). 전이 순간에 끊겨 있었어도 다시 붙으면 나간다.

    **등록을 모르는 번호도 닫는다**(comm 재기동 · 등록 응답 시간 초과 — 백엔드는 이미 등록했을 수 있다). 모르는
    번호로 보내면 백엔드가 그 번호가 열려 있을 때만 닫고 아니면 아무 일도 없다. 그 경우 트랙 번호로도 한 번 더
    보내게 알린다(`known=False`) — 같은 차의 옛 사건이 남아 다음 등록을 막는 것(DUPLICATE_OPEN_EVENT)을 푼다.
    기각 · 인계는 백엔드가 명령으로 닫으므로 ABORT 가 오지 않는다.
    """

    KEEP = 32                           # 등록한 번호를 이만큼만 기억한다

    def __init__(self):
        self.known = collections.OrderedDict()  # 등록에 성공한 event_id → 트랙 번호
        self.pending = []                       # 닫기 대기 [(event_id, 트랙 번호)]

    def registered(self, event_id, track_id):
        self.known[event_id] = int(track_id)
        while len(self.known) > self.KEEP:
            self.known.popitem(last=False)

    def released(self, event_id, track_id=0):
        """판단이 대상을 놓았다(ABORT 사건) — 닫기 대기에 올린다. 새로 올렸으면 True."""
        if not event_id or any(e == event_id for e, _ in self.pending):
            return False
        self.pending.append((event_id, int(track_id) or self.known.get(event_id, 0)))
        return True

    def due(self, status):
        """지금 보낼 닫기 [(event_id, 트랙 번호, 등록을 아는가)]. 추적 중이면 빈 목록 — 백엔드가 안 닫는다."""
        if status == payload.TRACKING:
            return []
        return [(e, t, e in self.known) for e, t in self.pending]

    def done(self, event_id):
        self.pending = [(e, t) for e, t in self.pending if e != event_id]
        self.known.pop(event_id, None)


def body(vehicle_code, event_id, track_id, score, buffer, when=None,
         codes=(), location_label='', model_version='rule_baseline_v1', started_at=None, label=None):
    """사건 등록 본문. `track_id` 가 0 이면 None — 부르는 쪽이 거른다.

    `label` 을 주면 track_id 자리에 그것을 싣는다 — 관제 표시 모의 AI 가 SUSPECT 의 TRACK 번호로 올린다(demo_monitor.py).
    """
    label = payload.track_label(label or track_id)
    if not label:
        return None
    confirmed = max(0.0, min(100.0, float(score)))
    primary = codes[0] if codes else ''
    out = {
        'event_id': event_id,
        'vehicle_code': vehicle_code,
        'track_id': label,
        'confirmed_score': round(confirmed, 2),
        'confirmed_at': payload.now_iso(when),
        'evidence': {
            'summary': buffer.summary(confirmed, primary, model_version, started_at),
            'timeline': buffer.timeline(confirmed),
        },
    }
    if location_label:
        out['location_label'] = location_label[:200]
    return out
