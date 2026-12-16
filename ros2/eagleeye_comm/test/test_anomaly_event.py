# -*- coding: utf-8 -*-
"""사건 등록 본문 — 백엔드 검증 규칙을 그대로 지킨다 (S15P21A205-231).

`backend/src/services/anomalyEvents.ts` 는 evidence 를 실으면 셋을 다 맞춰야 받는다. 하나라도 어긋나면
400 이고 관제 화면에 사건 카드가 안 뜬다 — 그래서 규칙을 테스트로 박아 둔다.

    timeline 길이 == summary.window_sec
    timeline[i].t == i
    timeline[-1].score == confirmed_score
"""

import pytest

from eagleeye_comm import payload
from eagleeye_comm.anomaly_event import REQUIRED_RATIO, THRESHOLD, OpenEvent, ScoreBuffer, body


def filled(window=5, scores=(10.0, 30.0, 70.0, 80.0, 90.0), reasons=None):
    buf = ScoreBuffer(window_sec=window)
    for k, score in enumerate(scores):
        buf.add(float(k), score, '' if reasons is None else reasons[k])
    return buf


def test_timeline_matches_the_backend_rules():
    buf = filled()
    line = buf.timeline(90.0)
    assert len(line) == buf.window_sec                       # 길이 == window_sec
    assert [row['t'] for row in line] == list(range(5))      # t 는 0..n-1
    assert line[-1]['score'] == 90.0                         # 마지막이 확정 점수


def test_short_history_is_padded_from_the_front():
    """순찰을 막 시작해 표본이 모자라도 올릴 수 있어야 한다 — 빈 채로 보내면 400 이다."""
    buf = ScoreBuffer(window_sec=6)
    buf.add(0.0, 70.0)
    buf.add(1.0, 80.0)
    line = buf.timeline(80.0)
    assert len(line) == 6 and [row['t'] for row in line] == list(range(6))
    assert line[0]['score'] == 70.0 and line[-1]['score'] == 80.0


def test_empty_history_still_makes_a_valid_timeline():
    line = ScoreBuffer(window_sec=3).timeline(72.0)
    assert len(line) == 3 and [row['t'] for row in line] == [0, 1, 2]
    assert line[-1]['score'] == 72.0


def test_same_second_overwrites_instead_of_appending():
    """판단 상태는 10 Hz 로 오는데 백엔드는 1 s 간격이다 — 같은 초는 마지막 값을 쓴다."""
    buf = ScoreBuffer(window_sec=4)
    for score in (10.0, 20.0, 30.0):
        buf.add(0.4, score)
    buf.add(1.0, 40.0)
    assert [row[1] for row in buf.rows] == [30.0, 40.0]


def test_window_keeps_only_the_last_samples():
    buf = ScoreBuffer(window_sec=3)
    for k in range(10):
        buf.add(float(k), float(k))
    assert [row[1] for row in buf.rows] == [7.0, 8.0, 9.0]


def test_summary_counts_above_threshold_and_caps_reason_counts():
    buf = filled(reasons=['', '', 'SWERVE', 'SWERVE', 'LANE_CROSS'])
    out = buf.summary(90.0, 'SWERVE', 'rule_baseline_v1')
    assert out['threshold'] == THRESHOLD and out['window_sec'] == 5
    assert out['above_sec'] == 3 and out['above_ratio'] == pytest.approx(0.6)
    assert out['required_ratio'] == REQUIRED_RATIO
    assert out['reason_counts'] == {'SWERVE': 2, 'LANE_CROSS': 1}
    assert all(value <= out['window_sec'] for value in out['reason_counts'].values())


def test_body_uses_the_string_track_label():
    """백엔드 track_id 는 문자열이다 — 텔레메트리와 같은 표기여야 관제가 같은 차로 묶는다."""
    out = body('PV_001', 'e1', 17, 72.0, filled(), codes=['SWERVE', 'LANE_CROSS'])
    assert out['track_id'] == 'TRACK-17' and out['vehicle_code'] == 'PV_001'
    assert out['confirmed_score'] == 72.0
    assert out['evidence']['summary']['primary_reason'] == 'SWERVE'
    assert out['confirmed_at'].endswith('Z') or '+' in out['confirmed_at']


def test_body_is_none_without_a_target():
    assert body('PV_001', 'e1', 0, 72.0, filled()) is None


def test_body_evidence_is_self_consistent():
    """본문 하나로 세 규칙을 다시 확인한다 — 여기가 백엔드와 만나는 자리다."""
    out = body('PV_001', 'e1', 3, 66.0, filled(window=5))
    summary, timeline = out['evidence']['summary'], out['evidence']['timeline']
    assert len(timeline) == summary['window_sec']
    assert all(row['t'] == index for index, row in enumerate(timeline))
    assert timeline[-1]['score'] == out['confirmed_score']


# ── 사건 닫기 — 백엔드는 reason TARGET_LOST · 추적 아님 · event_id(없으면 지금 번호)로 닫는다 ──
EVENT = '11111111-2222-3333-4444-555555555555'
OTHER = '99999999-2222-3333-4444-555555555555'


def test_released_event_is_due_once_off_tracking():
    ev = OpenEvent()
    ev.registered(EVENT, 17)
    assert ev.due(payload.PATROLLING) == []                  # 놓기 전에는 없다
    assert ev.released(EVENT, 17)
    assert ev.due(payload.PATROLLING) == [(EVENT, 17, True)]
    ev.done(EVENT)
    assert ev.due(payload.PATROLLING) == []                  # 한 번만


def test_release_seen_while_still_tracking_waits():
    """ABORT 사건이 상태보다 먼저 오면 — 백엔드는 TRACKING 이면 안 닫는다. 추적을 벗어날 때 나간다."""
    ev = OpenEvent()
    ev.registered(EVENT, 17)
    ev.released(EVENT, 17)
    assert ev.due(payload.TRACKING) == []
    assert ev.due(payload.RETURNING) == [(EVENT, 17, True)]
    assert ev.due(payload.ERROR) == [(EVENT, 17, True)]      # 안전 ABORT 로 놓아도 닫는다


def test_unknown_event_is_still_closed_and_flagged_for_the_track_fallback():
    """comm 재기동 · 등록 응답 시간 초과 — 등록을 몰라도 닫는다. 트랙 번호로도 보내라고 알린다."""
    ev = OpenEvent()
    assert ev.released(EVENT, 23)
    assert ev.due(payload.PATROLLING) == [(EVENT, 23, False)]


def test_pending_close_survives_a_new_registration():
    """끊긴 사이 다른 차 사건이 등록돼도 앞 사건의 닫기 대기는 남는다."""
    ev = OpenEvent()
    ev.registered(EVENT, 17)
    ev.released(EVENT, 17)
    ev.registered(OTHER, 21)
    assert ev.due(payload.PATROLLING) == [(EVENT, 17, True)]


def test_same_release_twice_is_one_close_and_empty_id_is_ignored():
    ev = OpenEvent()
    assert ev.released(EVENT, 17) and not ev.released(EVENT, 17)
    assert not ev.released('', 17)
    assert len(ev.due(payload.PATROLLING)) == 1


def test_release_without_track_uses_the_registered_track():
    ev = OpenEvent()
    ev.registered(EVENT, 17)
    ev.released(EVENT, 0)
    assert ev.due(payload.PATROLLING) == [(EVENT, 17, True)]


def test_status_changed_carries_the_event_id_for_the_backend():
    msg = payload.status_changed('PV_001', payload.STATE_PATROL, 0, payload.REASON_TARGET_LOST, event_id=EVENT)
    assert msg['data']['event_id'] == EVENT
    assert msg['data']['reason'] == 'TARGET_LOST'
    assert msg['data']['operating_status'] == payload.PATROLLING
