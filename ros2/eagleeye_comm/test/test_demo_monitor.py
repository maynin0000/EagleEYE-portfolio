# -*- coding: utf-8 -*-
"""관제 표시 모의 AI → 관제 — 프레임을 주변 차량 정보로, 확정 단계를 사건 등록으로.

지키려는 것 —

  · 점수 전 차는 **싣지 않는다**(TRACK- 번호는 프런트가 0 도 점수로 보인다). 문구는 의심 · 확정 차가 이상 주행 종류,
    나머지가 「특이 행동 없음」 이다
  · **판단 REPORT(의심 단계)는 올리지 않고 들고 있다가, 확정 프레임에 그 event_id 로** 올린다
  · 사건 본문이 백엔드 검증(timeline 60 · t 0.. · 마지막 = 확정 점수)을 지나고, track_id 는 SUSPECT 의 TRACK 번호다
  · 빈 · 늦은 프레임에는 **마지막 목록을 HOLD_SEC 동안 다시 보낸다** — 관제 패널이 깜박이지 않게. 지나면 원래대로 비운다
  · 확정 전에 대상을 놓으면 들고 있던 REPORT 를 버린다. 새 주행이면 지난 이력 · 등록을 들고 가지 않는다
"""
import json

import pytest

from eagleeye_comm import anomaly_event, demo_monitor, payload

TRUTH = 900_000
EVENT = '7c1a4b8e-2f7d-4c55-9d7e-3f1b0a6f2e11'


def frame(stage='NORMAL', score=12.0, targets=None, label='TRACK-23'):
    targets = targets if targets is not None else [
        {'track_id': 'TRACK-17', 'speed_kph': 42.1, 'risk_score': 9.4, 'stage': None},
        {'track_id': label, 'speed_kph': 38.4, 'risk_score': score, 'stage': stage},
        {'track_id': 'TRACK-26', 'speed_kph': 30.0, 'risk_score': None, 'stage': None},
    ]
    return json.dumps({'source': 'demo_monitor', 'sent_at': 0.0, 'stage': stage, 'targets': targets,
                       'suspect': {'track_id': label, 'risk_score': score, 'reason': 'SWERVE', 'visible': True}})


def feed(link, t0, t1, stage, score):
    t = t0
    while t < t1:
        link.receive(frame(stage, score), t)
        t += 0.2
    return t


def test_entries_follow_frontend_wording_and_colors():
    rows = {e['track_id']: e for e in demo_monitor.entries(demo_monitor.parse(frame('SUSPECT', 51.3)))}
    assert rows['TRACK-17'] == {'track_id': 'TRACK-17', 'speed_kph': 42.1, 'risk_score': 9.4, 'risk_level': 'LOW',
                                'behavior': '특이 행동 없음'}
    assert rows['TRACK-23']['risk_level'] == 'MEDIUM' and rows['TRACK-23']['behavior'] == '차선 내 좌우 흔들림'
    assert 'TRACK-26' not in rows                                          # 점수 전 — 0 점으로 보이지 않게 뺀다
    confirmed = {e['track_id']: e for e in demo_monitor.entries(demo_monitor.parse(frame('CONFIRMED', 81.0)))}
    assert confirmed['TRACK-23']['risk_level'] == 'HIGH' and confirmed['TRACK-23']['behavior'] == '차선 내 좌우 흔들림'
    assert all('AI' not in e['behavior'] for e in confirmed.values())


@pytest.mark.parametrize('raw', ['nope', '{}', json.dumps({'stage': 'X', 'targets': []}),
                                 json.dumps({'stage': 'NORMAL', 'targets': [{'track_id': 5}]}),
                                 json.dumps({'stage': 'NORMAL', 'targets': [{'track_id': 'TRACK-17', 'risk_score': 'hi'}]})])
def test_bad_frames_are_rejected(raw):
    with pytest.raises(demo_monitor.FrameError):
        demo_monitor.parse(raw)


def test_stale_frame_falls_back_after_hold():
    link = demo_monitor.DemoLink(TRUTH, hold_sec=15.0)
    assert link.entries(0.0) is None
    link.receive(frame(), 10.0)
    sent = link.entries(11.0)
    assert sent
    assert link.entries(10.0 + demo_monitor.FRESH_SEC + 0.1) == sent     # 늦어도 마지막 목록을 다시
    assert link.entries(11.0 + 15.0 + 0.1) is None                       # HOLD_SEC 넘으면 원래 길로


def test_empty_frame_keeps_the_last_list_until_hold_runs_out():
    link = demo_monitor.DemoLink(TRUTH, hold_sec=15.0)
    link.receive(frame(), 0.0)
    sent = link.entries(0.0)
    link.receive(frame(targets=[]), 1.0)                                 # 보이는 차 없음
    assert link.entries(1.0) == sent
    link.receive(frame(targets=[]), 15.5)
    assert link.entries(15.5) == []                                      # 살아 있는 빈 프레임 — 이제 비운다
    link.receive(frame(score=20.0), 16.0)
    assert {e['track_id'] for e in link.entries(16.0)} == {'TRACK-17', 'TRACK-23'}


def test_new_run_does_not_show_the_last_runs_list():
    link = demo_monitor.DemoLink(TRUTH)
    link.receive(frame('CONFIRMED', 80.0), 0.0)
    link.entries(0.0)
    link.receive(frame('NORMAL', 12.0, targets=[]), 1.0)                 # 단계가 뒤로 — 새 주행
    assert link.entries(1.0) == []


def test_report_is_held_until_confirmed_then_posted_with_its_event_id():
    link = demo_monitor.DemoLink(TRUTH)
    t = feed(link, 0.0, 20.0, 'NORMAL', 14.0)
    t = feed(link, t, 25.0, 'SUSPECT', 52.0)
    assert link.hold_report(EVENT, TRUTH, ['LANE_TOUCH'])
    t = feed(link, t, 60.0, 'SUSPECT', 56.0)
    assert link.due(t) is None                               # 의심 — 아직 안 올린다
    t = feed(link, t, 80.0, 'SUSPECT', 72.0)                  # 2차 구간 — 기준 위
    link.receive(frame('CONFIRMED', 78.5), t)
    due = link.due(t)
    assert due['event_id'] == EVENT and due['from_report'] and due['codes'] == ['SWERVE', 'LANE_TOUCH']
    body = link.body('PV_001', due)
    assert body['event_id'] == EVENT and body['track_id'] == 'TRACK-23' and body['confirmed_score'] == 78.5
    timeline, summary = body['evidence']['timeline'], body['evidence']['summary']
    # 백엔드 anomalyEvents.ts validateEvidence
    assert len(timeline) == summary['window_sec'] == 60
    assert [p['t'] for p in timeline] == list(range(60))
    assert timeline[-1]['score'] == body['confirmed_score']
    assert summary['above_sec'] >= 15 and summary['reason_counts']['SWERVE'] <= 60
    assert summary['model_version'] == demo_monitor.MODEL_VERSION and summary['observation_started_at']
    assert any(p['score'] < 65 for p in timeline) and timeline[-10]['score'] >= 65
    link.mark_posted(due)
    assert link.due(t + 10.0) is None                        # 한 번만
    assert not link.hold_report('another', TRUTH)


def test_confirm_without_report_gets_a_new_uuid_and_retries_after_failure():
    link = demo_monitor.DemoLink(TRUTH, retry_sec=5.0)
    link.receive(frame('CONFIRMED', 80.0), 0.0)
    first = link.due(0.0)
    assert not first['from_report'] and len(first['event_id']) == 36
    assert link.due(1.0) is None                             # 실패 뒤 곧바로 다시 부르지 않는다
    again = link.due(5.5)
    assert again['event_id'] == first['event_id']            # 같은 사건으로 다시 — 두 번 등록되지 않게


def test_release_before_confirm_drops_the_held_report():
    link = demo_monitor.DemoLink(TRUTH)
    link.receive(frame('SUSPECT', 50.0), 0.0)
    link.hold_report(EVENT, TRUTH)
    assert link.drop_report(EVENT)
    assert not link.drop_report(EVENT)
    link.receive(frame('CONFIRMED', 80.0), 1.0)
    assert link.due(1.0)['event_id'] != EVENT


def test_new_run_starts_clean():
    link = demo_monitor.DemoLink(TRUTH)
    feed(link, 0.0, 10.0, 'CONFIRMED', 80.0)
    link.hold_report(EVENT, TRUTH)
    link.mark_posted(link.due(10.0))
    link.receive(frame('NORMAL', 12.0), 20.0)                # 단계가 뒤로 — 새 주행
    assert link.posted is None and link.report is None
    assert all(score == 12.0 for _, score, _ in link.buffer.rows)


def test_truth_target_is_shown_as_the_suspect_camera_label():
    link = demo_monitor.DemoLink(TRUTH)
    assert link.label_for(TRUTH) == TRUTH                    # 프레임 전 — 번호 그대로
    link.receive(frame('SUSPECT', 50.0), 0.0)
    assert link.label_for(TRUTH) == 'TRACK-23'
    assert link.label_for(17) == 17
    assert payload.track_label(link.label_for(TRUTH)) == 'TRACK-23'
    assert payload.track_label(17) == 'TRACK-17'
    assert payload.track_label('CAM-0') is None and payload.track_label('bogus') is None
    msg = payload.status_changed('PV_001', payload.STATE_TRACKING, link.label_for(TRUTH), 'AUTO')
    assert msg['data']['target_track_id'] == 'TRACK-23'


def test_body_label_override_keeps_the_old_default():
    buf = anomaly_event.ScoreBuffer()
    assert anomaly_event.body('PV_001', EVENT, 17, 70.0, buf)['track_id'] == 'TRACK-17'
    assert anomaly_event.body('PV_001', EVENT, 17, 70.0, buf, label='CAM-4')['track_id'] == 'CAM-4'
