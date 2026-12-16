# -*- coding: utf-8 -*-
"""판단이 놓은 사건을 관제가 닫게 하는 흐름 — `CommNode.on_state` · `on_event` · `_flush_closes` 를 가짜 채널로.

2026-09-26 검토에서 나온 두 경우를 박는다.
  - 대상을 놓는 순간 끊겨 있었다 → 다시 붙었을 때 상태가 그대로여도 닫기가 나가야 한다
  - 관찰 · 보고 중에 놓았다(상태가 PATROLLING 그대로) → 상태 전이가 없어도 닫기가 나가야 한다
"""

import types

import pytest

pytest.importorskip('rclpy')

from eagleeye_comm import comm_node as cn, payload  # noqa: E402
from eagleeye_comm.anomaly_event import OpenEvent  # noqa: E402
from eagleeye_comm.command_result import CommandWatch  # noqa: E402
from eagleeye_msgs.msg import SuspectEvent  # noqa: E402

EVENT = '11111111-2222-3333-4444-555555555555'


class Chan:
    def __init__(self, connected=True):
        self.connected, self.sent = connected, []

    def send(self, message):
        if not self.connected:
            return False
        self.sent.append(message['data'])
        return True


class Log:
    def info(self, *_, **__):
        pass

    warn = error = info


def node(connected=True):
    fake = types.SimpleNamespace(
        monitoring_patrol=None, state=None, state_at=None, sent_status=None, command_at=None, vehicle_code='PV_001',
        watch=CommandWatch(), open_event=OpenEvent(), channel=Chan(connected), log_=Log(), demo=None)
    fake._label = lambda target: cn.CommNode._label(fake, target)
    fake._resume_watch = lambda: None
    fake._note_score = lambda msg: None
    fake._report = lambda done: None
    fake._send = lambda m: fake.channel.send(m)
    fake._connected = lambda: cn.CommNode._connected(fake)
    fake._flush_closes = lambda: cn.CommNode._flush_closes(fake)
    fake.get_logger = lambda: fake.log_
    return fake


def state(fake, value, target=0):
    cn.CommNode.on_state(fake, types.SimpleNamespace(state=value, target_id=target, hold_reason='', risk_score=0.0))


def abort(fake, track=17):
    cn.CommNode.on_event(fake, types.SimpleNamespace(event_type=SuspectEvent.EVENT_ABORT, event_id=EVENT, track_id=track))


def closes(fake):
    return [m for m in fake.channel.sent if m.get('event_id') == EVENT]


def test_tracking_released_closes_the_event():
    fake = node()
    fake.open_event.registered(EVENT, 17)
    state(fake, payload.STATE_TRACKING, 17)
    abort(fake)                                          # ABORT 가 상태보다 먼저 왔다 — 추적 중이라 기다린다
    assert closes(fake) == []
    state(fake, payload.STATE_PATROL)
    assert [(m['operating_status'], m['reason']) for m in closes(fake)] == [(payload.PATROLLING, 'TARGET_LOST')]


def test_close_goes_out_after_reconnect_even_if_status_did_not_change():
    fake = node(connected=False)
    fake.open_event.registered(EVENT, 17)
    state(fake, payload.STATE_TRACKING, 17)
    state(fake, payload.STATE_PATROL)
    abort(fake)
    assert fake.channel.sent == []                       # 끊겨 있다 — 아무것도 못 보냈다
    fake.channel.connected = True
    state(fake, payload.STATE_PATROL)                    # 다시 붙은 뒤 첫 상태 — 상태는 그대로다
    assert len(closes(fake)) == 1
    assert any(m['operating_status'] == payload.PATROLLING and m.get('event_id') is None for m in fake.channel.sent)
    state(fake, payload.STATE_PATROL)
    assert len(closes(fake)) == 1, '한 번만 보낸다'


def test_release_during_observe_closes_without_a_status_change():
    """관찰 · 보고는 백엔드에 PATROLLING 이다 — 놓아도 상태 전이가 없다."""
    fake = node()
    fake.open_event.registered(EVENT, 17)
    state(fake, payload.STATE_REPORT, 17)
    abort(fake)
    assert len(closes(fake)) == 1


def test_unknown_event_also_closes_by_track_label():
    """comm 을 다시 띄워 등록을 모른다 — 번호로 닫고, 트랙 번호로도 한 번 더 보낸다."""
    fake = node()
    state(fake, payload.STATE_PATROL)
    abort(fake, track=23)
    assert len(closes(fake)) == 1
    by_track = [m for m in fake.channel.sent if m.get('event_id') is None and m['target_track_id'] == 'TRACK-23']
    assert len(by_track) == 1 and by_track[0]['reason'] == 'TARGET_LOST'


# ── 관제 표시 모의 AI(demo_monitor) — REPORT 를 확정까지 들고 있다가 올리고, 놓으면 그 번호로 닫는다 ──

class Rest:
    available, last_error = True, ''

    def __init__(self):
        self.posts = []

    def post(self, path, body):
        self.posts.append((path, body))
        return True


def demo_node():
    import json as _json
    from eagleeye_comm import demo_monitor
    fake = node()
    fake.demo = demo_monitor.DemoLink(cn.suspect_fix.TRUTH_ID)
    fake.rest, fake.event_sent, fake.observe_at, fake.scores = Rest(), set(), {}, {}
    fake._post_demo_event = lambda: cn.CommNode._post_demo_event(fake)
    fake._hold_demo_event = lambda msg: cn.CommNode._hold_demo_event(fake, msg)

    def frame(stage, score):
        cn.CommNode.on_demo_monitor(fake, types.SimpleNamespace(data=_json.dumps({
            'stage': stage, 'targets': [{'track_id': 'TRACK-23', 'speed_kph': 40.0, 'risk_score': score, 'stage': stage}],
            'suspect': {'track_id': 'TRACK-23', 'risk_score': score, 'reason': 'SWERVE'}})))
    return fake, frame


def report(fake, track):
    cn.CommNode.on_event(fake, types.SimpleNamespace(event_type=SuspectEvent.EVENT_REPORT, event_id=EVENT,
                                                     track_id=track, risk_score=10.0, evidence_codes=[]))


def test_demo_report_waits_for_confirm_and_closes_by_its_event_id():
    fake, frame = demo_node()
    truth = cn.suspect_fix.TRUTH_ID
    frame('SUSPECT', 52.0)
    report(fake, truth)                                   # 1차 구간 끝 — 판단 REPORT(의심)
    assert fake.rest.posts == []
    state(fake, payload.STATE_TRACKING, truth)
    assert fake.channel.sent[-1]['target_track_id'] == 'TRACK-23'     # 참값 대상은 SUSPECT 의 모의 번호로
    frame('CONFIRMED', 81.0)                              # 2차 구간 끝 — 확정
    [(path, body)] = fake.rest.posts
    assert body['event_id'] == EVENT and body['track_id'] == 'TRACK-23' and body['confirmed_score'] == 81.0
    frame('CONFIRMED', 82.0)
    assert len(fake.rest.posts) == 1                      # 한 번만
    abort(fake, truth)
    state(fake, payload.STATE_PATROL)
    assert [m['reason'] for m in closes(fake)] == ['TARGET_LOST']


def test_demo_release_before_confirm_posts_nothing():
    fake, frame = demo_node()
    frame('SUSPECT', 52.0)
    report(fake, cn.suspect_fix.TRUTH_ID)
    abort(fake, cn.suspect_fix.TRUTH_ID)
    state(fake, payload.STATE_PATROL)
    assert fake.rest.posts == [] and closes(fake) == []
