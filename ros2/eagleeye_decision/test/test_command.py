"""관제 명령 해석 — command.request data · 봉투 · track_id 형식 · 잘못된 글 · 같은 command_id 한 번만."""

import json

import pytest

from eagleeye_decision import command


def test_parses_backend_command_request_data():
    c = command.parse(json.dumps({
        'command_id': 'c1', 'command_type': 'return_to_patrol', 'session_id': 's1', 'vehicle_code': 'PV_001',
        'route_code': 'ROUTE_A', 'scenario_id': None, 'event_id': 'e1', 'track_id': 'TRACK-17'}))
    assert c == command.Command('c1', 'RETURN_TO_PATROL', 'e1', 17, 's1', 'PV_001', 'ROUTE_A')


def test_envelope_integer_track_and_nulls():
    c = command.parse(json.dumps({'type': 'command.request', 'message_id': 'm1',
                                  'data': {'command_id': 'c2', 'command_type': 'START_TRACKING', 'track_id': 5,
                                           'event_id': None}}))
    assert (c.command_type, c.track_id, c.event_id, c.session_id) == ('START_TRACKING', 5, '', '')
    assert command.parse('{"command_type": "STOP_PATROLLING"}').track_id == 0


@pytest.mark.parametrize('text', ['not json', '[]', '{}', '{"command_type": " "}',
                                  '{"command_type": "X", "track_id": "abc"}', '{"command_type": "X", "track_id": true}'])
def test_unreadable_text_raises(text):
    with pytest.raises(command.CommandError):
        command.parse(text)


def test_log_handles_each_command_id_once():
    log = command.CommandLog(keep=2)
    a, b, c = (command.Command(i, 'START_PATROL', '', 0, '', '', '') for i in 'abc')
    assert log.fresh(a) and not log.fresh(a)
    assert log.fresh(b) and log.fresh(c)
    assert log.fresh(a)                                   # 오래돼 잊었다
    anonymous = command.Command('', 'START_PATROL', '', 0, '', '', '')
    assert log.fresh(anonymous) and log.fresh(anonymous)


# ── 관제 명령 거르기 — 사건 번호가 기준이다(전체 검토 #26) ──
OPEN = '11111111-2222-3333-4444-555555555555'


def cmd(event_id='', track_id=0, kind='RETURN_TO_PATROL'):
    return command.Command('c1', kind, event_id, track_id, 's1', 'PV_001', '')


def test_same_event_is_accepted_even_after_the_target_number_moved():
    """등록 때 #17 이었는데 번호 다시 잇기로 지금 대상이 #23 — 같은 사건이면 받는다."""
    assert command.reject_reason(cmd(OPEN, 17), OPEN, 23) is None


def test_other_event_is_rejected():
    assert command.reject_reason(cmd('99999999-2222-3333-4444-555555555555', 23), OPEN, 23)


def test_track_is_checked_only_without_an_event():
    assert command.reject_reason(cmd('', 17), OPEN, 23)              # 사건 번호 없이 다른 대상
    assert command.reject_reason(cmd(OPEN, 17), None, 23)             # 열린 사건이 없다 — 번호로 가린다
    assert command.reject_reason(cmd('', 23), OPEN, 23) is None


def test_commands_without_target_pass():
    assert command.reject_reason(cmd(), OPEN, 23) is None                            # 번호 · 사건 없는 명령
    assert command.reject_reason(cmd('', 17, 'START_PATROL'), None, 0) is None       # 대상이 없을 때
