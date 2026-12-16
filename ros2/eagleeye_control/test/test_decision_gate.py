"""DecisionGate — 판단 지령이 PATROL 이고 최신일 때만 주행한다."""

import pytest

from eagleeye_control.decision_gate import MODE_NAMES, MODE_PATROL, STATE_NAMES, DecisionGate

MODE_HOLD = 2
MODE_RETURN = 3


def test_no_command_yet_blocks():
    assert DecisionGate(1.0).blocked(now=100.0) == '판단 지령 없음'


def test_fresh_patrol_drives():
    gate = DecisionGate(1.0)
    gate.update(MODE_PATROL, now=100.0)
    assert gate.blocked(now=100.9) is None


def test_stale_patrol_blocks():
    gate = DecisionGate(1.0)
    gate.update(MODE_PATROL, now=100.0)
    assert gate.blocked(now=101.2) == '판단 지령 끊김 1.2 s'


def test_hold_blocks_even_when_fresh():
    gate = DecisionGate(1.0)
    gate.update(MODE_HOLD, now=100.0)
    assert gate.blocked(now=100.0) == '판단 HOLD'


def test_fresh_return_drives():
    gate = DecisionGate(1.0)
    gate.update(MODE_RETURN, now=100.0)
    assert gate.blocked(now=100.5) is None


def test_drives_again_when_commands_resume():
    gate = DecisionGate(1.0)
    gate.update(MODE_PATROL, now=100.0)
    assert gate.blocked(now=105.0)
    gate.update(MODE_PATROL, now=105.0)
    assert gate.blocked(now=105.1) is None


def test_codes_match_messages():
    msgs = pytest.importorskip('eagleeye_msgs.msg')
    for value, name in MODE_NAMES.items():
        assert getattr(msgs.FollowTarget, f'MODE_{name}') == value
    for value, name in STATE_NAMES.items():
        assert getattr(msgs.PatrolState, f'STATE_{name}') == value


def test_fresh_follow_drives_and_keeps_the_target_until_another_mode():
    mode_follow = 1
    gate = DecisionGate(1.0)
    gate.update(mode_follow, now=100.0, target_id=7, desired_gap=30.0, desired_speed=8.0)
    assert gate.blocked(now=100.5) is None
    assert (gate.target_id, gate.desired_gap, gate.desired_speed) == (7, 30.0, 8.0)
    gate.update(MODE_PATROL, now=101.0)
    assert (gate.target_id, gate.desired_gap, gate.desired_speed) == (0, 0.0, 0.0)
