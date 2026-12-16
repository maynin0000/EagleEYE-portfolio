# -*- coding: utf-8 -*-
"""`DecisionNode._hint_step` — 받아 둔 시연 힌트로 트랙을 골라 REPORT 로 들어가는 틱 처리.

노드를 띄우지 않고 `_hint_step` 이 건드리는 것만 갖춘 가짜 self 로 부른다(test_route_recovery 와 같은 방식).
추종 범위 판정(follow_view)은 경로가 있어야 하므로 바꿔 끼운다 — 여기서 볼 것은 재시도 · 결과 · 상태 전이다.
"""

import json
import types

import pytest

from eagleeye_decision import decision_node as dn
from eagleeye_decision import demo_hint
from eagleeye_decision.patrol_fsm import PatrolFsm, State
from eagleeye_decision.target import Follow, TargetConfig, TrackState


class Pose:
    x, y, yaw, v = 0.0, 0.0, 0.0, 8.0


class FakeLogger:
    def __init__(self):
        self.said = []

    def warn(self, text, **_):
        self.said.append(text)

    info = error = warn


class FakePub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(json.loads(msg.data))


@pytest.fixture(autouse=True)
def everything_followable(monkeypatch):
    monkeypatch.setattr(dn, 'follow_view', lambda *a, **k: Follow(10.0, 0.0, 5.0))


def node(tracks, now=100.0, truth=False):
    fake = types.SimpleNamespace(
        _hint=None, hint_rules=demo_hint.HintRules(enabled=True, truth_target=truth), fsm=PatrolFsm(),
        track_states=tracks, keeper=types.SimpleNamespace(last=None), points=[(0, 0), (1, 0)], closed=False,
        hint=0, target_cfg=TargetConfig(), tracks_at=now, scorer=types.SimpleNamespace(tracks={}),
        _hint_forced=False, pub_hint_result=FakePub(), logger=FakeLogger())
    fake.get_logger = lambda: fake.logger
    fake._hint_result = lambda *a, **k: dn.DecisionNode._hint_result(fake, *a, **k)
    for name in ('_truth_state', '_truth_hint_step', '_truth_pair_track', '_truth_view'):
        setattr(fake, name, getattr(dn.DecisionNode, name).__get__(fake))
    return fake


def tick(fake, now):
    fake.tracks_at = now                                                # 인지 트랙은 계속 들어온다
    return dn.DecisionNode._hint_step(fake, now, Pose())


def give(fake, at, x=50.0, y=0.0):
    h = demo_hint.parse(json.dumps({'hint_id': 'h-1', 'x': x, 'y': y, 'vx': 0.0, 'vy': 0.0}))
    fake._hint = {'hint': h, 'at': at, 'age': 0.0, 'reason': '처리 전'}


def test_matching_track_enters_report_and_reports_ok():
    fake = node({7: TrackState(51.0, 0.0, 0.0, 0.0)})
    give(fake, 100.0)
    d = dn.DecisionNode._hint_step(fake, 100.1, Pose())
    assert (d.state, d.target_id) == (State.REPORT, 7)
    assert fake._hint is None and fake._hint_forced
    assert fake.pub_hint_result.sent[-1]['ok'] and fake.pub_hint_result.sent[-1]['track_id'] == 7


def test_no_match_keeps_retrying_then_gives_up():
    fake = node({7: TrackState(90.0, 0.0, 0.0, 0.0)})
    give(fake, 100.0)
    assert tick(fake, 101.0) is None
    assert fake._hint is not None and not fake.pub_hint_result.sent     # 아직 기다린다
    fake.track_states = {8: TrackState(50.5, 0.0, 0.0, 0.0)}             # 인지가 잡았다
    assert tick(fake, 102.0).target_id == 8


def test_expired_hint_reports_failure_with_last_reason():
    fake = node({7: TrackState(90.0, 0.0, 0.0, 0.0)})
    give(fake, 100.0)
    tick(fake, 101.0)
    assert tick(fake, 103.5) is None
    sent = fake.pub_hint_result.sent[-1]
    assert not sent['ok'] and '#7' in sent['reason'] and fake._hint is None


def test_stale_tracks_wait_instead_of_matching():
    fake = node({7: TrackState(50.0, 0.0, 0.0, 0.0)}, now=90.0)
    give(fake, 100.0)
    assert dn.DecisionNode._hint_step(fake, 100.1, Pose()) is None
    assert fake._hint['reason'] == '인지 트랙 끊김'


def test_already_tracking_the_same_car_is_ok_without_new_report():
    fake = node({7: TrackState(50.0, 0.0, 0.0, 0.0)})
    fake.fsm.force_report(7, now=99.0)
    fake.fsm.state = State.TRACKING
    give(fake, 100.0)
    assert dn.DecisionNode._hint_step(fake, 100.1, Pose()) is None
    sent = fake.pub_hint_result.sent[-1]
    assert sent['ok'] and sent['track_id'] == 7 and 'TRACKING' in sent['reason']


def test_tracking_another_car_is_refused():
    fake = node({7: TrackState(10.0, 0.0, 0.0, 0.0), 8: TrackState(50.0, 0.0, 0.0, 0.0)})
    fake.fsm.force_report(7, now=99.0)
    fake.fsm.state = State.TRACKING
    give(fake, 100.0)
    dn.DecisionNode._hint_step(fake, 100.1, Pose())
    sent = fake.pub_hint_result.sent[-1]
    assert not sent['ok'] and fake.fsm.target == 7


# ── 추적 중 SUSPECT 확인 (_suspect_guard) ─────────────────
from eagleeye_common import suspect_fix  # noqa: E402


def guarded(tracks, target=7, fix_x=50.0, now=100.0):
    fake = node(tracks, now=now)
    fake.fsm.force_report(target, now=now - 1.0)
    fake._hint_forced = True
    fake.fix = suspect_fix.FixHolder()
    fake.fix.receive(suspect_fix.Fix(fix_x, 0.0, 10.0, 0.0, None), now, 0.0)
    fake._fix_miss, fake._fix_text = False, ''
    fake.scorer = types.SimpleNamespace(tracks={}, inherit=lambda new, old: None)
    dn.DecisionNode._suspect_guard(fake, now)
    return fake


def test_guard_keeps_a_target_at_the_suspect_spot():
    fake = guarded({7: TrackState(51.0, 0.5, 10.0, 0.0)})
    assert fake.fsm.target == 7 and not fake._fix_miss and '1.1 m' in fake._fix_text


def test_guard_moves_off_a_parallel_car():
    """번호 잇기가 나란히 달리는 차(#210)로 옮겨 갔다 — SUSPECT 자리의 #147 로 되돌린다."""
    fake = guarded({210: TrackState(50.0, 3.6, 10.0, 0.0), 147: TrackState(51.0, 0.2, 10.0, 0.0)}, target=210)
    assert fake.fsm.target == 147 and not fake._fix_miss
    assert any('SUSPECT 확인' in t for t in fake.logger.said)


def test_guard_marks_a_miss_when_nothing_is_at_the_suspect_spot():
    fake = guarded({7: TrackState(50.0, 3.6, 10.0, 0.0)})
    assert fake.fsm.target == 7 and fake._fix_miss


def test_guard_does_nothing_without_a_fresh_fix():
    fake = guarded({7: TrackState(50.0, 3.6, 10.0, 0.0)}, now=100.0)
    fake.fix.at = 90.0                                           # 10 s 전 위치 — 늙었다
    dn.DecisionNode._suspect_guard(fake, 100.0)
    assert fake.fsm.target == 7 and not fake._fix_miss


# ── 참값 대상 (demo_hint.truth_target · S15P21A205-238) ────

TRUTH = suspect_fix.TRUTH_ID


def truth_node(tracks=None, now=100.0, fix_at=100.0, fix=(50.0, 0.0, 10.0, 0.0)):
    fake = node(tracks or {}, now=now, truth=True)
    fake.fix = suspect_fix.FixHolder()
    if fix is not None:
        fake.fix.receive(suspect_fix.Fix(*fix, None), fix_at, 0.0)
    fake._truth_pair, fake._fix_miss, fake._fix_text = 0, False, ''
    fake.fusion = types.SimpleNamespace(fuse=lambda now, n, rule, codes: (rule, list(codes), 1.0))
    return fake


def test_truth_hint_enters_report_without_any_perception_track():
    """인지가 SUSPECT 를 못 봐도(트랙 0개) 참값으로 곧바로 REPORT — 대상 번호는 TRUTH_ID."""
    fake = truth_node({})
    give(fake, 100.0)
    d = dn.DecisionNode._hint_step(fake, 100.1, Pose())
    assert (d.state, d.target_id) == (State.REPORT, TRUTH) and fake._hint_forced and fake._hint is None
    sent = fake.pub_hint_result.sent[-1]
    assert sent['ok'] and sent['track_id'] == TRUTH


def test_truth_hint_waits_while_the_truth_is_stale():
    fake = truth_node(fix_at=90.0)                             # 10 s 전 참값 — 늙었다
    give(fake, 100.0)
    assert dn.DecisionNode._hint_step(fake, 100.1, Pose()) is None
    assert fake._hint['reason'] == 'SUSPECT 참값 끊김'


def test_truth_hint_waits_while_the_suspect_is_out_of_follow_range(monkeypatch):
    monkeypatch.setattr(dn, 'follow_view', lambda *a, **k: None)
    fake = truth_node()
    give(fake, 100.0)
    assert dn.DecisionNode._hint_step(fake, 100.1, Pose()) is None
    assert '추종 범위 밖' in fake._hint['reason']


def test_second_hint_while_tracking_the_truth_is_ok():
    fake = truth_node()
    fake.fsm.force_report(TRUTH, now=99.0)
    fake.fsm.state = State.TRACKING
    give(fake, 100.0)
    assert dn.DecisionNode._hint_step(fake, 100.1, Pose()) is None
    assert fake.pub_hint_result.sent[-1]['ok'] and fake.fsm.target == TRUTH


def test_guard_never_moves_the_truth_target_to_a_perception_track():
    """참값 대상은 SUSPECT 자리의 인지 트랙을 짝으로만 둔다 — 대상 번호는 그대로."""
    fake = truth_node({147: TrackState(51.0, 0.2, 10.0, 0.0), 210: TrackState(50.0, 3.6, 10.0, 0.0)})
    fake.fsm.force_report(TRUTH, now=99.0)
    fake._hint_forced = True
    dn.DecisionNode._suspect_guard(fake, 100.0)
    assert fake.fsm.target == TRUTH and fake._truth_pair == 147 and not fake._fix_miss


def test_truth_view_uses_the_truth_gap_minus_the_rear(monkeypatch):
    monkeypatch.setattr(dn, 'follow_view', lambda *a, **k: Follow(12.0, 0.3, 9.0))
    fake = truth_node()
    s = dn.DecisionNode._truth_view(fake, 100.0, Pose())
    assert s.track_id == TRUTH and s.followable and s.lane_changes == 0
    assert s.gap_m == pytest.approx(12.0 - fake.hint_rules.truth_rear_m)


def test_truth_view_is_not_followable_once_the_truth_stops():
    """참값이 끊기면 못 본 것으로 둔다 — SAFE-05 가 평소대로 순찰로 돌려보낸다."""
    fake = truth_node(fix_at=98.0)
    s = dn.DecisionNode._truth_view(fake, 100.0, Pose())     # 2 s 전 참값 > FRESH_SEC
    assert s.track_id == TRUTH and not s.followable and s.gap_m is None


def test_truth_view_borrows_the_risk_of_the_paired_track():
    fake = truth_node()
    fake._truth_pair = 147
    fake.scorer = types.SimpleNamespace(tracks={147: types.SimpleNamespace(
        risk=lambda now: 42.0, codes=lambda now: ['LANE_CROSS', 'SWERVE'])})
    s = dn.DecisionNode._truth_view(fake, 100.0, Pose())
    assert s.risk == 42.0 and s.codes == 2
