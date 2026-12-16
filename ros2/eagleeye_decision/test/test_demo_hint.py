"""시연 추적 힌트 — 힌트 읽기 · 트랙 고르기(demo_hint) · 상태 머신 입구(PatrolFsm.force_report)."""

import json

import pytest

from eagleeye_decision import demo_hint
from eagleeye_decision.demo_hint import Candidate, HintRules
from eagleeye_decision.patrol_fsm import Mode, Observation, PatrolFsm, State, Suspect
from eagleeye_decision.target import TrackState

RULES = HintRules(enabled=True)


def hint(x=100.0, y=0.0, vx=10.0, vy=0.0, **kw):
    body = {'hint_id': 'h-1', 'x': x, 'y': y, 'vx': vx, 'vy': vy, **kw}
    return demo_hint.parse(json.dumps(body))


def cand(number, x, y=0.0, vx=10.0, vy=0.0, followable=True):
    return Candidate(number, TrackState(x, y, vx, vy), followable)


# ── 읽기 ─────────────────────────────────────────────────
def test_parse_reads_fields_and_defaults():
    h = demo_hint.parse('{"x": 1.5, "y": -2}')
    assert (h.x, h.y, h.vx, h.vy, h.sent_at, h.hint_id, h.map_name) == (1.5, -2.0, 0.0, 0.0, None, '', '')


@pytest.mark.parametrize('text', ['nope', '[1, 2]', '{"x": 1}', '{"x": "a", "y": 0}', '{"x": NaN, "y": 0}'])
def test_parse_rejects_bad_text(text):
    with pytest.raises(demo_hint.HintError):
        demo_hint.parse(text)


def test_result_text_is_json():
    body = json.loads(demo_hint.result_text('h', True, 17, 2.1, '', 'REPORT'))
    assert body == {'hint_id': 'h', 'ok': True, 'track_id': 17, 'distance_m': 2.1, 'reason': '', 'state': 'REPORT'}


# ── 고르기 ───────────────────────────────────────────────
def test_picks_nearest_track_to_predicted_position():
    # 0.5 s 뒤라 힌트 자리는 x 105 — 104 가 106 보다 가깝고, 100(원래 자리)은 5 m 떨어져 있다.
    pick, why = demo_hint.pick_track(hint(), [cand(1, 100.0), cand(2, 104.0), cand(3, 106.5)], 0.5, RULES)
    assert why == '' and pick.track_id == 2 and pick.distance_m == pytest.approx(1.0)


def test_rejects_tracks_outside_match_radius():
    pick, why = demo_hint.pick_track(hint(), [cand(1, 120.0)], 0.0, RULES)
    assert pick is None and '#1' in why and '밖' in why


def test_rejects_tracks_outside_follow_range():
    pick, why = demo_hint.pick_track(hint(), [cand(1, 101.0, followable=False)], 0.0, RULES)
    assert pick is None and '추종 범위 밖' in why


def test_skips_oncoming_track_even_if_closer():
    # 마주 오는 차가 더 가까워도 같은 방향 차를 고른다.
    pick, _ = demo_hint.pick_track(hint(), [cand(1, 100.5, vx=-10.0), cand(2, 103.0)], 0.0, RULES)
    assert pick.track_id == 2


def test_slow_track_skips_heading_check():
    # 갓 잡힌 트랙은 속도가 0 이다 — 방향을 모르니 거리만 본다.
    pick, _ = demo_hint.pick_track(hint(), [cand(1, 101.0, vx=0.0)], 0.0, RULES)
    assert pick.track_id == 1


def test_no_tracks():
    pick, why = demo_hint.pick_track(hint(), [], 0.0, RULES)
    assert pick is None and why


# ── 상태 머신 입구 ───────────────────────────────────────
def ok(t=0.0, suspect=None, command=''):
    return Observation(route_ready=True, offset_m=0.2, speed_mps=8.0, heading_err_deg=0.0, now=t,
                       suspect=suspect, command=command)


def sus(track=7, risk=0.0, codes=0, followable=True, gap=20.0):
    return Suspect(track_id=track, risk=risk, codes=codes, followable=followable, gap_m=gap)


def test_force_from_patrol_enters_report_then_auto_tracking():
    f = PatrolFsm()
    f.step(ok())
    d, why = f.force_report(7, now=1.0)
    assert why == '' and (d.state, d.mode, d.target_id, d.cause) == (State.REPORT, Mode.FOLLOW, 7, 'hint')
    # 위험도 0 · 근거 0 이어도 REPORT 에서 자동 추적으로 넘어간다(auto_after_sec 0).
    d = f.step(ok(t=1.1, suspect=sus()))
    assert (d.state, d.target_id) == (State.TRACKING, 7)


def test_force_ignores_cooldown():
    f = PatrolFsm()
    f.cooldown[7] = 1e9
    d, _ = f.force_report(7, now=0.0)
    assert d.state == State.REPORT and 7 not in f.cooldown


def test_force_switches_target_during_observe():
    f = PatrolFsm()
    f.step(ok(suspect=sus(track=3, risk=30.0)))
    assert (f.state, f.target) == (State.OBSERVE, 3)
    d, _ = f.force_report(7, lane_changes=2, now=2.0)
    assert (d.state, d.target_id, f.lane_base) == (State.REPORT, 7, 2)


def test_force_same_target_keeps_lane_base():
    f = PatrolFsm()
    f.step(ok(suspect=Suspect(track_id=7, risk=30.0, followable=True, gap_m=20.0, lane_changes=1)))
    f.force_report(7, lane_changes=3, now=2.0)
    assert f.lane_base == 1


@pytest.mark.parametrize('setup, word', [
    ('tracking', 'TRACKING'),
    ('abort', 'ABORT'),
    ('stopped', '정지'),
])
def test_force_is_refused(setup, word):
    f = PatrolFsm()
    if setup == 'tracking':
        f.force_report(7, now=0.0)
        f.step(ok(t=0.1, suspect=sus()))
        assert f.state == State.TRACKING
    elif setup == 'abort':
        assert f.step(Observation(route_ready=True, offset_m=7.0, speed_mps=5.0, now=0.0)).state == State.ABORT
    else:
        f.step(ok(command='STOP_PATROLLING'))
    d, why = f.force_report(9, now=1.0)
    assert d is None and word in why


def test_forced_target_is_released_by_safe05_like_any_other():
    f = PatrolFsm()
    f.force_report(7, now=0.0)
    f.step(ok(t=0.1, suspect=sus()))
    f.step(ok(t=0.2, suspect=None))
    d = f.step(ok(t=5.4, suspect=None))
    assert (d.state, f.target) == (State.PATROL, 0)


# ── 시연 힌트만 추적을 연다 (exclusive) ─────────────────
def test_hint_only_never_observes_a_risky_car():
    """룰 위험도가 문턱을 한참 넘어도 관찰 · 추적이 안 열린다 — 시연에서 다른 차를 쫓지 않는다."""
    f = PatrolFsm()
    f.hint_only = True
    for t in range(0, 60):
        d = f.step(ok(t=float(t), suspect=sus(track=3, risk=100.0, codes=5)))
        assert (d.state, d.mode, d.target_id) == (State.PATROL, Mode.PATROL, 0)


def test_hint_only_still_tracks_the_hinted_car():
    f = PatrolFsm()
    f.hint_only = True
    d, _ = f.force_report(7, now=1.0)
    assert d.state == State.REPORT
    assert f.step(ok(t=1.1, suspect=sus())).state == State.TRACKING


def test_hint_only_does_not_reobserve_after_losing_the_hinted_car():
    f = PatrolFsm()
    f.hint_only = True
    f.force_report(7, now=0.0)
    f.step(ok(t=0.1, suspect=sus()))
    f.step(ok(t=0.2, suspect=None))
    assert f.step(ok(t=5.4, suspect=None)).state == State.PATROL        # SAFE-05 로 놓았다
    d = f.step(ok(t=6.0, suspect=sus(track=9, risk=90.0, codes=3)))
    assert (d.state, d.target_id) == (State.PATROL, 0)                   # 다른 차로 다시 붙지 않는다


def test_default_match_radius_rejects_the_next_lane():
    # 옆 차로 중심은 3.5 m — SUSPECT 가 인지에서 빠진 사이 옆 차를 지목하면 안 된다.
    pick, why = demo_hint.pick_track(hint(), [cand(1, 100.0, y=3.5)], 0.0, HintRules(enabled=True))
    assert pick is None and '밖' in why
