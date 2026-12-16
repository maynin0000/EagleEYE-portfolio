"""Overtake — 앞차 찾기 · 느린 상태 지속(단계 1 · 3 · 5) · 시작 조건 · 앞지른 뒤 복귀 · 그만두기 (S15P21A205-130).

차선 변경 기동은 상태만 흉내 낸 LaneStub 으로 둔다 — 추월이 언제 무엇을 요청하는지만 본다.
"""

import pytest

from eagleeye_common.lane_spans import LaneSpan
from eagleeye_control.driving import aggressiveness
from eagleeye_control.driving.lane_change import IDLE as LANE_IDLE
from eagleeye_control.driving.lane_change import KEEP, SHIFT, SIGNAL, LaneChangeConfig
from eagleeye_control.driving.lane_occupancy import Track
from eagleeye_control.driving.overtake import (IDLE, PASSING, RETURNING, WAIT, Lead, Overtake, OvertakeConfig,
                                               find_lead, passing_distance)
from eagleeye_control.driving.path_frame import PathFrame

FRONT_M = 3.7
LENGTH_M = 4.667
V = 10.0
LONG = LaneSpan(0.0, 1000.0, 'left', tuple([3.5] * 2001), 0.5, ('A',))


class LaneStub:
    def __init__(self, span=LONG):
        self.state, self.cfg, self.span = LANE_IDLE, LaneChangeConfig(), span

    def span_position(self, span, s):
        return s

    def find_span(self, s, side):
        if self.span is None or side != 'left' or s > self.span.end:
            return None, None
        return self.span, max(0.0, self.span.start - s)


def lead(rel, speed, known=True, number=7):
    return Lead(Track(100.0 + rel, 0.0, speed, 0.0, number, 'lidar', known), rel, rel - FRONT_M, speed)


def run(ot, lane, profile, leads, dt=0.5, **kw):
    """(시각, 요청) 목록 — leads 는 틱마다 넘길 앞차(같으면 하나를 반복)."""
    out = []
    for k, ld in enumerate(leads):
        out.append((k * dt, ot.update(k * dt, 100.0, V, ld, lane, profile, **kw)))
    return out


def test_find_lead_picks_the_nearest_track_ahead_in_the_current_lane():
    frame = PathFrame([(i * 0.5, 0.0) for i in range(801)], False, 0.5)
    tracks = [Track(130.0, 0.2, 3.0, 0.0, 1, 'lidar', True), Track(150.0, 0.0, 3.0, 0.0, 2, 'lidar', True),
              Track(120.0, 3.5, 3.0, 0.0, 3, 'lidar', True), Track(90.0, 0.0, 9.0, 0.0, 4, 'lidar', True)]
    found = find_lead(tracks, frame, 200, lambda rel: 0.0, OvertakeConfig(), FRONT_M)
    assert found.track.id == 1 and found.gap == pytest.approx(30.0 - FRONT_M) and found.speed == pytest.approx(3.0)
    assert find_lead(tracks, frame, 200, lambda rel: 3.5, OvertakeConfig(), FRONT_M).track.id == 3   # 옆 차로에서 보면


@pytest.mark.parametrize('level', [1, 3, 5])
def test_slow_lead_must_stay_slow_for_the_level_hold_time(level):
    p = aggressiveness.profile(level)
    ot, lane = Overtake(), LaneStub()
    slow = lead(30.0, V - p.overtake_speed_gap_mps - 0.1)
    ticks = int(p.overtake_hold_sec / 0.5)
    out = run(ot, lane, p, [slow] * (ticks + 1))
    assert [req for _, req in out[:-1]] == [None] * ticks
    assert out[-1] == (p.overtake_hold_sec, 'left') and ot.state == WAIT and ot.lead_id == 7


def test_speed_gap_threshold_follows_the_level():
    two_slower = lead(30.0, V - 2.0)
    assert run(Overtake(), LaneStub(), aggressiveness.profile(5), [two_slower] * 5)[-1][1] == 'left'   # 1.5 m/s
    assert all(req is None for _, req in run(Overtake(), LaneStub(), aggressiveness.profile(1), [two_slower] * 20))


def test_a_faster_moment_resets_the_hold_timer():
    p = aggressiveness.profile(3)
    ot = Overtake()
    out = run(ot, LaneStub(), p, [lead(30.0, 5.0)] * 7 + [lead(30.0, 9.0)] + [lead(30.0, 5.0)] * 8)
    assert all(req is None for _, req in out)                                  # 3.5 s 쌓다가 끊겨 다시 4 s 모자람


def test_unknown_speed_lead_never_triggers():
    out = run(Overtake(), LaneStub(), aggressiveness.profile(5), [lead(30.0, 0.0, known=False)] * 20)
    assert all(req is None for _, req in out)


@pytest.mark.parametrize('kw, lane, reason', [
    ({'hazard_ahead_m': 50.0}, LaneStub(), '정지선'),
    ({}, LaneStub(LaneSpan(0.0, 200.0, 'left', tuple([3.5] * 401), 0.5, ('A',))), '추월 거리 부족'),
    ({}, LaneStub(None), '구간이 없다'),
    ({'observe': True, 'target_id': 7}, LaneStub(), 'SAFE-03'),
])
def test_start_is_held_near_hazards_short_spans_and_for_the_tracking_target(kw, lane, reason):
    ot = Overtake()
    out = run(ot, lane, aggressiveness.profile(5), [lead(30.0, 3.0)] * 10, **kw)
    assert all(req is None for _, req in out) and ot.state == IDLE
    assert reason in ot.hold_reason


def test_passing_returns_once_the_lead_is_behind_and_finishes_when_back():
    p, ot, lane = aggressiveness.profile(5), Overtake(), LaneStub()
    assert run(ot, lane, p, [lead(30.0, 7.0)] * 5)[-1][1] == 'left'
    lane.state = SIGNAL
    assert ot.update(3.0, 120.0, V, lead(25.0, 7.0), lane, p) is None and ot.state == WAIT
    lane.state = SHIFT
    assert ot.update(3.5, 125.0, V, lead(20.0, 7.0), lane, p) is None and ot.state == PASSING
    lane.state = KEEP
    assert ot.update(6.0, 150.0, V, lead(-5.0, 7.0), lane, p) is None
    assert ot.update(8.0, 170.0, V, lead(-(LENGTH_M + 8.0) - 0.1, 7.0), lane, p) == 'return' and ot.state == RETURNING
    lane.state = LANE_IDLE
    assert ot.update(12.0, 210.0, V, None, lane, p) is None and ot.state == IDLE and ot.lead_id is None


def test_cancel_before_moving_when_the_lead_speeds_up():
    p, ot, lane = aggressiveness.profile(3), Overtake(), LaneStub()
    assert run(ot, lane, p, [lead(30.0, 5.0)] * 9)[-1][1] == 'left'
    lane.state = SIGNAL
    assert ot.update(5.0, 140.0, V, lead(28.0, V - 1.0), lane, p) == 'cancel' and ot.state == IDLE


def test_return_when_the_lead_is_lost_while_passing():
    p, ot, lane = aggressiveness.profile(5), Overtake(), LaneStub()
    run(ot, lane, p, [lead(30.0, 7.0)] * 5)
    lane.state = SHIFT
    ot.update(2.5, 120.0, V, lead(20.0, 7.0), lane, p)
    lane.state = KEEP
    assert ot.update(4.0, 135.0, V, None, lane, p) is None                     # 1.5 s — 아직 기다린다
    assert ot.update(4.6, 141.0, V, None, lane, p) == 'return'                 # 2.1 s 동안 못 봤다


def test_passing_distance_adds_signal_shift_catch_up_and_margin():
    p, lane_cfg, cfg = aggressiveness.profile(3), LaneChangeConfig(), OvertakeConfig()
    got = passing_distance(26.3, 10.0, 7.0, 3.5, p, lane_cfg, cfg, LENGTH_M)
    catch_up = (26.3 + LENGTH_M + cfg.lead_length_m + cfg.return_gap_m) / 3.0
    assert got == pytest.approx(2.0 * (30.0 + 40.0) + 10.0 * catch_up + lane_cfg.end_margin_m)


# ── 추적 중에는 오른쪽으로도 추월한다 (2026-09-23) ──────────────
#
# KIAPI 코스는 왼쪽 차선 변경 구간이 **0곳** · 오른쪽 5곳 2582 m 다. 왼쪽만 보면 추적 중 중간에 낀 차를
# 영영 못 지나쳐 의심 차량을 놓친다 — 실측 로그가 '추월 보류 — 왼쪽 차선 변경 구간이 없다' 뿐이었다.


class RightOnlyLane(LaneStub):
    """오른쪽 구간만 있는 코스 — KIAPI 가 그렇다."""

    def find_span(self, s, side):
        if side != 'right' or s > self.span.end:
            return None, None
        return self.span, max(0.0, self.span.start - s)


def test_chase_overtakes_on_the_right_when_there_is_no_left_span():
    ot, lane, p = Overtake(), RightOnlyLane(), aggressiveness.profile(5)
    out = run(ot, lane, p, [lead(40.0, 2.0)] * 8, chasing=True)
    assert 'right' in [r for _, r in out]
    assert any('오른쪽으로 추월 요청' in text for _, text in ot.events)


def test_patrol_does_not_overtake_on_the_right():
    """순찰에서는 왼쪽만 본다(법규) — 오른쪽 구간뿐이면 보류한다."""
    ot, lane, p = Overtake(), RightOnlyLane(), aggressiveness.profile(5)
    out = run(ot, lane, p, [lead(40.0, 2.0)] * 8)
    assert [r for _, r in out] == [None] * 8
    assert ot.state == IDLE


def test_chase_still_prefers_the_left_span():
    ot, lane, p = Overtake(), LaneStub(), aggressiveness.profile(5)
    out = run(ot, lane, p, [lead(40.0, 2.0)] * 8, chasing=True)
    assert 'left' in [r for _, r in out]


def test_chase_never_overtakes_the_target_itself():
    """SAFE-03 — 추적 중에도 대상은 추월하지 않는다."""
    ot, lane, p = Overtake(), RightOnlyLane(), aggressiveness.profile(5)
    out = run(ot, lane, p, [lead(40.0, 2.0, number=7)] * 8, chasing=True, observe=True, target_id=7)
    assert [r for _, r in out] == [None] * 8
    assert any('SAFE-03' in text for _, text in ot.events)


def test_far_lead_waits_until_caught_up_when_start_gap_is_set():
    # start_gap_m — 멀리서는 느린 시간을 세지 않고, 붙은 뒤부터 단계 지속 시간을 센다(2026-09-25 사용자)
    p = aggressiveness.profile(3)
    ot = Overtake(OvertakeConfig(start_gap_m=15.0))
    far, near = lead(40.0, 5.0), lead(15.0, 5.0)                      # gap 36.3 m · 11.3 m
    out = run(ot, LaneStub(), p, [far] * 12 + [near] * 9)
    assert all(req is None for _, req in out[:-1])
    assert out[-1] == (10.0, 'left')                                 # 붙은 6.0 s 부터 4 s
    assert run(Overtake(), LaneStub(), p, [far] * 9)[-1][1] == 'left'   # 0 이면 거리 무관(기존 동작)


def test_a_new_track_number_does_not_restart_the_hold_timer():
    # 새 트랙 번호는 속도를 모른 채 온다 — 1 초 안이면 세던 시간을 이어 간다(2026-09-25 추월 안 나가던 것)
    p = aggressiveness.profile(3)
    slow, fresh = lead(15.0, 5.0), lead(15.0, 0.0, known=False, number=8)
    out = run(Overtake(), LaneStub(), p, [slow] * 4 + [fresh] * 2 + [slow] * 3)
    assert out[-1] == (4.0, 'left') and all(req is None for _, req in out[:-1])
    out = run(Overtake(), LaneStub(), p, [slow] * 4 + [fresh] * 3 + [slow] * 3)    # 1.5 s 끊기면 다시 센다
    assert all(req is None for _, req in out)
