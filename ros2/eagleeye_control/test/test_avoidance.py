"""Avoidance — 막힘 판정 · 차로 안 비껴가기(단계 1 · 3 · 5) · 차선 변경 · 서서 기다리기 · 이음매 (S15P21A205-131).

차선 변경 기동은 상태만 흉내 낸 LaneStub 으로 둔다 — 회피가 언제 무엇을 고르는지만 본다.
"""

import math

import pytest

from eagleeye_common.lane_spans import LaneSpan
from eagleeye_control.driving import aggressiveness
from eagleeye_control.driving.avoidance import (IDLE, LANE, NUDGE, WAIT, AvoidConfig, Avoidance, Obstacle,
                                                find_obstacle, nudge_offset, nudge_speed_cap)
from eagleeye_control.driving.lane_change import IDLE as LANE_IDLE
from eagleeye_control.driving.lane_change import KEEP, SHIFT, SIGNAL
from eagleeye_control.driving.lane_occupancy import Track
from eagleeye_control.driving.path_frame import PathFrame

CFG = AvoidConfig()
P1, P3, P5 = (aggressiveness.profile(level) for level in (1, 3, 5))
SPAN = LaneSpan(0.0, 1000.0, 'left', tuple([3.5] * 2001), 0.5, ('A',))
V = 5.0


class LaneStub:
    def __init__(self, sides=('left',)):
        self.state, self.sides = LANE_IDLE, sides

    def find_span(self, s, side):
        return (SPAN, 0.0) if side in self.sides else (None, None)


def obs(rel, lateral, speed=0.0, known=True, number=9, classification=3):
    return Obstacle(Track(100.0 + rel, lateral, speed, 0.0, number, 'lidar', known, classification), rel, lateral)


def drive(av, lane, profile, lateral, ticks, start_rel=40.0, **kw):
    """5 m/s 로 0.5 s 마다 2.5 m 씩 서 있는 물체에 다가간다 → [(시각, s, 명령)]."""
    out = []
    for k in range(ticks):
        s = 100.0 + 2.5 * k
        cmd = av.update(k * 0.5, s, V, obs(start_rel - 2.5 * k, lateral, **kw), lane, profile)
        out.append((k * 0.5, s, cmd))
    return out


@pytest.mark.parametrize('profile, lateral, expected', [
    (P1, 2.4, None), (P3, 2.4, -0.45), (P5, 2.4, -0.05),        # 왼쪽으로 차로를 조금 막은 물체 — 단계마다 측면 여유
    (P3, -2.4, 0.45), (P5, 3.0, 0.0), (P5, 0.2, None),           # 오른쪽 · 비껴 서 있음 · 가운데
])
def test_nudge_offset_follows_the_level_side_clearance(profile, lateral, expected):
    got = nudge_offset(lateral, profile, CFG)
    assert got == (None if expected is None else pytest.approx(expected))


def test_acts_only_after_standing_still_for_still_sec():
    av, lane = Avoidance(), LaneStub()
    states = [cmd.state for _, _, cmd in drive(av, lane, P3, 2.4, 8, start_rel=60.0)]
    assert states[:6] == [IDLE] * 6 and states[6] == NUDGE                   # 3.0 s 에 시작


@pytest.mark.parametrize('kw', [{'speed': 2.0}, {'known': False}, {'classification': 2}])
def test_moving_unknown_speed_or_pedestrian_is_not_avoided(kw):
    out = drive(Avoidance(), LaneStub(), P3, 0.2, 12, start_rel=60.0, **kw)
    assert all(cmd.state == IDLE and cmd.lane_request is None for _, _, cmd in out)


def test_signal_queue_is_not_avoided():
    av = Avoidance()
    for k in range(12):
        cmd = av.update(k * 0.5, 100.0, 0.0, obs(10.0, 0.2), LaneStub(), P3, is_queue=lambda rel: True)
        assert cmd.state == IDLE and cmd.lane_request is None


def test_nudge_moves_away_limits_speed_and_comes_back_after_passing():
    av, lane = Avoidance(), LaneStub()
    out = drive(av, lane, P3, 2.4, 40)
    offsets = [cmd.offset(0.0) if cmd.offset else 0.0 for _, _, cmd in out]
    assert min(offsets) == pytest.approx(-0.45, abs=0.01) and max(offsets) <= 0.0
    assert any(cmd.speed_cap is not None for _, _, cmd in out if cmd.state == NUDGE)
    assert out[-1][2].state == IDLE
    texts = [text for _, text in av.events]
    assert any('비껴간다' in t for t in texts) and any('돌아간다' in t for t in texts) and texts[-1] == '비껴가기 끝'


def test_blocked_middle_changes_lane_and_requests_return_once_after_passing():
    av, lane = Avoidance(), LaneStub()
    out = drive(av, lane, P3, 0.2, 7, start_rel=60.0)
    assert out[-1][2].lane_request == 'left' and av.state == LANE
    for state in (SIGNAL, SHIFT, KEEP):
        lane.state = state
        assert av.update(4.0, 120.0, V, obs(10.0, 0.2), lane, P3).lane_request is None
    assert av.update(6.0, 135.0, V, obs(-8.0, 0.2), lane, P3).lane_request == 'return'
    assert av.update(6.5, 137.0, V, obs(-10.0, 0.2), lane, P3).lane_request is None       # 한 번만
    lane.state = LANE_IDLE
    assert av.update(9.0, 150.0, V, None, lane, P3).state == IDLE and av.events[-1][1] == '차선 변경 회피 끝'


def test_uses_the_right_span_when_there_is_no_left_one():
    out = drive(Avoidance(), LaneStub(sides=('right',)), P3, 0.2, 7, start_rel=60.0)
    assert out[-1][2].lane_request == 'right'


def test_waits_and_retries_when_there_is_no_way_around():
    av, lane = Avoidance(), LaneStub(sides=())
    for k in range(7):
        cmd = av.update(k * 0.5, 100.0, 0.0, obs(8.0, 0.2), lane, P3)
    assert cmd.state == WAIT
    assert av.update(4.0, 100.0, 0.0, obs(8.0, 0.2), lane, P3).state == WAIT                # 3 s 기다리는 중
    assert av.update(6.5, 100.0, 0.0, obs(8.0, 0.2), lane, P3).state == WAIT                # 다시 봐도 없다
    assert sum('비껴갈 곳이 없어' in text for _, text in av.events) == 1                      # 같은 문장은 한 번


def test_lane_change_given_up_before_moving_waits():
    av, lane = Avoidance(), LaneStub()
    drive(av, lane, P3, 0.2, 7, start_rel=60.0)
    lane.state = SIGNAL
    av.update(3.5, 117.5, V, obs(40.0, 0.2), lane, P3)
    lane.state = LANE_IDLE
    assert av.update(4.0, 120.0, V, obs(38.0, 0.2), lane, P3).state == WAIT and '못 했다' in av.events[-1][1]


def test_unwrap_keeps_counting_across_the_seam():
    av = Avoidance(route_length=200.0, closed=True)
    assert [av._unwrap(s) for s in (195.0, 199.5, 1.0, 3.0)] == [195.0, 199.5, 201.0, 203.0]


def test_nudge_speed_cap_keeps_lateral_accel_within_the_level():
    cap = nudge_speed_cap(0.45, 20.0, P3)
    assert (0.45 / 2.0) * (math.pi * cap / 20.0) ** 2 == pytest.approx(P3.max_lateral_accel_mps2)
    assert nudge_speed_cap(0.0, 20.0, P3) is None


def test_find_obstacle_takes_objects_centred_inside_the_lane_only():
    frame = PathFrame([(i * 0.5, 0.0) for i in range(801)], False, 0.5)            # x 축 400 m · 자차 x 100 m
    tracks = [Track(130.0, 2.0, 0.0, 0.0, 1, 'lidar', True),                         # 차로 밖(가드레일 같은 것)
              Track(140.0, 1.5, 0.0, 0.0, 2, 'lidar', True),                         # 차로 안 가장자리
              Track(95.0, 0.0, 0.0, 0.0, 3, 'lidar', True)]                          # 뒤
    found = find_obstacle(tracks, frame, 200, CFG, 3.7)
    assert found.track.id == 2 and found.rel == pytest.approx(40.0) and found.lateral == pytest.approx(1.5)
    assert find_obstacle(tracks, frame, 200, CFG, 3.7, target_id=3).rel == pytest.approx(-5.0)   # 회피 중에는 번호로
