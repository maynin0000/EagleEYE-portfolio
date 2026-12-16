"""위험도(룰 베이스 v1) — 가짜 트랙 시계열로 사건 판정 · 차로 변경 · 흐름 속도 · 감쇠 누적을 본다.

동쪽으로 뻗은 편도 2차로 — A(y 0, 오른쪽 차로 · 오른쪽 흰 실선 · 왼쪽 흰 점선) · B(y 3.6, 왼쪽 차로 · 왼쪽 황색 실선).
트랙은 0.1 s 마다 넣고 x 는 속력으로 적분한다.
"""

import collections
import math
import random

from eagleeye_common.lane_index import LanePoint
from eagleeye_decision.risk import CODES, RiskConfig, RiskScorer, RiskWeights, Sample, TrackRisk

DT = 0.1
LIMIT = 60.0 / 3.6
HALF = 1.8
LANES = (('A', 0.0, True, False), ('B', 3.6, False, True))     # (링크, 중심 y, 왼쪽 넘어도 됨, 오른쪽 넘어도 됨)


def lanes_at(x, y, marked=True):
    half = HALF if marked else None
    out = [LanePoint(link, x, y - cy, 0.0, half, half, left, right, LIMIT)
           for link, cy, left, right in LANES if abs(y - cy) <= RiskConfig().lane_search_m]
    return sorted(out, key=lambda p: abs(p.lateral))


def ramp(t, t0, t1, a, b):
    if t <= t0:
        return a
    if t >= t1:
        return b
    return a + (b - a) * (t - t0) / (t1 - t0)


def drive(scorer, tracks, until, lanes=None, known=True):
    """tracks — {번호: f(t) → (y, 속력)}. DT 부터 until 초까지 넣는다. lanes — f(t, x, y) → 후보. → [(시각, 번호, 코드)]"""
    lanes = lanes or (lambda t, x, y: lanes_at(x, y))
    xs = dict.fromkeys(tracks, 0.0)
    events = []
    for k in range(1, int(round(until / DT)) + 1):
        t = k * DT
        samples = {}
        for n, f in tracks.items():
            y, v = f(t)
            xs[n] += v * DT
            ok = known.get(n, True) if isinstance(known, dict) else known
            samples[n] = Sample(t, xs[n], y, v, 0.0, lanes(t, xs[n], y), ok)
        for n, found in scorer.update(t, samples).items():
            events.extend((t, n, code) for code, _ in found)
    return events


def codes(events, number=1):
    return [code for _, n, code in events if n == number]


def times(events, code, number=1):
    return [t for t, n, c in events if n == number and c == code]


def test_weights_follow_spec_table():
    w = RiskWeights()
    assert [w.of(code) for code in CODES] == [12, 22, 12, 25, 10, 8, 10]


def test_steady_lane_keeping_with_jitter_counts_nothing():
    rng = random.Random(7)
    noise = {n: [(rng.gauss(0.0, 0.1), rng.gauss(0.0, 0.3)) for _ in range(1300)] for n in (1, 2, 3)}

    def track(n, y0):
        return lambda t: (y0 + noise[n][int(round(t / DT))][0], 12.0 + noise[n][int(round(t / DT))][1])

    scorer = RiskScorer()
    events = drive(scorer, {1: track(1, 0.0), 2: track(2, 0.3), 3: track(3, 3.3)}, 120.0)
    assert events == []
    assert scorer.top(120.0) == (0, 0.0, [])


def test_touch_and_return_counts_touch_once():
    scorer = RiskScorer()
    events = drive(scorer, {1: lambda t: (ramp(t, 3, 4, 0, 1.3) if t < 5 else ramp(t, 5, 6, 1.3, 0), 12.0)}, 10.0)
    assert codes(events) == ['LANE_TOUCH']
    (at,) = times(events, 'LANE_TOUCH')
    assert 5.8 < at < 7.0                                   # 돌아올 때(부드럽게 한 옆 거리가 0.6 m 안) 센다
    assert math.isclose(scorer.risk(1, at), 12.0)


def test_touch_needs_touch_sec():
    scorer = RiskScorer(RiskConfig(smooth_sec=0.0))
    events = drive(scorer, {1: lambda t: (1.3 if 2.95 < t < 3.25 else 0.0, 12.0),
                            2: lambda t: (1.3 if 2.95 < t < 3.55 else 0.0, 12.0)}, 6.0)
    assert codes(events, 1) == []
    assert codes(events, 2) == ['LANE_TOUCH']


def test_brief_spike_is_smoothed_away():
    events = drive(RiskScorer(), {1: lambda t: (1.3 if 2.95 < t < 3.25 else 0.0, 12.0)}, 6.0)
    assert events == []


def test_touch_held_counts_once_after_straddle():
    events = drive(RiskScorer(), {1: lambda t: (ramp(t, 3, 4, 0, 1.3), 12.0)}, 20.0)
    assert codes(events) == ['LANE_TOUCH']
    (at,) = times(events, 'LANE_TOUCH')
    assert 7.5 < at < 9.5


def test_crossing_solid_line_counts_at_once():
    events = drive(RiskScorer(), {1: lambda t: (ramp(t, 3, 4.5, 0, -2.4), 12.0)}, 15.0)
    assert sorted(codes(events)) == ['LANE_CROSS', 'LANE_TOUCH']
    assert max(t for t, _, _ in events) < 6.0               # 넘는 순간 · 그 뒤로 다시 세지 않는다


def test_crossing_broken_line_and_back_counts_on_return():
    scorer = RiskScorer()
    events = drive(scorer, {1: lambda t: (ramp(t, 3, 4, 0, 2.3) if t < 5 else ramp(t, 5, 6, 2.3, 0), 12.0)}, 10.0)
    assert codes(events) == ['LANE_TOUCH', 'LANE_CROSS']
    at = times(events, 'LANE_CROSS')[0]
    assert at > 6.0
    assert scorer.risk(1, at) >= 25.0                       # 한 번 넘었다 돌아오면 OBSERVE 문턱을 넘는다(SC-02)
    parts = scorer.tracks[1].contributions(at + 10.0)
    assert [code for code, _ in parts] == ['LANE_TOUCH', 'LANE_CROSS']
    assert math.isclose(sum(v for _, v in parts), scorer.risk(1, at + 10.0)) and math.isclose(parts[1][1], 22 * 0.5 ** 0.5)
    assert scorer.top(at) == (1, scorer.risk(1, at), ['LANE_TOUCH', 'LANE_CROSS'])


def test_lane_change_over_broken_line_counts_nothing():
    scorer = RiskScorer()
    events = drive(scorer, {1: lambda t: (ramp(t, 3, 6, 0, 3.6), 12.0)}, 15.0)
    assert events == []
    assert scorer.tracks[1].ref.link == 'B'
    assert (scorer.tracks[1].lane_changes, scorer.tracks[1].lane_change_side) == (1, 1)


def test_swerves_and_zigzag():
    scorer = RiskScorer()
    events = drive(scorer, {1: lambda t: (0.8 * math.sin(2 * math.pi * (t - 3.0) / 3.0) if t > 3.0 else 0.0, 12.0)},
                   10.5)
    counted = collections.Counter(codes(events))
    assert counted == {'SWERVE': 4, 'ZIGZAG': 1}
    assert times(events, 'ZIGZAG') == [times(events, 'SWERVE')[2]]


def test_small_wobble_is_not_swerve():
    events = drive(RiskScorer(), {1: lambda t: (0.35 * math.sin(2 * math.pi * t / 3.0) if t > 3.0 else 0.0, 12.0)},
                   30.0)
    assert events == []


def test_hard_brake_counts_once_and_gentle_brake_does_not():
    events = drive(RiskScorer(), {1: lambda t: (0.0, ramp(t, 5, 7, 15.0, 6.0)),
                                  2: lambda t: (3.6, ramp(t, 5, 8, 15.0, 9.0))}, 12.0)
    assert codes(events, 1) == ['HARD_BRAKE']
    assert 5.8 < times(events, 'HARD_BRAKE')[0] < 6.6
    assert codes(events, 2) == []


def test_hard_accel_counts_once():
    events = drive(RiskScorer(), {1: lambda t: (0.0, ramp(t, 4, 6, 5.0, 13.0))}, 10.0)
    assert codes(events) == ['HARD_ACCEL']


def test_noisy_speed_does_not_trigger_accel():
    rng = random.Random(3)
    speeds = [12.0 + rng.gauss(0.0, 0.5) for _ in range(700)]
    events = drive(RiskScorer(), {1: lambda t: (0.0, speeds[int(round(t / DT))])}, 60.0)
    assert events == []


def test_flow_dev_against_median_repeats_every_10_s():
    events = drive(RiskScorer(), {1: lambda t: (0.0, 10.0), 2: lambda t: (3.6, 10.0),
                                  3: lambda t: (0.3, 10.0), 4: lambda t: (3.3, 16.5)}, 25.0)
    assert [n for _, n, _ in events] == [4, 4, 4]
    at = times(events, 'FLOW_DEV', 4)
    assert all(9.95 < b - a < 10.15 for a, b in zip(at, at[1:]))


def test_limit_fallback_counts_only_speeding():
    events = drive(RiskScorer(), {1: lambda t: (0.0, 5.0), 2: lambda t: (3.6, 23.0)}, 30.0)
    assert codes(events, 1) == []
    assert codes(events, 2) == ['FLOW_DEV'] * 3


def test_flow_speed_uses_fresh_moving_acquired_same_direction_tracks():
    scorer = RiskScorer()

    def track(heading, along, acquired=True, seen=10.0):
        tr = TrackRisk(scorer.cfg, scorer.weights, scorer.connected)
        tr.heading, tr.along, tr.moving, tr.acquired, tr.seen, tr.limit = heading, along, True, acquired, seen, LIMIT
        return tr

    scorer.tracks = {1: track(0.0, 10.0), 2: track(0.3, 12.0), 3: track(0.0, 30.0), 4: track(math.pi, 5.0),
                     5: track(0.0, 50.0, acquired=False), 6: track(0.0, 40.0, seen=9.0)}
    assert scorer.flow_speed(scorer.tracks[1], 10.0) == (12.0, False)
    del scorer.tracks[3]
    assert scorer.flow_speed(scorer.tracks[1], 10.0) == (LIMIT, True)


def test_decay_window_and_cap():
    scorer = RiskScorer()
    events = drive(scorer, {1: lambda t: (ramp(t, 3, 4, 0, 1.3) if t < 5 else ramp(t, 5, 6, 1.3, 0), 12.0)}, 8.0)
    (at,) = times(events, 'LANE_TOUCH')
    track = scorer.tracks[1]
    assert math.isclose(track.risk(at + 10.0), 12.0 * 0.5 ** 0.5)
    assert track.risk(at + 20.5) == 0.0
    track.events.extend([(0.0, 'ZIGZAG')] * 10)
    assert track.risk(0.0) == 100.0


def test_static_unknown_and_offroad_tracks_count_nothing():
    events = drive(RiskScorer(), {
        1: lambda t: (ramp(t, 3, 4, 0, 2.5), 1.0),                       # 느리다 — 서 있는 물체
        2: lambda t: (ramp(t, 3, 4, 0, 2.5), 12.0),                      # 속도를 못 믿는다
        3: lambda t: (-2.9, ramp(t, 5, 7, 12.0, 3.0)),                   # 차로 밖 가드레일 — 자차를 따라 움직인다
    }, 12.0, known={2: False})
    assert events == []


def test_unmarked_lane_skips_lane_events_but_keeps_acquired_track():
    events = drive(RiskScorer(), {1: lambda t: (ramp(t, 4, 5, 0, 2.3), ramp(t, 6, 8, 15.0, 6.0))}, 12.0,
                   lanes=lambda t, x, y: lanes_at(x, y, marked=t < 3.0))
    assert codes(events) == ['HARD_BRAKE']                              # 차선을 모르는 곳에서도 붙어 있던 차는 센다


def test_losing_the_lane_resets_acquisition():
    scorer = RiskScorer()
    drive(scorer, {1: lambda t: (0.0, 12.0)}, 3.0)
    assert scorer.tracks[1].acquired
    scorer.update(3.1, {1: Sample(3.1, 40.0, 0.0, 12.0, 0.0, [], True)})
    assert not scorer.tracks[1].acquired


def test_inherit_moves_history_to_new_number():
    scorer = RiskScorer()
    back = lambda t: (ramp(t, 3, 4, 0, 2.3) if t < 5 else ramp(t, 5, 6, 2.3, 0), 12.0)  # noqa: E731
    drive(scorer, {1: back, 2: lambda t: (3.6, 12.0)}, 8.0)
    before = scorer.risk(1, 8.0)
    scorer.tracks[1].lane_changes = 1
    scorer.inherit(2, 1)
    assert 1 not in scorer.tracks
    assert math.isclose(scorer.risk(2, 8.0), before) and scorer.tracks[2].lane_changes == 1
    scorer.inherit(3, 2)                                    # 새 번호가 아직 없으면 트랙째 옮긴다
    assert 2 not in scorer.tracks and math.isclose(scorer.risk(3, 8.0), before)
    scorer.inherit(4, 99)                                   # 없는 옛 번호는 건드리지 않는다
    assert 4 not in scorer.tracks


def test_top_picks_highest_and_forgets_silent_tracks():
    scorer = RiskScorer()
    back = {1: lambda t: (ramp(t, 3, 4, 0, 1.3) if t < 5 else ramp(t, 5, 6, 1.3, 0), 12.0),
            2: lambda t: (3.6 + (ramp(t, 3, 4, 0, -2.3) if t < 5 else ramp(t, 5, 6, -2.3, 0)), 12.0)}
    drive(scorer, back, 8.0)
    number, risk, why = scorer.top(8.0)
    assert number == 2 and risk > scorer.risk(1, 8.0) and why == ['LANE_TOUCH', 'LANE_CROSS']
    scorer.update(11.5, {})
    assert scorer.top(11.5) == (0, 0.0, [])
