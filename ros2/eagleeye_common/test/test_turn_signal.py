"""turn_signal — MGeo 링크 속성 · 경로 모양 → 방향지시 구간. ROS · 맵 파일 없이 본다."""

import math

import pytest

from eagleeye_common import turn_signal as ts

SPACING = 0.5


class _Links:
    """route.LinkMap 에서 junction_spans 가 쓰는 것(L · length)만."""

    def __init__(self, links):
        self.L = {link['idx']: link for link in links}

    def length(self, lid):
        return self.L[lid]['length']


def _polyline(segments):
    """[(길이 m, 옆 이동 m)] — x 축을 따라가다 옆 이동이 있는 구간은 코사인으로 옮긴다. 0.5 m 간격."""
    points, x, y = [], 0.0, 0.0
    for length, shift in segments:
        steps = int(round(length / SPACING))
        for i in range(steps):
            t = i / steps
            points.append((x + length * t, y + shift * (1.0 - math.cos(math.pi * t)) / 2.0))
        x, y = x + length, y + shift
    points.append((x, y))
    return points


def test_numbers_match_control_cmd():
    msg = pytest.importorskip('eagleeye_msgs.msg')
    cmd = msg.ControlCmd
    assert (ts.OFF, ts.LEFT, ts.RIGHT, ts.HAZARD) == (
        cmd.TURN_SIGNAL_OFF, cmd.TURN_SIGNAL_LEFT, cmd.TURN_SIGNAL_RIGHT, cmd.TURN_SIGNAL_HAZARD)


def test_junction_spans_follow_related_signal_only():
    links = _Links([
        {'idx': 'A', 'length': 100.0, 'related_signal': None},
        {'idx': 'B', 'length': 20.0, 'related_signal': 'left'},
        {'idx': 'C', 'length': 50.0, 'related_signal': 'straight'},
        {'idx': 'D', 'length': 30.0, 'related_signal': 'right_unprotected'},
    ])
    spans = ts.junction_spans(links, ['A', 'B', 'C', 'D'])
    # 링크가 시작하는 곳 30 m 전부터 링크 끝까지. straight · 없음 은 켜지 않는다
    assert [(s.start, s.end, s.signal) for s in spans] == [
        (70.0, 120.0, ts.LEFT), (140.0, 200.0, ts.RIGHT)]


@pytest.mark.parametrize('shift, signal', [(3.5, ts.LEFT), (-3.5, ts.RIGHT)])
def test_lane_change_on_straight_road(shift, signal):
    # 200 m 곧게 → 40 m 동안 옆으로 3.5 m → 200 m 곧게
    points = _polyline([(200.0, 0.0), (40.0, shift), (200.0, 0.0)])
    spans = ts.lane_change_spans(points, SPACING, closed=False)
    assert len(spans) == 1
    span = spans[0]
    assert span.signal == signal
    # 옮기기 시작하는 곳(200 m)보다 30 m 넘게 앞에서 켜고, 다 옮긴 곳(240 m)을 지나 끈다
    assert 140.0 <= span.start <= 170.0
    assert span.end >= 240.0


def test_gentle_curve_is_not_a_lane_change():
    # 반경 600 m 원호 300 m — 50 m 창 두 끝 방향 변화 4.8° 로 10° 미만이지만 원호라 옆 벗어남이 0 이다
    radius, points = 600.0, []
    for i in range(int(300.0 / SPACING) + 1):
        a = i * SPACING / radius
        points.append((radius * math.sin(a), radius * (1.0 - math.cos(a))))
    assert ts.lane_change_spans(points, SPACING, closed=False) == []


def test_sharp_turn_is_not_a_lane_change():
    # 곧게 100 m → 반경 15 m 로 90° 우회전 → 곧게 100 m. 교차로는 related_signal 이 맡는다
    points = [(i * SPACING, 0.0) for i in range(int(100.0 / SPACING))]
    radius = 15.0
    for i in range(int(radius * math.pi / 2.0 / SPACING)):
        a = i * SPACING / radius
        points.append((100.0 + radius * math.sin(a), -radius * (1.0 - math.cos(a))))
    x0, y0 = 100.0 + radius, -radius
    points += [(x0, y0 - i * SPACING) for i in range(int(100.0 / SPACING))]
    assert ts.lane_change_spans(points, SPACING, closed=False) == []


def test_plan_holds_active_span_against_position_jitter():
    # 위치는 가장 가까운 웨이포인트라 경계에서 0.5 m 씩 앞뒤로 흔들린다 — 켜짐 · 꺼짐이 오가면 안 된다
    plan = ts.TurnSignalPlan([ts.SignalSpan(100.0, 150.0, ts.RIGHT, '교차로 우회전 A')], 1000.0,
                             closed=True)
    active, seen = None, []
    for s in (99.0, 100.0, 99.5, 100.5, 100.0, 120.0, 150.5, 149.5, 151.0, 152.5, 151.5):
        signal, active = plan.at(s, active)
        seen.append(signal)
    assert seen == [ts.OFF] + [ts.RIGHT] * 8 + [ts.OFF, ts.OFF]


def test_higher_priority_span_overrides_hold():
    left = ts.SignalSpan(200.0, 260.0, ts.LEFT, '교차로 좌회전 A')      # 교차로가 앞 순위
    lane = ts.SignalSpan(150.0, 230.0, ts.RIGHT, '차선 변경 우 3.5 m')
    plan = ts.TurnSignalPlan([left, lane], 1000.0, closed=True)
    signal, active = plan.at(180.0)
    assert signal == ts.RIGHT
    signal, active = plan.at(200.5, active)
    assert signal == ts.LEFT                   # 차선 변경을 붙들고 있어도 교차로가 덮으면 바꾼다


def test_plan_wraps_on_closed_route_and_prefers_junction():
    spans = [ts.SignalSpan(-20.0, 10.0, ts.LEFT, '교차로 좌회전 X'),
             ts.SignalSpan(500.0, 600.0, ts.RIGHT, '교차로 우회전 Y'),
             ts.SignalSpan(550.0, 700.0, ts.LEFT, '차선 변경 좌 3.5 m')]
    plan = ts.TurnSignalPlan(spans, 1000.0, closed=True)
    assert plan.at(990.0)[0] == ts.LEFT              # 한 바퀴 끝 — 첫 교차로 30 m 전 안
    assert plan.at(5.0)[0] == ts.LEFT
    assert plan.at(300.0) == (ts.OFF, None)
    assert plan.at(580.0)[0] == ts.RIGHT             # 겹치면 앞에 있는 구간(교차로)
    assert plan.at(650.0)[0] == ts.LEFT
    assert plan.counts() == (2, 1)
    assert ts.TurnSignalPlan(spans, 1000.0, closed=False).at(990.0) == (ts.OFF, None)


def test_span_from_a_replaced_plan_is_dropped_not_raised():
    """경로를 갈아끼운 뒤 옛 계획의 구간을 넘겨도 죽지 않는다(2026-09-27 상암 — 제어 노드가 ValueError 로 죽었다).

    추적 경로를 새로 깔면 구간 목록이 바뀌는데, 제어 노드가 켜 둔 옛 구간을 넘겼다. 붙들 근거가 없으니 버리고
    새 계획에서 다시 고른다.
    """
    old = ts.SignalSpan(24.0, 117.0, ts.RIGHT, '차선 변경 우 3.2 m')
    new_lane = ts.SignalSpan(18.0, 111.0, ts.RIGHT, '차선 변경 우 3.2 m')
    junction = ts.SignalSpan(0.0, 40.0, ts.LEFT, '교차로 좌회전 A')
    plan = ts.TurnSignalPlan([junction, new_lane], 364.0, closed=False)
    assert plan.at(30.0, old) == (ts.LEFT, junction)     # 앞 순위 구간이 덮는 자리 — 예전에는 여기서 던졌다
    assert plan.at(80.0, old) == (ts.RIGHT, new_lane)
    assert plan.at(200.0, old) == (ts.OFF, None)
