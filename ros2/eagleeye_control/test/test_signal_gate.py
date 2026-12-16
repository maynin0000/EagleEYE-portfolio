"""SignalGate — 정지선 앞 정지 · 출발 · 입력 끊김 · 딜레마 · 비보호 우회전 일시정지 (S15P21A205-100)."""

import math

import pytest

from eagleeye_common.traffic_light import GREEN, LEFT, RED, YELLOW, StopLine
from eagleeye_control.driving.signal_gate import (SignalConfig, SignalGate, color_name, may_go,
                                                  stop_speed_cap, summarize)

FRONT = SignalConfig().front_m
# 상한을 식 그대로 보려고 앞당김(lead_sec)을 끈 설정. 앞당김은 따로 본다.
EXACT = SignalConfig(lead_sec=0.0)
STRAIGHT = [StopLine(500.0, 'C1', 'L1', 'straight')]
RIGHT = [StopLine(500.0, 'C1', 'L1', 'right_unprotected')]


def gate(stops=STRAIGHT, length=1000.0, closed=True, cfg=EXACT):
    return SignalGate(stops, length, closed, cfg)


def at(distance):
    """앞범퍼가 정지선(500 m) distance m 앞에 오는 pose 원점의 경로 위 거리."""
    return 500.0 - FRONT - distance


@pytest.mark.parametrize('color, turn, go', [
    (GREEN, 'straight', True), (RED, 'straight', False), (YELLOW, 'straight', False),
    (YELLOW | GREEN, 'straight', True),                     # 좌회전 녹색이 끝날 때 20
    (GREEN, 'left', False), (LEFT, 'left', True), (GREEN | LEFT, 'left', True), (RED | LEFT, 'left', True),
    (GREEN, 'left_unprotected', True), (RED, 'left_unprotected', False),
    (GREEN, 'right_unprotected', True), (RED, 'right_unprotected', False),
    (GREEN, '', True), (None, 'straight', False),
])
def test_may_go_by_turn(color, turn, go):
    assert may_go(color, turn) is go


def test_stop_speed_cap():
    assert stop_speed_cap(1.0, 2.0, 1.5) == 0.0
    assert stop_speed_cap(9.5, 2.0, 1.5) == pytest.approx(math.sqrt(32.0))


def test_color_name_and_summary():
    assert (color_name(YELLOW | GREEN), color_name(RED | LEFT), color_name(None)) == ('황+녹', '적+좌', '없음')
    stops = [StopLine(0.0, 'a', 'x', 'straight'), StopLine(1.0, 'b', 'y', 'straight'),
             StopLine(2.0, 'c', 'z', 'right_unprotected')]
    assert summarize(stops) == '직진 2 · 비보호 우회전 1'


def test_no_stop_line_within_horizon():
    assert gate().update(0.0, at(120.0), 8.0, {}) is None


def test_red_caps_speed_to_stop_before_the_line():
    cmd = gate().update(10.0, at(40.0), 8.0, {'C1': (RED, 9.9)})
    assert cmd.reason == '적색' and cmd.distance_m == pytest.approx(40.0)
    assert cmd.speed_cap_mps == pytest.approx(math.sqrt(2.0 * 2.0 * 38.5))


def test_cap_is_brought_forward_by_speed():
    early = gate(cfg=SignalConfig()).update(10.0, at(40.0), 8.0, {'C1': (RED, 10.0)}).speed_cap_mps
    assert early == pytest.approx(math.sqrt(2.0 * 2.0 * (38.5 - 8.0 * 0.5)))


def test_green_goes():
    cmd = gate().update(10.0, at(40.0), 8.0, {'C1': (GREEN, 9.9)})
    assert cmd.speed_cap_mps is None and cmd.reason == '진행'


def test_turn_needs_its_own_arrow():
    left = [StopLine(500.0, 'C1', 'L1', 'left')]
    assert gate(left).update(10.0, at(40.0), 8.0, {'C1': (GREEN, 10.0)}).reason == '진행 신호 아님'


def test_stale_or_missing_signal_stops():
    cmd = gate().update(10.0, at(40.0), 8.0, {'C1': (GREEN, 8.5)})
    assert cmd.reason == '신호 입력 없음' and cmd.speed_cap_mps is not None
    assert gate().update(10.0, at(40.0), 8.0, {}).reason == '신호 입력 없음'


def test_yellow_close_passes_and_keeps_passing_through_red():
    g = gate()
    assert g.update(9.9, at(20.0), 10.0, {'C1': (GREEN, 9.9)}).reason == '진행'
    first = g.update(10.0, at(5.0), 10.0, {'C1': (YELLOW, 10.0)})    # 4 m/s² 로도 12.5 m 가 든다
    assert first.speed_cap_mps is None and '지나간다' in first.reason
    assert g.update(10.3, at(2.0), 10.0, {'C1': (RED, 10.3)}).speed_cap_mps is None


def test_yellow_far_stops():
    g = gate()
    g.update(9.9, at(61.0), 8.0, {'C1': (GREEN, 9.9)})
    cmd = g.update(10.0, at(60.0), 8.0, {'C1': (YELLOW, 10.0)})
    assert cmd.reason == '황색' and cmd.speed_cap_mps is not None


def test_signal_lost_close_to_the_line_passes_like_yellow():
    g = gate()
    g.update(9.9, at(6.0), 10.0, {'C1': (GREEN, 9.9)})
    assert g.update(11.5, at(4.0), 10.0, {'C1': (GREEN, 9.9)}).speed_cap_mps is None


def test_green_crossing_is_not_stopped_by_red_inside_the_junction():
    g = gate()
    assert g.update(10.0, at(-0.2), 6.0, {'C1': (GREEN, 10.0)}).reason == '진행'
    cmd = g.update(10.5, at(-3.0), 0.2, {'C1': (RED, 10.5)})        # 교차로 안에서 거의 섰는데 적색
    assert cmd.speed_cap_mps is None and cmd.reason == '지나간다'


def test_stopped_car_slightly_over_the_line_keeps_waiting():
    g = gate()
    cmd = g.update(10.0, at(-0.4), 0.0, {'C1': (RED, 10.0)})
    assert cmd.speed_cap_mps == 0.0 and cmd.reason == '적색'
    assert g.update(20.0, at(-0.4), 0.0, {'C1': (GREEN, 20.0)}).speed_cap_mps is None


def test_first_look_when_already_too_close_passes():
    # 교차로 바로 앞에서 경로를 만들었거나 신호가 처음 들어온 틱 — 10 m/s 로 5 m 앞이면 못 선다
    assert gate().update(10.0, at(5.0), 10.0, {'C1': (RED, 10.0)}).speed_cap_mps is None


def test_line_beyond_pass_distance_is_dropped():
    assert gate().update(10.0, at(-5.5), 5.0, {'C1': (RED, 10.0)}) is None


def test_lowest_cap_of_two_close_lines_binds():
    stops = [StopLine(500.0, 'C1', 'L1', 'straight'), StopLine(520.0, 'C2', 'L2', 'straight')]
    cmd = gate(stops).update(10.0, at(30.0), 8.0, {'C1': (GREEN, 10.0), 'C2': (RED, 10.0)})
    assert cmd.stop.light_id == 'C2' and cmd.speed_cap_mps == pytest.approx(math.sqrt(4.0 * 48.5))


def test_closed_loop_wraps_to_a_line_past_the_seam():
    stops = [StopLine(5.0, 'C1', 'L1', 'straight')]
    ego_s = 1000.0 - FRONT - 10.0                   # 앞범퍼가 이음매 10 m 앞 → 정지선까지 15 m
    cmd = gate(stops, closed=True).update(10.0, ego_s, 5.0, {'C1': (RED, 10.0)})
    assert cmd is not None and cmd.distance_m == pytest.approx(15.0)
    assert gate(stops, closed=False).update(10.0, ego_s, 5.0, {'C1': (RED, 10.0)}) is None


def test_right_unprotected_red_stops_then_goes_after_hold():
    g = gate(RIGHT)
    approach = g.update(0.0, at(30.0), 6.0, {'C1': (RED, 0.0)})
    assert approach.speed_cap_mps is not None and approach.reason == '적색 — 비보호 우회전 일시정지'
    assert g.update(10.0, at(1.2), 0.0, {'C1': (RED, 10.0)}).speed_cap_mps == 0.0
    assert g.update(10.8, at(1.2), 0.1, {'C1': (RED, 10.8)}).speed_cap_mps == 0.0
    go = g.update(11.1, at(1.2), 0.0, {'C1': (RED, 11.1)})
    assert go.speed_cap_mps is None and go.reason == '적색 — 비보호 우회전 일시정지 뒤 진행'
    assert g.update(12.0, at(0.5), 2.0, {'C1': (RED, 12.0)}).speed_cap_mps is None


def test_right_unprotected_stop_far_from_the_line_is_not_the_pause():
    g = gate(RIGHT)
    g.update(10.0, at(20.0), 0.0, {'C1': (RED, 10.0)})             # 앞차에 막혀 20 m 앞에 섰다
    assert g.update(12.0, at(20.0), 0.0, {'C1': (RED, 12.0)}).speed_cap_mps is not None


def test_right_unprotected_green_does_not_stop():
    assert gate(RIGHT).update(10.0, at(10.0), 6.0, {'C1': (GREEN, 10.0)}).speed_cap_mps is None
