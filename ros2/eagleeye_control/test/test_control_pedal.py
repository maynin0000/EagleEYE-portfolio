"""control_node._pedal — 페달값 자르기. NaN 은 자르지 않고 넘겨 morai_io_node 가 제동으로 바꾸게 한다."""

import math

from eagleeye_control.control_node import _pedal


def test_pedal_clamps_finite_values():
    assert (_pedal(1.7), _pedal(-0.3), _pedal(0.25)) == (1.0, 0.0, 0.25)


def test_pedal_passes_non_finite_through():
    # max(0, min(1, nan)) 은 1.0 — 여기서 자르면 NaN 이 전 스로틀로 나간다
    assert math.isnan(_pedal(float('nan')))
    assert _pedal(float('inf')) == float('inf')
