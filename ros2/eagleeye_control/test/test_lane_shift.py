"""lane_shift — 코사인 램프 · 옮기는 길이(시간 · 횡가속 · 하한) · 구간 좌표 · 옆 차로 중심 따라가기 (S15P21A205-129)."""

import dataclasses
import math

import pytest

from eagleeye_common.lane_spans import LaneSpan
from eagleeye_control.driving import aggressiveness
from eagleeye_control.driving.lane_shift import MIN_SHIFT_M, Ramp, in_span_frame, lateral_offset, shift_length


def span(start, count=200, spacing=0.5):
    """start 부터 100 m · 옆 차로 중심이 3.0 m 에서 0.5 m 마다 1 cm 씩 넓어진다."""
    offsets = tuple(3.0 + 0.01 * k for k in range(count))
    return LaneSpan(start, start + (count - 1) * spacing, 'left', offsets, spacing, ('A',))


def test_ramp_is_flat_outside_and_cosine_inside():
    r = Ramp(10.0, 0.0, 30.0, 1.0)
    assert (r.at(0.0), r.at(20.0), r.at(40.0)) == (0.0, pytest.approx(0.5), 1.0)
    values = [r.at(10.0 + k) for k in range(21)]
    assert values == sorted(values)
    assert r.at(10.5) - r.at(10.0) < r.at(20.5) - r.at(20.0)          # 끝은 완만하고 가운데가 가파르다
    assert Ramp.hold(1.0).at(-5.0) == Ramp.hold(1.0).at(5.0) == 1.0
    assert not r.done(29.9) and r.done(30.0)


def test_shift_length_uses_time_then_lateral_accel_then_floor():
    p3 = aggressiveness.profile(3)
    assert shift_length(1.0, 3.5, p3) == MIN_SHIFT_M
    assert shift_length(8.0, 3.5, p3) == pytest.approx(8.0 * p3.lane_change_sec)
    gentle = dataclasses.replace(p3, lane_change_sec=1.0, max_lateral_accel_mps2=0.5)
    assert shift_length(8.0, 3.5, gentle) == pytest.approx(math.pi * 8.0 * math.sqrt(3.5 / 1.0))


@pytest.mark.parametrize('level', [1, 3, 5])
@pytest.mark.parametrize('v', [3.0, 8.0, 14.0])
def test_lateral_acceleration_stays_within_the_level_limit(level, v):
    p = aggressiveness.profile(level)
    length = shift_length(v, 3.5, p)
    ramp, dt = Ramp(0.0, 0.0, length, 1.0), 0.01
    d = [3.5 * ramp.at(v * k * dt) for k in range(int(length / v / dt) + 3)]
    peak = max(abs(d[k + 1] - 2.0 * d[k] + d[k - 1]) / dt ** 2 for k in range(1, len(d) - 1))
    assert peak <= p.max_lateral_accel_mps2 * 1.02


def test_span_frame_picks_the_nearest_lap():
    seam = span(-50.0)                                                  # -50 ~ 49.5 m · 한 바퀴 200 m
    assert in_span_frame(seam, 195.0, 200.0, True) == -5.0
    assert in_span_frame(seam, 10.0, 200.0, True) == 10.0
    assert in_span_frame(seam, 120.0, 200.0, True) == -80.0             # 다음 바퀴 구간 30 m 앞
    assert in_span_frame(seam, 195.0, 200.0, False) == 195.0


def test_lateral_offset_follows_the_lane_center_and_clamps_at_the_ends():
    lane = span(0.0)                                                    # 0 ~ 99.5 m
    r = Ramp(10.0, 0.0, 30.0, 1.0)
    assert lateral_offset(lane, r, 5.0) == 0.0
    assert lateral_offset(lane, r, 20.0) == pytest.approx(0.5 * (3.0 + 0.01 * 40))
    assert lateral_offset(lane, r, 60.0) == pytest.approx(3.0 + 0.01 * 120)
    assert lateral_offset(lane, r, 150.0) == pytest.approx(3.0 + 0.01 * 199)
