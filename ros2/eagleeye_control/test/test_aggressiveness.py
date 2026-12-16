"""aggressiveness — 공격성 1~5 기준치 · 사이 단계 · 명세 하한 · 잘못된 단계 (S15P21A205-128)."""

import dataclasses

import pytest

from eagleeye_control.driving.aggressiveness import (ANCHORS, DEFAULT_LEVEL, LEVELS, ManeuverProfile,
                                                     describe, profile)

# 단계가 오를수록 작아지는 기준(더 짧은 간격 · 시간 · 여유)과 커지는 기준(허용 횡가속)
SHRINKING = ('overtake_speed_gap_mps', 'overtake_hold_sec', 'lane_front_gap_m', 'lane_rear_ttc_sec',
             'lane_change_sec', 'avoid_side_clearance_m')
GROWING = ('max_lateral_accel_mps2',)


def test_every_field_is_classified():
    names = {f.name for f in dataclasses.fields(ManeuverProfile)}
    assert names == set(SHRINKING) | set(GROWING)


def test_anchor_levels_use_the_table():
    for level in (1, 3, 5):
        assert profile(level) == ANCHORS[level]
    assert DEFAULT_LEVEL == 3


@pytest.mark.parametrize('level, low, high', [(2, 1, 3), (4, 3, 5)])
def test_in_between_levels_are_midpoints(level, low, high):
    p = profile(level)
    for f in dataclasses.fields(ManeuverProfile):
        expected = (getattr(ANCHORS[low], f.name) + getattr(ANCHORS[high], f.name)) / 2.0
        assert getattr(p, f.name) == pytest.approx(expected), f.name


def test_more_aggressive_never_asks_for_more_room():
    profiles = [profile(level) for level in LEVELS]
    for name in SHRINKING:
        values = [getattr(p, name) for p in profiles]
        assert values == sorted(values, reverse=True), name
    for name in GROWING:
        values = [getattr(p, name) for p in profiles]
        assert values == sorted(values), name


@pytest.mark.parametrize('bad', [0, 6, -1, 2.5, 3.0, True, '3', None])
def test_rejects_anything_but_levels_one_to_five(bad):
    with pytest.raises(ValueError):
        profile(bad)


def test_describe_names_the_level_and_key_numbers():
    text = describe(3)
    assert text.startswith('3(보통)') and '추월 속도차 3 m/s' in text and '측면 여유 1 m' in text
    assert describe(5).startswith('5(매우 공격)')
