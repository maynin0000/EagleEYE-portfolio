"""suspect_fix — 쫓는 트랙이 SUSPECT 인지 가르는 판정(판단 · 제어가 같이 쓴다)."""

import json

import pytest

from eagleeye_common import suspect_fix as sf


def fix(x=0.0, y=0.0, vx=10.0, vy=0.0, sent_at=None):
    return sf.Fix(x, y, vx, vy, sent_at)


def test_parse():
    f = sf.parse(json.dumps({'x': 1, 'y': 2, 'vx': 3, 'vy': 4, 'sent_at': 5}))
    assert f == sf.Fix(1.0, 2.0, 3.0, 4.0, 5.0)
    with pytest.raises(sf.FixError):
        sf.parse('{"x": 1}')
    with pytest.raises(sf.FixError):
        sf.parse('nope')


def test_next_lane_is_not_the_suspect_but_front_back_error_is():
    f = fix()
    assert sf.matches(f, 0.0, 4.5, 1.5)              # 앞 4.5 m · 옆 1.5 m — 트랙 중심 · 지연 오차
    assert not sf.matches(f, 0.0, 0.0, 3.5)          # 옆 차로 중심
    assert not sf.matches(f, 0.0, 6.0, 0.0)          # 앞 6 m — 앞차


def test_prediction_moves_with_time():
    f = fix()
    assert sf.matches(f, 1.0, 10.0, 0.0)
    assert not sf.matches(f, 0.0, 10.0, 0.0)


def test_slow_suspect_uses_a_circle():
    f = fix(vx=0.5)
    assert sf.matches(f, 0.0, 0.0, 3.0)              # 방향을 믿지 않는다 — 반경 3.5 m
    assert not sf.matches(f, 0.0, 0.0, 4.0)


def test_holder_goes_stale():
    h = sf.FixHolder(fresh_sec=1.0)
    assert h.current(0.0) is None
    h.receive(fix(sent_at=99.8), mono_now=10.0, wall_now=100.0)
    got, dt = h.current(10.5)
    assert got.x == 0.0 and dt == pytest.approx(0.7)
    assert h.current(11.1) is None
