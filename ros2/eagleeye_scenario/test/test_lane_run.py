# -*- coding: utf-8 -*-
"""SUSPECT 가 옆 차선을 탈 때 무엇을 어느 경로에서 재는가 — 시뮬레이터 없이.

    cd ros2/eagleeye_scenario && python -m pytest test/test_lane_run.py -v

`gt.csv` 의 열 의미가 걸린 부분이다. 한 경로에서 다 재면

    · 옆 차선 주행이 **상시 3.5 m 경로 이탈**로 읽혀 주행이 중단되고
    · 차선 유지 오차(`sus_cte`)가 차선 폭에 묻혀 사라진다

그래서 기준 경로와 SUSPECT 자기 경로를 나눠 쓴다 (`runtime/runner.py:_loop`).
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo.graph import cumulative_length  # noqa: E402
from eagleeye_scenario.runtime.recorder import COLUMNS  # noqa: E402
from eagleeye_scenario.runtime.runner import ScenarioRunner  # noqa: E402


def straight(length=200.0, spacing=0.5, offset=0.0):
    """y = offset 인 직선 경로."""
    n = int(length / spacing) + 1
    return [[i * spacing, offset] for i in range(n)]


class Recorded:
    """기록을 붙잡아 두는 가짜 Recorder. 계약은 `sample` 하나다."""

    def __init__(self):
        self.rows = []
        self.ok = True
        self.dir = None
        self.samples = 0
        self.last_t = 0.0

    def sample(self, t, suspect, patrol, gap, gap_target, zone, **kw):
        self.samples += 1
        self.rows.append({'t': t, 'suspect': suspect, 'patrol': patrol,
                          'gap': gap, 'zone': zone})

    def event(self, *a, **k):
        pass


def run_with(base_points, sus_points, xy):
    """기록 한 줄을 만든다. 차는 `xy` 에 있다."""
    runner = ScenarioRunner(None)
    runner.recorder = Recorded()
    sus_cum = cumulative_length(sus_points)
    index = min(range(len(sus_points)),
                key=lambda i: math.dist(sus_points[i], xy))
    from eagleeye_scenario.mgeo.graph import lateral_offset
    # 실행기와 같은 규칙 — 경로가 같으면 lane_offset 을 재지 않는다
    # (`runtime/runner.py:_loop` 의 own_path).
    lane_offset = None
    if sus_points is not base_points:
        base_index = min(range(len(base_points)),
                         key=lambda i: math.dist(base_points[i], xy))
        lane_offset = lateral_offset(base_points, base_index, xy)
    state = {'actor_info': {'id': {'value': '1'}},
             'transform': {'location': {'x': xy[0], 'y': xy[1], 'z': 0.0},
                           'rotation': {'x': 0.0, 'y': 0.0, 'z': 0.0}},
             'velocity': {'x': 40.0, 'y': 0.0, 'z': 0.0}}
    runner._record(1.0, state, None, sus_cum[index], None, None, 25.0,
                   None, points=base_points, sus_index=index,
                   sus_points=sus_points, lane_offset=lane_offset)
    return runner.recorder.rows[-1]


def test_cte_is_measured_against_the_suspect_own_path():
    """SUSPECT 가 자기 차선 중앙을 달리면 cte 는 0 에 가깝다 — 3.5 가 아니다."""
    base = straight()
    lane = straight(offset=-3.5)          # 우측 한 칸 (좌측이 양수 규약)
    row = run_with(base, lane, (100.0, -3.5))
    assert abs(row['suspect']['cte']) < 0.1


def test_lane_offset_carries_the_relation_to_the_base_path():
    base = straight()
    lane = straight(offset=-3.5)
    row = run_with(base, lane, (100.0, -3.5))
    # 우측이므로 음수여야 한다 (좌측 양수 규약 — rel_y 와 같은 축)
    assert row['suspect']['lane_offset'] == pytest.approx(-3.5, abs=0.1)


def test_left_lane_offset_is_positive():
    base = straight()
    lane = straight(offset=3.5)
    row = run_with(base, lane, (100.0, 3.5))
    assert row['suspect']['lane_offset'] == pytest.approx(3.5, abs=0.1)


def test_same_lane_leaves_lane_offset_empty():
    """같은 차선 주행에서는 열이 비어야 한다. 0 과 빈칸은 뜻이 다르다."""
    base = straight()
    row = run_with(base, base, (100.0, 0.0))
    assert row['suspect']['lane_offset'] is None


def test_drift_inside_the_lane_shows_up_in_cte():
    base = straight()
    lane = straight(offset=-3.5)
    row = run_with(base, lane, (100.0, -4.3))     # 차선 안에서 0.8 m 벗어남
    assert row['suspect']['cte'] == pytest.approx(-0.8, abs=0.1)
    assert row['suspect']['lane_offset'] == pytest.approx(-4.3, abs=0.1)


def test_lane_offset_column_is_outside_the_43_column_contract():
    """AI 파서는 DictReader 라 뒤에 붙는 열을 무시한다 — 43열 계약을 깨지 않는다.

    "마지막 열인가" 로 재지 않는다. 시나리오 고유 열은 뒤에 계속 붙는다
    (`sus_overtake` 가 그렇게 들어왔다). 계약은 **앞 43열이 그대로인가** 다.
    """
    assert 'sus_lane_offset' in COLUMNS
    assert COLUMNS.index('sus_lane_offset') >= 43
    assert COLUMNS.index('sus_cte') < 43


def test_offset_path_does_not_look_like_a_route_departure():
    """이탈 판정은 **자기 경로** 기준이어야 한다.

    기준 경로로 재면 옆 차선 주행이 3.5 m 상시 이탈이 되고, 한도(8 m)에 닿는
    순간 모든 옆 차선 run 이 중단된다.
    """
    base = straight()
    lane = straight(offset=-3.5)
    cum = cumulative_length(lane)
    xy = (100.0, -3.5)
    index = min(range(len(lane)), key=lambda i: math.dist(lane[i], xy))
    own = math.dist(lane[index], xy)
    base_index = min(range(len(base)), key=lambda i: math.dist(base[i], xy))
    versus_base = math.dist(base[base_index], xy)
    assert own < 0.1
    assert versus_base > 3.0
    assert cum[index] == pytest.approx(100.0, abs=0.5)
