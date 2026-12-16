# -*- coding: utf-8 -*-
"""시나리오 시작이 PATROL 을 옮기는가 — 데이터 수집에서만 (S15P21A205-136).

    cd ros2/eagleeye_scenario && python -m pytest test/test_patrol_placement.py -v

실제 시연에서는 PATROL 을 순찰 스택이 제 코스로 몬다. 관제 연동은 순찰이 RUNNING 이 된 뒤에 시작을 걸어서,
여기서 옮기면 코스를 돌던 차가 순간이동한다.
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.runtime import config as cfgmod  # noqa: E402
from eagleeye_scenario.runtime import runner as runner_mod  # noqa: E402
from eagleeye_scenario.sim import world as W  # noqa: E402

POINTS = [(0.0, 0.0), (10.0, 0.0), (20.0, 0.0)]


class FakeSim:
    def soft(self, *a, **k):
        return None

    def states(self, *a, **k):
        return {}


@pytest.fixture()
def run(monkeypatch):
    placed = []
    monkeypatch.setattr(W, 'place', lambda sim, vid, xyz, heading: placed.append((vid, xyz, heading)))
    r = runner_mod.ScenarioRunner(FakeSim())
    r.logs = []
    r.log = r.logs.append
    r.patrol_id = '0'
    r.placed = placed
    return r


def test_collect_mode_puts_patrol_at_the_route_start(run):
    assert run._place_patrol(cfgmod.MODE_COLLECT, {'z': 0}, POINTS, 1.5) is True
    assert run.placed == [('0', [0.0, 0.0, 1.5], 0.0)]


def test_demo_mode_leaves_patrol_where_the_patrol_stack_drives_it(run):
    assert run._place_patrol(cfgmod.MODE_DEMO, {'z': 0}, POINTS, 1.5) is False
    assert run.placed == []
    assert any('옮기지 않는다' in line for line in run.logs)


def test_demo_mode_moves_patrol_to_the_patrol_route_start_when_given(run):
    start = {'route_code': 'ROUTE_A', 'start_m': 120.0, 'position': [50.0, -3.0], 'heading_deg': 90.0}
    assert run._place_patrol(cfgmod.MODE_DEMO, {'z': 0}, POINTS, 1.5, start) is True
    assert run.placed == [('0', [50.0, -3.0, 1.5], 90.0)], 'SUSPECT 경로 시작점이 아니라 순찰 경로 출발 위치다'


def test_collect_mode_ignores_a_patrol_route_start(run):
    start = {'route_code': 'ROUTE_A', 'start_m': 120.0, 'position': [50.0, -3.0], 'heading_deg': 90.0}
    run._place_patrol(cfgmod.MODE_COLLECT, {'z': 0}, POINTS, 1.5, start)
    assert run.placed == [('0', [0.0, 0.0, 1.5], 0.0)]


@pytest.mark.parametrize('mode', [cfgmod.MODE_COLLECT, cfgmod.MODE_DEMO])
def test_no_patrol_no_placement(run, mode):
    assert run._place_patrol(mode, None, POINTS, 0.0) is False
    assert run.placed == []


# ── 관리 페이지 시작이 출발 위치를 실행기에 넘기는가 ──────────
from test_batch import FakeRunner, app_with  # noqa: E402

START = {'route_code': 'ROUTE_A', 'start_m': 120.0, 'position': [50.0, -3.0], 'heading_deg': 90.0}


def _started(tmp_path, mode, patrol_route, place_patrol=True):
    runner = FakeRunner(outcomes=['HANG'])
    app = app_with(runner, tmp_path)
    app.route = {'points': POINTS, 'links': []}
    app.config['mode'] = mode
    app.config['patrol_route'] = patrol_route
    app.patrol_courses.start_for = lambda map_name, code: START if code == 'ROUTE_A' else None
    app.start(place_patrol=place_patrol)
    app.stop()
    return runner.calls[-1]['patrol_start'], [t['text'] for t in app.events]


def test_demo_start_hands_the_patrol_route_start_to_the_runner(tmp_path):
    got, _logs = _started(tmp_path, cfgmod.MODE_DEMO, 'ROUTE_A')
    assert got == START


def test_the_control_link_start_does_not_move_patrol_again(tmp_path):
    got, _logs = _started(tmp_path, cfgmod.MODE_DEMO, 'ROUTE_A', place_patrol=False)
    assert got is None


def test_collect_start_does_not_use_the_patrol_route(tmp_path):
    got, _logs = _started(tmp_path, cfgmod.MODE_COLLECT, 'ROUTE_A')
    assert got is None


def test_a_route_without_a_start_says_so_and_still_starts(tmp_path):
    got, logs = _started(tmp_path, cfgmod.MODE_DEMO, 'ROUTE_B')
    assert got is None and any('출발 위치가 없다' in t for t in logs)


def test_the_patrol_route_is_a_checked_setting():
    assert cfgmod.normalize({'patrol_route': 'route_a'})['patrol_route'] == 'ROUTE_A'
    assert cfgmod.normalize({})['patrol_route'] == ''
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize({'patrol_route': '순찰'})
