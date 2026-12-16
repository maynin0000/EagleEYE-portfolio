# -*- coding: utf-8 -*-
"""붙든 신호를 설정에 저장하고 불러오면 다시 건다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_signal_holds.py -v

신호등 카드에서 색을 지정해 둔 신호는 신호 제어(`SignalControl._held`)만 들고 있어, 설정을 저장해도 빠졌다 —
불러온 뒤 교차로 주기대로 돌았다(2026-09-27 sc_test6). 가짜 시뮬레이터는 test_signal_control 의 것을 쓴다.
"""
import os
import sys
import threading
import types

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.runtime import config as cfgmod  # noqa: E402
from eagleeye_scenario.runtime.app import ScenarioApp  # noqa: E402
from eagleeye_scenario.sim import world as W  # noqa: E402

from test_signal_control import make  # noqa: E402


def test_holds_keep_only_the_picked_signal_of_each_group():
    ctl, _sim, _ = make(lights=(('C1', 0, 0), ('C2', 1, 0), ('C3', 50, 0)), synced=[['C1', 'C2']])
    ctl.set('C1', W.TL_RED)
    ctl.set('C3', W.TL_GREEN)
    assert set(ctl.view()['held']) == {'C1', 'C2', 'C3'}       # 연동 묶음까지 붙들고 있다
    assert ctl.holds() == [{'id': 'C1', 'color': W.TL_RED, 'sibling': False},
                           {'id': 'C3', 'color': W.TL_GREEN, 'sibling': False}]


def test_normalize_signal_holds():
    got = cfgmod.normalize_signal_holds([{'id': 'C1', 'color': '1'}, {'id': 'C1', 'color': 16, 'sibling': 1}])
    assert got == [{'id': 'C1', 'color': 16, 'sibling': True}]   # 같은 신호는 뒤의 것
    assert cfgmod.normalize_signal_holds(None) == []
    for bad in ([{'color': 1}], [{'id': 'C1', 'color': 'x'}], [{'id': 'C1', 'color': 0}], ['C1']):
        with pytest.raises(cfgmod.ConfigError):
            cfgmod.normalize_signal_holds(bad)


def test_old_presets_without_holds_still_load():
    cfg = cfgmod.normalize({})
    assert cfg['signal_holds'] == []


def fake_app(ctl, tmp_path, holds=()):
    cfg = cfgmod.new_config()
    cfg['signal_holds'] = list(holds)
    app = types.SimpleNamespace(signals=ctl, config=cfg, lock=threading.RLock(), logs=[],
                                presets=cfgmod.PresetStore(str(tmp_path)))
    app.log = lambda kind, text: app.logs.append((kind, text))
    return app


def test_save_carries_the_held_signals(tmp_path):
    ctl, _sim, _ = make(synced=[['C1', 'C2']])
    ctl.set('C1', W.TL_GREEN)
    app = fake_app(ctl, tmp_path)
    ScenarioApp.save_preset(app, 'demo')
    back = app.presets.load('demo')
    assert back['signal_holds'] == [{'id': 'C1', 'color': W.TL_GREEN, 'sibling': False}]


def test_load_replaces_holds_and_sets_the_saved_ones():
    ctl, sim, _ = make(lights=(('C1', 0, 0), ('C2', 100, 0)))
    ctl.set('C2', W.TL_RED)                                     # 불러오기 전에 붙들고 있던 것
    app = fake_app(ctl, None, holds=[{'id': 'C1', 'color': W.TL_GREEN, 'sibling': False}])
    ScenarioApp._apply_signal_holds(app, replace=True)
    assert set(ctl.view()['held']) == {'C1'}
    assert ctl.view()['held']['C1']['color'] == W.TL_GREEN


def test_start_does_not_reset_what_is_already_held():
    ctl, sim, _ = make()
    app = fake_app(ctl, None, holds=[{'id': 'C1', 'color': W.TL_GREEN, 'sibling': False}])
    ScenarioApp._apply_signal_holds(app, replace=True)
    sets = len(sim.calls_to(W.INFRA + 'SetTrafficLightState'))
    ScenarioApp._apply_signal_holds(app, replace=False)         # 시작 — 이미 같은 색이다
    assert len(sim.calls_to(W.INFRA + 'SetTrafficLightState')) == sets


def test_a_bad_hold_does_not_stop_the_others():
    ctl, _sim, _ = make(refuse=('C1',))
    app = fake_app(ctl, None, holds=[{'id': 'C1', 'color': W.TL_RED, 'sibling': False},
                                    {'id': 'C2', 'color': W.TL_GREEN, 'sibling': False}])
    ScenarioApp._apply_signal_holds(app, replace=True)
    assert set(ctl.view()['held']) == {'C2'}
    assert any(kind == 'warn' and 'C1' in text for kind, text in app.logs)


def test_without_a_simulator_holds_wait_for_start():
    ctl, _sim, _ = make()
    ctl._sim_of = lambda: None
    app = fake_app(ctl, None, holds=[{'id': 'C1', 'color': W.TL_RED, 'sibling': False}])
    ScenarioApp._apply_signal_holds(app, replace=True)
    assert ctl.view()['held'] == {} and any('시작할 때' in text for _k, text in app.logs)
