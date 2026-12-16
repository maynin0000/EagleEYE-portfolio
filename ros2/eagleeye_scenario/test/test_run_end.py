# -*- coding: utf-8 -*-
"""시나리오가 **끝나는지** — 참값 AD 는 마지막 점에 서지 못한다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_run_end.py -v

사용자 보고 2026-09-17: *"우회전 5세트를 돌렸더니 모든 run 이 우회전을 마친 뒤
오랫동안 종료되지 않는다."* 도착을 거리로만 봤기 때문이다 —

    if sus_s >= sus_cum[-1] - 2.0:      # 2 m 안에 들어와야 끝

`runs/20260917-142704-batch-turn` 의 회전 run 7개는 전부 마지막 점 **1.8~2.9 m
앞에** 멈췄다(참값 AD 의 종단 제동, 실측 -11 m/s²). 1.8·1.9·2.1 m 인 3개는
끝났고 2.4·2.7·2.9 m 인 4개는 다 온 차를 옆에 두고 배치 시간 초과까지 루프가
돌았다 — 주행 26초, 루프 95~106초. 좌회전도 같은 기하라 마찬가지다.

그래서 **끝 부근에서 멈춰 있으면 도착으로 본다.** 이 파일이 그것을 고정한다.
"""
import os
import sys
import threading
import time

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo.graph import cumulative_length  # noqa: E402
from eagleeye_scenario.runtime import runner as runner_mod  # noqa: E402
from eagleeye_scenario.sim import world as W                # noqa: E402

LENGTH = 100.0
SPACING = 0.5


def path(length=LENGTH):
    n = int(length / SPACING) + 1
    return [[i * SPACING, 0.0] for i in range(n)]


def state(x, kmh):
    """ActorState 흉내. `sim/client.py` 의 도우미가 읽는 자리만 채운다."""
    return {
        'actor_info': {'id': {'value': '1'}, 'object_type': 'OBJECT_TYPE_VEHICLE'},
        'transform': {'location': {'x': x, 'y': 0.0, 'z': 0.0},
                      'rotation': {'z': 0.0}},
        'velocity': {'x': kmh},                 # ActorState.velocity 는 km/h 다
        'angular_velocity': {'z': 0.0},
        'vehicle_state': {'current_link_info': {'id': {'value': 'L1'}}},
    }


class FakeSim:
    """SUSPECT 하나가 `x` 에 서 있다. 시험이 그 값을 움직인다."""

    def __init__(self, x, kmh=0.0):
        self.x = x
        self.kmh = kmh

    def states(self, *a, **k):
        return {'1': state(self.x, self.kmh)}

    def soft(self, *a, **k):
        return None


class Recorded:
    def __init__(self):
        self.ok = True
        self.samples = 0
        self.last_t = 0.0
        self.events = []

    def sample(self, *a, **k):
        self.samples += 1

    def event(self, t, name, **fields):
        self.events.append((name, fields))


@pytest.fixture
def loop(monkeypatch):
    """`_loop` 를 돌릴 준비 — 기록·제어·종료는 흉내만 낸다."""
    monkeypatch.setattr(W, 'control', lambda *a, **k: None)
    monkeypatch.setattr(W, 'release', lambda *a, **k: None)
    # 멈춰 있는 것을 알아보는 시간을 짧게 — 시험이 1.5초씩 기다릴 일이 아니다
    monkeypatch.setattr(runner_mod, 'END_STOP_SEC', 0.2)

    def make(x, kmh=0.0, rate=60.0):
        sim = FakeSim(x, kmh)
        run = runner_mod.ScenarioRunner(sim, rate_hz=rate)
        run.log = lambda *a: None
        run.logs = []
        run.log = run.logs.append
        run.recorder = Recorded()
        monkeypatch.setattr(run, '_record', lambda *a, **k: None)
        monkeypatch.setattr(run, '_shutdown', lambda: None)
        pts = path()
        return run, sim, pts, cumulative_length(pts)

    return make


def test_stopping_short_of_the_end_counts_as_arrival(loop):
    """**이 시험이 그 결함을 고정한다.** 2.5 m 앞에 멈춘 차를 도착으로 본다."""
    run, _sim, pts, cum = loop(LENGTH - 2.5)
    run._loop(pts, cum, {}, None, None, 20.0)
    assert run.outcome == 'END'
    assert [m for m in run.logs if '앞에서 멈췄다' in m], run.logs
    named = [(n, f) for n, f in run.recorder.events if n == 'END_NEAR']
    assert named and named[0][1]['remain'] == pytest.approx(2.5, abs=0.3)


def test_reaching_the_end_still_ends_at_once(loop):
    """가까이 닿았으면 멈추지 않아도 끝난다 — 기존 동작이다."""
    run, _sim, pts, cum = loop(LENGTH - 1.0, kmh=12.0)
    run._loop(pts, cum, {}, None, None, 20.0)
    assert run.outcome == 'END'
    assert [m for m in run.logs if '경로 끝에 도달했다' in m], run.logs


def test_stopping_far_from_the_end_does_not_end(loop):
    """중간에 멈춘 것은 도착이 아니다 — 막혔거나 지령이 안 닿은 것이다.

    그것까지 도착으로 세면 경로를 반만 달린 run 이 정상 데이터로 남는다.
    """
    run, _sim, pts, cum = loop(LENGTH * 0.5)
    thread = threading.Thread(target=run._loop,
                              args=(pts, cum, {}, None, None, 20.0), daemon=True)
    thread.start()
    time.sleep(0.6)                     # END_STOP_SEC(0.2) 의 세 배를 기다린다
    assert thread.is_alive(), '중간에 멈춘 차를 도착으로 봤다'
    run.stop_flag.set()
    thread.join(timeout=2.0)
    assert not thread.is_alive()
    assert run.outcome == 'STOPPED'


def test_creeping_near_the_end_is_not_cut_short(loop):
    """끝 부근에서 **아직 굴러가는** 차는 기다린다. 곧 닿는다."""
    run, sim, pts, cum = loop(LENGTH - 6.0, kmh=8.0)
    thread = threading.Thread(target=run._loop,
                              args=(pts, cum, {}, None, None, 20.0), daemon=True)
    thread.start()
    time.sleep(0.5)
    assert thread.is_alive(), '움직이는 차를 멈춘 것으로 봤다'
    sim.x = LENGTH - 1.0                # 마지막 구간을 지난다
    thread.join(timeout=2.0)
    assert not thread.is_alive()
    assert run.outcome == 'END'
