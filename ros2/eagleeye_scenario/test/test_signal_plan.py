# -*- coding: utf-8 -*-
"""신호 계획 — SUSPECT 근접으로 적색, 정지 뒤 복귀.

    cd ros2/eagleeye_scenario && python -m pytest test/test_signal_plan.py -v

시뮬레이터 없이 돈다. 시간과 경로상 위치를 주입해 **상태 전이만** 본다
(`test_signal_control.py` 와 같은 방식). 실제로 신호가 걸리는지는 시뮬레이터가
있어야 하고, 거는 것은 `runtime/signals.SignalControl` 의 몫이다.

여기서 지키려는 것 중 하나는 **타이머의 기준점**이다. 발동 시점부터 재면 차가
오는 동안 시간이 다 지나 서자마자 초록이 된다 — 60 m 를 25 km/h 로 오는 데
8.6초다. 그래서 기본은 "선 뒤부터" 이고, 그 차이가 여기 고정되어 있다.
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.runtime import config as cfgmod  # noqa: E402
from eagleeye_scenario.runtime import signal_plan as planmod  # noqa: E402
from eagleeye_scenario.runtime import signals as signalsmod  # noqa: E402

RED, GREEN = 1, 16
STOP_LINE_S = 400.0


class Clock:
    """주입할 시계. `time.monotonic` 자리에 들어간다."""

    def __init__(self, t=0.0):
        self.t = float(t)

    def __call__(self):
        return self.t

    def tick(self, seconds):
        self.t += float(seconds)
        return self.t


def _plan(**over):
    raw = {'lights': [{'id': 'MAIN', 'red': RED, 'green': GREEN},
                      {'id': 'CROSS', 'red': GREEN, 'green': RED}]}
    raw.update(over)
    return cfgmod.normalize_signal_plan(raw)


def _seated(**over):
    """발동 지점까지 채운 계획 하나. 지도 없이 `lights_on_route` 로 앉힌다."""
    return planmod.resolve([_plan(**over)], None, lights_on_route={'MAIN': STOP_LINE_S})


def _runner(clock, **over):
    return planmod.SignalPlanRunner(_seated(**over), now=clock)


# ── 발동 지점 ───────────────────────────────────────────────
def test_trigger_is_lead_before_the_stop_line():
    """사람이 발동 지점을 찍지 않는다. 정지선에서 lead_m 을 뺀 자리다."""
    seated = _seated(lead_m=60.0)[0]
    assert seated['s_stop_line'] == STOP_LINE_S
    assert seated['s_trigger'] == STOP_LINE_S - 60.0
    assert seated['off_route'] is False


def test_trigger_never_goes_before_the_route_start():
    """경로 시작보다 앞이면 0 에 붙인다. 발동하지 않는 것보다 낫다."""
    seated = planmod.resolve([_plan(lead_m=200.0)], None,
                             lights_on_route={'MAIN': 50.0})[0]
    assert seated['s_trigger'] == 0.0


def test_a_light_off_the_route_is_marked_not_dropped():
    """경로 위에 정지선이 없으면 발동하지 않는다. 지우지는 않는다 — 화면이 알려야 한다."""
    seated = planmod.resolve([_plan()], None, lights_on_route={})[0]
    assert seated['s_trigger'] is None
    assert seated['off_route'] is True
    assert planmod.SignalPlanRunner([seated]).plans == []


def test_resolve_does_not_touch_the_original():
    """설정을 고치지 않는다. 경로가 바뀌면 다시 앉히는데 그때 값이 겹치면 안 된다."""
    plan = _plan()
    planmod.resolve([plan], None, lights_on_route={'MAIN': STOP_LINE_S})
    assert 's_trigger' not in plan


# ── 발동 ────────────────────────────────────────────────────
def test_does_not_fire_before_the_trigger():
    run = _runner(Clock())
    assert run.step(STOP_LINE_S - 61.0, 25.0) is None
    assert run.active is None


def test_fires_once_and_sets_every_light_in_the_group():
    """묶음 전체를 한 번에 건다. 교차 방향을 녹색으로 두는 것이 이 계획의 목적이다."""
    run = _runner(Clock())
    order = run.step(STOP_LINE_S - 40.0, 25.0)
    assert order['phase'] == 'RED'
    assert order['lights'] == [{'id': 'MAIN', 'color': RED},
                               {'id': 'CROSS', 'color': GREEN}]
    assert run.active == 0
    # 같은 계획이 두 번 걸리지 않는다.
    assert run.step(STOP_LINE_S - 30.0, 25.0) is None


# ── 복귀 ────────────────────────────────────────────────────
def test_timer_starts_when_the_suspect_stops():
    """**타이머는 선 뒤부터 잰다.** 발동부터 재면 서자마자 초록이 된다."""
    clock = Clock()
    run = _runner(clock, hold_sec=10.0)
    assert run.step(STOP_LINE_S - 40.0, 25.0)['phase'] == 'RED'

    # 정지선까지 오는 동안(9초) 초록이 되면 안 된다.
    clock.tick(9.0)
    assert run.step(STOP_LINE_S - 1.0, 4.0) is None

    clock.tick(1.0)
    assert run.step(STOP_LINE_S, 0.0) is None       # 이제 막 섰다
    clock.tick(9.9)
    assert run.step(STOP_LINE_S, 0.0) is None
    clock.tick(0.2)
    order = run.step(STOP_LINE_S, 0.0)
    assert order['phase'] == 'GREEN'
    assert order['lights'] == [{'id': 'MAIN', 'color': GREEN},
                               {'id': 'CROSS', 'color': RED}]
    assert order['timed_out'] is False
    assert order['waited'] == pytest.approx(10.1, abs=0.2)


def test_from_stop_off_measures_from_the_trigger():
    clock = Clock()
    run = _runner(clock, hold_sec=10.0, from_stop=False)
    assert run.step(STOP_LINE_S - 40.0, 25.0)['phase'] == 'RED'
    clock.tick(9.9)
    assert run.step(STOP_LINE_S - 10.0, 25.0) is None
    clock.tick(0.2)
    assert run.step(STOP_LINE_S - 8.0, 25.0)['phase'] == 'GREEN'


def test_gives_up_waiting_if_the_suspect_never_stops():
    """안 서면 상한에서 되돌린다. 그리고 그랬다는 것을 남긴다."""
    clock = Clock()
    run = _runner(clock, hold_sec=10.0, max_wait_sec=30.0)
    run.step(STOP_LINE_S - 40.0, 25.0)
    clock.tick(29.9)
    assert run.step(STOP_LINE_S + 50.0, 25.0) is None
    clock.tick(0.2)
    order = run.step(STOP_LINE_S + 60.0, 25.0)
    assert order['phase'] == 'GREEN'
    assert order['timed_out'] is True
    assert run.active is None


def test_timer_off_holds_red_forever():
    """타이머를 끄면 되돌리지 않는다. 시나리오가 끝날 때 `release` 로 풀린다."""
    clock = Clock()
    run = _runner(clock, timer=False, hold_sec=1.0, max_wait_sec=5.0)
    assert run.step(STOP_LINE_S - 40.0, 25.0)['phase'] == 'RED'
    for _ in range(20):
        clock.tick(10.0)
        assert run.step(STOP_LINE_S, 0.0) is None
    assert run.active == 0, '타이머를 꺼도 걸어 둔 상태로 남아 있어야 한다'


def test_timer_off_ignores_the_wait_cap():
    """상한도 걸지 않는다 — 끈 것은 사람의 뜻이다. 안 서도 적색으로 둔다."""
    clock = Clock()
    run = _runner(clock, timer=False, max_wait_sec=5.0)
    run.step(STOP_LINE_S - 40.0, 25.0)
    clock.tick(600.0)
    assert run.step(STOP_LINE_S + 500.0, 25.0) is None


def test_hold_sec_is_settable():
    """유지 시간은 계획마다 정한다. 3초와 20초가 서로 다른 시점에 복귀한다."""
    for hold in (3.0, 20.0):
        clock = Clock()
        run = _runner(clock, hold_sec=hold, max_wait_sec=300.0)
        run.step(STOP_LINE_S - 40.0, 25.0)
        run.step(STOP_LINE_S, 0.0)              # 섰다
        clock.tick(hold - 0.2)
        assert run.step(STOP_LINE_S, 0.0) is None, '%.0f초보다 일찍 돌아왔다' % hold
        clock.tick(0.4)
        assert run.step(STOP_LINE_S, 0.0)['phase'] == 'GREEN'


def test_timer_defaults_on():
    """지정하지 않으면 켜져 있다. 예전 계획이 그대로 돈다."""
    assert cfgmod.normalize_signal_plan({'lights': [{'id': 'A'}]})['timer'] is True


def test_crawling_is_not_stopped():
    """기어 D 크리핑(2 km/h)을 정지로 보면 안 된다 — 서기 전에 초록이 된다."""
    clock = Clock()
    run = _runner(clock, hold_sec=5.0)
    run.step(STOP_LINE_S - 40.0, 25.0)
    for _ in range(10):
        clock.tick(1.0)
        assert run.step(STOP_LINE_S - 5.0, 2.0) is None, 'crawl 을 정지로 봤다'


def test_missing_speed_does_not_start_the_timer():
    """속도를 모르면(SUSPECT 상태가 없는 틱) 섰다고 보지 않는다."""
    clock = Clock()
    run = _runner(clock, hold_sec=5.0)
    run.step(STOP_LINE_S - 40.0, 25.0)
    clock.tick(20.0)
    assert run.step(STOP_LINE_S, None) is None


# ── 여러 계획 ───────────────────────────────────────────────
def test_two_plans_fire_at_their_own_points():
    clock = Clock()
    seated = planmod.resolve(
        [_plan(lead_m=60.0), _plan(lead_m=60.0)], None,
        lights_on_route={'MAIN': STOP_LINE_S})
    seated[1]['s_trigger'] = STOP_LINE_S + 200.0
    run = planmod.SignalPlanRunner(seated, now=clock)

    assert run.step(STOP_LINE_S - 40.0, 25.0)['index'] == 0
    assert run.step(STOP_LINE_S - 30.0, 0.0) is None    # 막 섰다
    clock.tick(11.0)
    back = run.step(STOP_LINE_S - 30.0, 0.0)
    assert back['index'] == 0 and back['phase'] == 'GREEN'
    assert back['timed_out'] is False, '상한이 아니라 정지 시간으로 되돌아야 한다'
    assert run.step(STOP_LINE_S + 250.0, 25.0)['index'] == 1


def test_one_order_per_tick():
    """한 틱에 하나만 돌려준다. 받는 쪽이 gRPC 를 부르므로 몰아서 부르지 않는다."""
    clock = Clock()
    seated = planmod.resolve([_plan(), _plan()], None,
                             lights_on_route={'MAIN': STOP_LINE_S})
    run = planmod.SignalPlanRunner(seated, now=clock)
    first = run.step(STOP_LINE_S, 25.0)
    assert first['index'] == 0
    assert run.step(STOP_LINE_S, 25.0)['index'] == 1


# ── 설정 검사 ───────────────────────────────────────────────
def test_colours_match_what_the_screen_offers():
    """설정이 받는 색과 화면 버튼이 갈리면 안 된다.

    `config` 는 `signals` 를 import 하지 않는다 — 설정 검사는 시뮬레이터 없이도
    돌아야 하기 때문이다. 그래서 목록이 둘인데, 같은지는 여기서 본다.
    """
    assert cfgmod.SIGNAL_COLOR_BITS == signalsmod.ALLOWED_COLORS


def test_refuses_a_plan_with_no_lights():
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize_signal_plan({'lights': []})


def test_refuses_a_colour_the_simulator_does_not_take():
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize_signal_plan({'lights': [{'id': 'A', 'red': 7}]})


def test_refuses_the_same_light_twice():
    """같은 신호를 두 번 걸면 나중 것이 앞 것을 조용히 덮는다."""
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize_signal_plan(
            {'lights': [{'id': 'A', 'red': RED}, {'id': 'A', 'red': GREEN}]})


def test_defaults_carry_into_a_preset():
    """프리셋에 실려야 시나리오를 저장해 두고 그대로 다시 낼 수 있다."""
    cfg = cfgmod.normalize({'signal_plan': [{'lights': [{'id': 'A'}]}]})
    assert cfg['signal_plan'][0]['lights'] == [{'id': 'A', 'red': RED,
                                                'green': GREEN}]
    assert cfgmod.new_config()['signal_plan'] == []


# ── 실행기 연결 ─────────────────────────────────────────────
class _FakeSignals:
    """`SignalControl` 자리. 건 것을 모아 둔다."""

    def __init__(self, fail=()):
        self.set_calls = []
        self.watching = None
        self.released = []
        self._fail = set(fail)

    def set(self, light_id, color, sibling=False):
        if light_id in self._fail:
            raise RuntimeError('시뮬레이터에 연결되지 않았다')
        self.set_calls.append((light_id, color))

    def watch(self, on):
        self.watching = bool(on)

    def release(self, light_id=None):
        # **인자를 기억한다.** None 이면 통째로 푸는 것이라 그것이 곧 결함이다.
        self.released.append(light_id)


class _FakeRecorder:
    ok = False                  # `_shutdown` 이 여기서 기록을 닫으려 든다

    def __init__(self):
        self.events = []

    def event(self, t, kind, **fields):
        self.events.append((kind, fields))


def _runner_with(signals):
    from eagleeye_scenario.runtime.runner import ScenarioRunner
    run = ScenarioRunner(sim=object(), rate_hz=30.0, log=lambda *_: None,
                         suspect_transport='grpc', signal_control=signals)
    run.recorder = _FakeRecorder()
    return run


def test_runner_skips_the_plan_when_it_cannot_set_signals():
    """관리 페이지 없이 실행기만 쓸 때. 조용히 건너뛰지 않고 까닭을 남긴다."""
    lines = []
    from eagleeye_scenario.runtime.runner import ScenarioRunner
    run = ScenarioRunner(sim=object(), rate_hz=30.0, log=lines.append,
                         suspect_transport='grpc', signal_control=None)
    assert run._signal_plan({'signal_plan': [_plan()]}, None) == []
    assert any('신호를 걸 수단이 없어' in line for line in lines)


def test_runner_seats_a_plan_it_can_fire():
    signals = _FakeSignals()
    run = _runner_with(signals)
    live = run._signal_plan({'signal_plan': [_plan()]}, _StopLineMap())
    assert len(live) == 1
    assert live[0]['s_trigger'] == STOP_LINE_S - 60.0


def test_runner_does_not_turn_on_colour_reading():
    """**색 읽기는 켜지 않는다.** 붙들기는 화면과 무관하게 돌고, 읽기는 제어기
    한 바퀴만큼 `SimClient` 락을 잡는다 — Sangam 은 교차로가 51곳이다.
    """
    signals = _FakeSignals()
    run = _runner_with(signals)
    run._signal_plan({'signal_plan': [_plan()]}, _StopLineMap())
    assert signals.watching is None


def test_runner_drops_a_plan_that_cannot_fire():
    signals = _FakeSignals()
    run = _runner_with(signals)
    assert run._signal_plan({'signal_plan': [_plan()]}, _StopLineMap(lights=())) == []


def test_runner_sets_every_light_and_records_it():
    signals = _FakeSignals()
    run = _runner_with(signals)
    order = planmod.SignalPlanRunner(_seated()).step(STOP_LINE_S, 25.0)
    run._run_signal_order(1.5, order)

    assert signals.set_calls == [('MAIN', RED), ('CROSS', GREEN)]
    kind, fields = run.recorder.events[0]
    assert kind == 'SIGNAL'
    assert fields['phase'] == 'RED' and fields['lights'] == 'MAIN CROSS'


def test_runner_keeps_going_when_one_light_fails():
    """한 신호가 안 걸려도 나머지는 건다. 기록에는 걸린 것만 남는다."""
    signals = _FakeSignals(fail={'MAIN'})
    run = _runner_with(signals)
    order = planmod.SignalPlanRunner(_seated()).step(STOP_LINE_S, 25.0)
    run._run_signal_order(1.5, order)

    assert signals.set_calls == [('CROSS', GREEN)]
    assert run.recorder.events[0][1]['lights'] == 'CROSS'


def test_shutdown_releases_only_what_the_plan_set():
    """시나리오가 끝나도 **사람이 손으로 건 신호는 그대로 둔다.**

    인자 없는 `release()` 는 붙들어 둔 것을 통째로 비운다. 그러면 화면에서
    녹색으로 고정해 둔 신호까지 시나리오가 끝나는 순간 교차로 주기로 돌아간다
    (2026-09-24 Sangam 실측 — 녹색 고정 5개 중 4개가 적색으로).
    """
    signals = _FakeSignals()
    run = _runner_with(signals)
    order = planmod.SignalPlanRunner(_seated()).step(STOP_LINE_S, 25.0)
    run._run_signal_order(1.5, order)
    run._shutdown()

    assert signals.released == ['MAIN', 'CROSS'],         '계획이 건 것만 풀어야 한다 (푼 것: %s)' % signals.released


def test_shutdown_releases_nothing_when_no_plan_fired():
    signals = _FakeSignals()
    run = _runner_with(signals)
    run._shutdown()
    assert signals.released == []


class _StopLineMap:
    """`ad.stoplines` 의 정지선 지도 자리. `resolve` 가 보는 것만 흉내낸다."""

    class _Line:
        def __init__(self, s, light_ids):
            self.s, self.light_ids = s, light_ids

    def __init__(self, lights=('MAIN',)):
        self.stop_lines = [self._Line(STOP_LINE_S, tuple(lights))] if lights else []
