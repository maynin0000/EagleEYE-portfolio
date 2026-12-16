# -*- coding: utf-8 -*-
"""차량 큐 — 언제 어느 NPC 에 무엇을 시키는가 (S15P21A205-227).

    cd ros2/eagleeye_scenario && python -m pytest test/test_cues.py -v

시뮬레이터 없이 돈다. 시간과 경로상 위치를 주입해 **상태 전이만** 본다
(`test_signal_plan.py` 와 같은 방식).

여기서 지키려는 것 셋 —

  · **한 틱의 사건은 그 틱에 전부 본다.** 외부 신호와 신호 계획 발동은 그 틱에만
    들어온다. 먼저 걸린 큐 하나를 내보내고 돌아가면 같은 신호를 기다리던 나머지
    큐가 영영 안 걸린다
  · **`AFTER_STOP` 은 한 번 움직인 뒤부터 본다.** 주행 첫 틱의 SUSPECT 속도는
    0 이라, 그대로 두면 교차 차량이 시나리오 시작과 함께 지나가 버린다
  · **대기 차량은 출발 전에 도착 판정되지 않는다.** 출발점이 도착점에서 8 m
    안이면 (`npc.ARRIVAL_RADIUS`) 출발도 전에 "도착" 이 나서 영영 안 움직인다
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.runtime import config as cfgmod  # noqa: E402
from eagleeye_scenario.runtime import cues as cuesmod  # noqa: E402
from eagleeye_scenario.runtime.npc import ID_PREFIX, NpcTraffic, vehicle_id  # noqa: E402

from test_npc import FakeSim  # noqa: E402


class Clock:
    """주입할 시계. `time.monotonic` 자리에 들어간다."""

    def __init__(self, t=0.0):
        self.t = float(t)

    def __call__(self):
        return self.t

    def tick(self, seconds):
        self.t += float(seconds)
        return self.t


def _cue(**over):
    """정규화를 거친 큐 하나. 기본은 "SUSPECT 가 선 뒤 NPC 1 을 출발"."""
    raw = {'target': 0, 'trigger': 'AFTER_STOP', 'action': 'GO'}
    raw.update(over)
    return cfgmod.normalize_cue(raw)


def _runner(cues, clock=None):
    return cuesmod.CueRunner(cues, now=clock or Clock())


# ── 트리거: 경로상 위치 ─────────────────────────────────────
def test_at_s_does_not_fire_before_the_point():
    run = _runner([_cue(trigger='AT_S', s=120.0)])
    assert run.step(119.9, 30.0) is None


def test_at_s_fires_at_the_point():
    run = _runner([_cue(trigger='AT_S', s=120.0)])
    order = run.step(120.0, 30.0)
    assert order is not None
    assert order['action'] == 'GO' and order['target'] == 0


# ── 트리거: 신호 계획 ───────────────────────────────────────
def _red(index=0):
    """`SignalPlanRunner.step` 이 적색을 걸 때 내는 것 중 큐가 보는 칸만."""
    return {'index': index, 'phase': 'RED'}


def test_after_signal_fires_on_its_own_plan():
    run = _runner([_cue(trigger='AFTER_SIGNAL', plan=1)])
    assert run.step(10.0, 30.0, _red(0)) is None, '남의 계획에 걸리면 안 된다'
    assert run.step(10.0, 30.0, _red(1)) is not None


def test_after_signal_ignores_the_return_to_green():
    """복귀(GREEN)는 발동이 아니다. 교차 차량은 적색을 걸 때 나가야 한다."""
    run = _runner([_cue(trigger='AFTER_SIGNAL', plan=0)])
    assert run.step(10.0, 30.0, {'index': 0, 'phase': 'GREEN'}) is None


def test_after_signal_needs_an_order_that_tick():
    run = _runner([_cue(trigger='AFTER_SIGNAL', plan=0)])
    assert run.step(10.0, 30.0, None) is None


# ── 트리거: SUSPECT 정지 ────────────────────────────────────
def test_after_stop_ignores_the_standstill_at_the_start():
    """**머리말의 둘째 항목.** 출발 전 0 km/h 를 정지로 세면 안 된다."""
    run = _runner([_cue(trigger='AFTER_STOP')])
    for _ in range(30):
        assert run.step(0.0, 0.0) is None


def test_after_stop_fires_once_the_car_has_moved_and_stopped():
    run = _runner([_cue(trigger='AFTER_STOP')])
    assert run.step(0.0, 0.0) is None
    assert run.step(10.0, 30.0) is None          # 움직였다
    assert run.step(60.0, 0.4) is not None       # 섰다


def test_creeping_is_not_moving():
    """기어 D 크리핑(2 km/h)을 "움직였다" 로 세면 안 된다 — 그대로 정지로 읽힌다."""
    run = _runner([_cue(trigger='AFTER_STOP')])
    for _ in range(10):
        assert run.step(1.0, 2.0) is None


# ── 트리거: 외부 신호 ───────────────────────────────────────
def test_external_fires_only_on_its_own_name():
    run = _runner([_cue(trigger='EXTERNAL', name='POLICE_DISPATCH')])
    assert run.step(10.0, 30.0, None, {'MANUAL_1'}) is None
    assert run.step(10.0, 30.0, None, {'POLICE_DISPATCH'}) is not None


def test_external_does_nothing_without_a_signal():
    run = _runner([_cue(trigger='EXTERNAL', name='POLICE_DISPATCH')])
    for _ in range(10):
        assert run.step(10.0, 30.0) is None


def test_external_names_lists_what_this_run_waits_for():
    """화면이 **걸린 버튼만** 그릴 수 있어야 한다. 쓰지도 않는 신호 버튼이 떠
    있으면 눌러 놓고 왜 아무 일도 안 나는지 찾게 된다."""
    run = _runner([_cue(trigger='EXTERNAL', name='POLICE_DISPATCH'),
                   _cue(trigger='AT_S', s=10.0)])
    assert run.external_names() == ['POLICE_DISPATCH']


# ── 지연 ───────────────────────────────────────────────────
def test_the_delay_is_measured_from_the_event():
    clock = Clock()
    run = _runner([_cue(trigger='AT_S', s=100.0, delay_sec=3.0)], clock)
    assert run.step(100.0, 30.0) is None         # 사건은 났다. 아직 이르다
    clock.tick(2.9)
    assert run.step(101.0, 30.0) is None
    clock.tick(0.2)
    order = run.step(102.0, 30.0)
    assert order is not None and order['waited'] == pytest.approx(3.1, abs=0.01)


def test_no_delay_fires_on_the_same_tick():
    run = _runner([_cue(trigger='AT_S', s=100.0)])
    assert run.step(100.0, 30.0) is not None


def test_the_clock_keeps_running_after_the_condition_passes():
    """조건이 지나가도 시계는 계속 돈다. `AT_S` 는 s 가 계속 커지지만
    `EXTERNAL` 은 그 틱에만 들어오므로, 붙들어 두지 않으면 지연이 있는 큐는
    영영 안 나간다."""
    clock = Clock()
    run = _runner([_cue(trigger='EXTERNAL', name='MANUAL_1', delay_sec=2.0)], clock)
    assert run.step(10.0, 30.0, None, {'MANUAL_1'}) is None
    clock.tick(2.5)
    assert run.step(11.0, 30.0) is not None, '신호가 지나간 뒤에도 나가야 한다'


# ── 한 틱에 하나, 한 주행에 한 번 ───────────────────────────
def test_a_cue_fires_only_once():
    run = _runner([_cue(trigger='AT_S', s=100.0)])
    assert run.step(100.0, 30.0) is not None
    for _ in range(10):
        assert run.step(150.0, 30.0) is None


def test_one_order_per_tick():
    """받는 쪽이 gRPC 를 부른다. 한 틱에 여럿을 내보내면 그만큼 제어가 밀린다."""
    run = _runner([_cue(trigger='AT_S', s=10.0), _cue(trigger='AT_S', s=10.0)])
    assert run.step(50.0, 30.0)['index'] == 0
    assert run.step(50.0, 30.0)['index'] == 1
    assert run.step(50.0, 30.0) is None


def test_a_same_tick_event_is_not_lost_for_the_second_cue():
    """**머리말의 첫째 항목.** 외부 신호는 그 틱에만 들어온다. 첫 큐를 내보내고
    돌아가면서 둘째 큐의 시계를 안 켜면, 둘째는 영영 안 걸린다.
    """
    run = _runner([_cue(trigger='EXTERNAL', name='POLICE_DISPATCH'),
                   _cue(trigger='EXTERNAL', name='POLICE_DISPATCH', target=1)])
    assert run.step(10.0, 30.0, None, {'POLICE_DISPATCH'})['index'] == 0
    # 신호는 이미 지나갔다. 그래도 둘째가 다음 틱에 나가야 한다.
    second = run.step(11.0, 30.0)
    assert second is not None and second['index'] == 1


def test_the_same_holds_for_a_signal_order():
    run = _runner([_cue(trigger='AFTER_SIGNAL', plan=0),
                   _cue(trigger='AFTER_SIGNAL', plan=0, target=1)])
    assert run.step(10.0, 30.0, _red(0))['index'] == 0
    assert run.step(11.0, 30.0, None)['index'] == 1


# ── 화면에 보일 것 ──────────────────────────────────────────
def test_summary_counts_down_the_remaining_delay():
    clock = Clock()
    run = _runner([_cue(trigger='AT_S', s=100.0, delay_sec=5.0)], clock)
    assert run.summary()[0]['state'] == 'ARMED'
    run.step(100.0, 30.0)
    assert run.summary()[0]['state'] == 'WAITING'
    clock.tick(2.0)
    assert run.summary()[0]['remain'] == pytest.approx(3.0, abs=0.01)
    clock.tick(4.0)
    run.step(120.0, 30.0)
    assert run.summary()[0]['state'] == 'FIRED'
    assert run.summary()[0]['remain'] is None


def test_active_is_the_cue_whose_clock_is_running():
    run = _runner([_cue(trigger='AT_S', s=100.0, delay_sec=5.0)])
    assert run.active is None
    run.step(100.0, 30.0)
    assert run.active == 0


# ── 설정 ───────────────────────────────────────────────────
def test_unknown_trigger_and_action_are_rejected():
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize_cue({'target': 0, 'trigger': 'WHENEVER'})
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize_cue({'target': 0, 'action': 'HONK'})


def test_a_cue_needs_a_target():
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize_cue({'trigger': 'AFTER_STOP'})


def test_at_s_needs_a_point():
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize_cue({'target': 0, 'trigger': 'AT_S'})


def test_after_signal_needs_a_plan_number():
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize_cue({'target': 0, 'trigger': 'AFTER_SIGNAL'})


def test_external_needs_a_known_name():
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize_cue({'target': 0, 'trigger': 'EXTERNAL', 'name': 'NOPE'})


def test_speed_action_needs_a_speed():
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize_cue({'target': 0, 'trigger': 'AFTER_STOP',
                              'action': 'SPEED'})


def test_fields_of_other_triggers_are_cleared():
    """조건을 바꿔 가며 고르는 동안 남은 값이 실려 나가면, 저장된 큐만 보고는
    무엇으로 발동하는지 읽을 수 없다."""
    cue = cfgmod.normalize_cue({'target': 0, 'trigger': 'AT_S', 's': 50,
                                'plan': 3, 'name': 'POLICE_DISPATCH'})
    assert cue['s'] == 50.0
    assert cue['plan'] is None and cue['name'] is None


def test_a_cue_survives_a_save_and_load():
    cfg = cfgmod.new_config()
    cfg['npcs'] = [cfgmod.normalize_npc({'kind': 'WAITING', 'start': [0, 0],
                                         'goal': [100, 0]})]
    cfg['cues'] = [_cue(trigger='AT_S', s=42.0, delay_sec=1.5)]
    again = cfgmod.normalize(cfg)['cues'][0]
    assert again['s'] == 42.0 and again['delay_sec'] == 1.5


# ── 가리키는 대상이 있는가 ──────────────────────────────────
def _npcs(*kinds):
    out = []
    for i, kind in enumerate(kinds):
        raw = {'kind': kind, 'start': [i * 10.0, 0.0]}
        if kind != 'STOPPED':
            raw['goal'] = [i * 10.0 + 100.0, 0.0]
        out.append(cfgmod.normalize_npc(raw))
    return out


def test_a_cue_pointing_at_a_missing_npc_is_rejected():
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.check_cue(_cue(target=3), _npcs('WAITING'), [])


def test_go_needs_a_car_with_a_goal():
    """정지 차량에는 보낼 곳이 없다. 걸어 두면 주행 중에 조용히 아무 일도 안 한다."""
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.check_cue(_cue(target=0, action='GO'), _npcs('STOPPED'), [])
    cfgmod.check_cue(_cue(target=0, action='STOP'), _npcs('STOPPED'), [])


def test_after_signal_needs_the_plan_to_exist():
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.check_cue(_cue(trigger='AFTER_SIGNAL', plan=0),
                         _npcs('WAITING'), [])


def test_normalize_checks_the_whole_config():
    cfg = cfgmod.new_config()
    cfg['npcs'] = _npcs('WAITING')
    cfg['cues'] = [_cue(target=1)]
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize(cfg)


# ── 대기 차량 ───────────────────────────────────────────────
def test_a_waiting_npc_keeps_its_goal():
    npc = cfgmod.normalize_npc({'kind': 'WAITING', 'start': [0, 0],
                                'goal': [100, 0], 'speed_kmh': 30})
    assert npc['goal'] == [100.0, 0.0] and npc['speed_kmh'] == 30.0


def _spawned(kind='WAITING', goal=(100.0, 0.0), speed=None):
    sim = FakeSim()
    npcs = NpcTraffic(sim, log=lambda *a: None)
    spec = {'kind': kind, 'start': [0.0, 0.0], 'goal': list(goal),
            'on_arrival': 'STOP', 'heading': 0.0, 'speed_kmh': speed}
    npcs.spawn([spec])
    return sim, npcs


def _methods(sim):
    return [m.rsplit('/', 1)[-1] for m, _ in sim.calls]


def _ai_calls(sim):
    """`SetAI` 에 실려 나간 enable 값들.

    **호출 여부로는 못 가린다.** `world.activate` 가 스폰 직후 늘 `SetAI(False)`
    를 한 번 보내므로, 이름만 세면 대기 차량도 "AI 를 켰다" 로 읽힌다.
    """
    return [bool(body.get('enable')) for method, body in sim.calls
            if method.endswith('SetAI')]


def test_a_waiting_car_does_not_start_at_spawn():
    sim, npcs = _spawned()
    assert True not in _ai_calls(sim), '대기 차량이 바로 출발했다'
    assert npcs.cars[0]['started'] is False


def test_a_driving_car_still_starts_at_spawn():
    sim, npcs = _spawned(kind='DRIVING')
    assert True in _ai_calls(sim)
    assert npcs.cars[0]['started'] is True


def test_go_starts_the_waiting_car():
    sim, npcs = _spawned()
    sim.calls.clear()
    assert npcs.go(vehicle_id(0)) is True
    assert _ai_calls(sim) == [True]
    assert npcs.cars[0]['started'] is True


def test_go_does_nothing_to_a_car_already_driving():
    sim, npcs = _spawned(kind='DRIVING')
    assert npcs.go(vehicle_id(0)) is False


def test_go_does_nothing_for_a_car_that_never_spawned():
    """스폰 지점이 막히면 시뮬레이터가 성공을 돌려주고도 차를 안 만든다.
    그 차를 기다리던 큐는 여기로 온다 — 예외로 주행을 끊지 않는다."""
    _, npcs = _spawned()
    assert npcs.go(ID_PREFIX + '9') is False


def test_go_sets_the_speed_before_the_route():
    """AI 를 켠 뒤에 걸면 그 사이에 차가 제 속도로 출발했다가 감속하는 구간이
    기록 첫머리에 남는다. 스폰과 같은 순서여야 한다."""
    sim, npcs = _spawned(speed=30.0)
    sim.calls.clear()
    npcs.go(vehicle_id(0))
    names = _methods(sim)
    assert names.index('SetVehicleDynamicsSpeedLimit') < names.index('SetAI')


def test_a_waiting_car_is_not_counted_as_arrived_before_it_starts():
    """**머리말의 셋째 항목.** 출발점이 도착점에서 8 m 안이면 출발도 전에
    "도착" 이 나서 그 차가 영영 안 움직인다."""
    sim, npcs = _spawned(goal=(3.0, 0.0))
    sim.at(vehicle_id(0), 0.0, 0.0, 0.0)
    assert npcs.step(sim.states()) == []
    assert npcs.cars[0]['done'] is False


def test_it_is_watched_once_it_starts():
    sim, npcs = _spawned(goal=(3.0, 0.0))
    npcs.go(vehicle_id(0))
    sim.at(vehicle_id(0), 0.0, 0.0, 0.0)
    assert len(npcs.step(sim.states())) == 1


def test_halt_parks_the_car():
    sim, npcs = _spawned(kind='DRIVING')
    sim.calls.clear()
    assert npcs.halt(vehicle_id(0)) is True
    assert _ai_calls(sim) == [False] and 'SetVehicleGear' in _methods(sim)
    assert npcs.cars[0]['done'] is True


def test_set_speed_changes_the_cap():
    sim, npcs = _spawned(kind='DRIVING')
    assert npcs.set_speed(vehicle_id(0), 20.0) is True
    assert npcs.cars[0]['speed_kmh'] == 20.0


def test_remove_destroys_the_car_once():
    sim, npcs = _spawned(kind='DRIVING')
    assert npcs.remove(vehicle_id(0)) is True
    assert npcs.remove(vehicle_id(0)) is False, '두 번 지우면 안 된다'


# ── 관리 페이지 — 가리키던 것이 사라질 때 ──────────────────
#
# 번호는 목록의 자리이고 스폰 id 도 그 자리에서 나온다 (`npc.vehicle_id`).
# 앞의 차가 빠지면 **뒤의 큐가 전부 한 칸씩 어긋나 옆 차를 몬다.**
def _app_with(kinds, cues):
    from eagleeye_scenario.runtime.app import ScenarioApp
    app = ScenarioApp()
    # 지도를 타지 않고 곧장 앉힌다 — `add_npc` 는 도로에 스냅하느라 MGeo 를
    # 읽는데, 여기서 보려는 것은 번호가 어떻게 밀리는가 하나다.
    app.config['npcs'] = _npcs(*kinds)
    app.config['cues'] = cues
    return app


def test_removing_an_npc_shifts_the_cues_behind_it():
    app = _app_with(('WAITING', 'WAITING', 'WAITING'),
                    [_cue(target=2, trigger='AT_S', s=10.0)])
    app.remove_npc(0)
    assert app.config['cues'][0]['target'] == 1, '큐가 옆 차를 몬다'


def test_removing_an_npc_drops_the_cues_that_drove_it():
    app = _app_with(('WAITING', 'WAITING'),
                    [_cue(target=0, trigger='AT_S', s=10.0),
                     _cue(target=1, trigger='AT_S', s=20.0)])
    app.remove_npc(0)
    assert len(app.config['cues']) == 1
    assert app.config['cues'][0]['target'] == 0


def test_clearing_the_npcs_clears_the_cues():
    app = _app_with(('WAITING',), [_cue(target=0, trigger='AT_S', s=10.0)])
    app.clear_npcs()
    assert app.config['cues'] == []


def test_a_cue_view_says_when_its_car_is_gone():
    """대상이 사라진 큐는 **지우지 않고 그렇다고 적는다** — 화면이 그린다."""
    app = _app_with(('WAITING',), [])
    app.config['cues'] = [_cue(target=5, trigger='AT_S', s=10.0)]
    assert app.cue_view()[0]['target_missing'] is True


# ── 실행기 연결 ─────────────────────────────────────────────
class _FakeRecorder:
    ok = False

    def __init__(self):
        self.events = []

    def event(self, t, kind, **fields):
        self.events.append((kind, fields))


def _runner_with_npcs(npcs):
    from eagleeye_scenario.runtime.runner import ScenarioRunner
    run = ScenarioRunner(sim=object(), rate_hz=30.0, log=lambda *_: None,
                         suspect_transport='grpc')
    run.recorder = _FakeRecorder()
    run.npcs = npcs
    return run


def test_the_runner_starts_the_car_and_records_it():
    _, npcs = _spawned()
    run = _runner_with_npcs(npcs)
    order = _runner([_cue(trigger='AT_S', s=10.0)]).step(10.0, 30.0)
    run._run_cue(1.5, order)

    assert npcs.cars[0]['started'] is True
    kind, fields = run.recorder.events[0]
    assert kind == 'CUE'
    assert fields['action'] == 'GO' and fields['ok'] is True
    assert fields['target'] == vehicle_id(0)


def test_the_runner_records_a_cue_that_did_nothing():
    """**조용히 넘기지 않는다.** 안 먹은 명령이 성공으로 적히면 장면이 안 나온
    까닭을 기록에서 찾을 수 없다."""
    _, npcs = _spawned(kind='DRIVING')          # 이미 달리고 있다
    run = _runner_with_npcs(npcs)
    order = _runner([_cue(trigger='AT_S', s=10.0)]).step(10.0, 30.0)
    run._run_cue(1.5, order)
    assert run.recorder.events[0][1]['ok'] is False


def test_the_runner_survives_having_no_npcs():
    run = _runner_with_npcs(None)
    order = _runner([_cue(trigger='AT_S', s=10.0)]).step(10.0, 30.0)
    run._run_cue(1.5, order)                    # 예외가 나면 주행이 끊긴다
    assert run.recorder.events[0][1]['ok'] is False


def test_fire_external_refuses_a_name_it_does_not_know():
    run = _runner_with_npcs(None)
    with pytest.raises(cfgmod.ConfigError):
        run.fire_external('NOPE')


def test_fire_external_drops_the_signal_when_nothing_is_running():
    """쌓아 두면 다음 시나리오가 시작하자마자 지난번 버튼이 발동한다."""
    run = _runner_with_npcs(None)
    assert run.fire_external('POLICE_DISPATCH') is False
    assert run._drain_external() == set()
