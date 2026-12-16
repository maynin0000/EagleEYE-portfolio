# -*- coding: utf-8 -*-
"""NPC 교통 — 설정 정규화와 도착 감시. 시뮬레이터가 필요 없다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_npc.py -v
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.runtime import config as cfgmod  # noqa: E402
from eagleeye_scenario.runtime.npc import (ARRIVAL_RADIUS, ID_PREFIX,  # noqa: E402
                                           NpcTraffic)
from eagleeye_scenario.sim import world as W  # noqa: E402
from eagleeye_scenario.sim.client import SimError  # noqa: E402


# ── 설정 ───────────────────────────────────────────────────
def test_stopped_npc_needs_only_a_position():
    npc = cfgmod.normalize_npc({'kind': 'STOPPED', 'start': [10, 20]})
    assert npc['start'] == [10.0, 20.0]
    assert npc['goal'] is None


def test_driving_npc_keeps_its_goal():
    npc = cfgmod.normalize_npc({'kind': 'DRIVING', 'start': [0, 0],
                                'goal': [100, 5], 'on_arrival': 'DESTROY'})
    assert npc['goal'] == [100.0, 5.0]
    assert npc['on_arrival'] == 'DESTROY'


def test_goal_is_dropped_for_a_stopped_npc():
    """정지 차량에 도착점이 남아 있으면 주행 차량처럼 움직인다."""
    npc = cfgmod.normalize_npc({'kind': 'STOPPED', 'start': [0, 0],
                                'goal': [100, 5]})
    assert npc['goal'] is None


def test_unknown_kind_is_rejected():
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize_npc({'kind': 'FLYING', 'start': [0, 0]})


def test_unknown_arrival_action_is_rejected():
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize_npc({'kind': 'DRIVING', 'start': [0, 0],
                              'goal': [1, 1], 'on_arrival': 'EXPLODE'})


def test_a_driving_npc_keeps_its_vias():
    """사람이 찍은 경유점이다. 이것으로 밟을 링크가 정해진다."""
    npc = cfgmod.normalize_npc({'kind': 'DRIVING', 'start': [0, 0],
                                'goal': [100, 5], 'vias': [[30, 1], [60, 2]]})
    assert npc['vias'] == [[30.0, 1.0], [60.0, 2.0]]


def test_a_stopped_npc_drops_its_vias():
    """갈 데가 없는 차가 길을 들고 있으면, 설정만 보고는 움직이는지 알 수 없다."""
    npc = cfgmod.normalize_npc({'kind': 'STOPPED', 'start': [0, 0],
                                'vias': [[30, 1]]})
    assert npc['vias'] == []


def test_the_vias_survive_a_save_and_load():
    """좌표만 남으면 된다 — 링크열은 불러올 때 다시 짚는다
    (`runtime/app._reroute_npcs`)."""
    npc = cfgmod.normalize_npc({'kind': 'WAITING', 'start': [0, 0],
                                'goal': [100, 0], 'vias': [[50, 0]]})
    again = cfgmod.normalize({'npcs': [npc]})['npcs'][0]
    assert again['vias'] == [[50.0, 0.0]]


def test_npcs_survive_a_save_and_load(tmp_path):
    cfg = cfgmod.new_config()
    cfg['npcs'] = [cfgmod.normalize_npc({'kind': 'DRIVING', 'start': [1, 2],
                                         'goal': [3, 4], 'on_arrival': 'DESTROY'})]
    again = cfgmod.normalize(cfg)
    assert again['npcs'][0]['goal'] == [3.0, 4.0]
    assert again['npcs'][0]['on_arrival'] == 'DESTROY'


# ── 속도 ───────────────────────────────────────────────────
def test_a_hand_placed_npc_keeps_its_speed():
    npc = cfgmod.normalize_npc({'kind': 'DRIVING', 'start': [0, 0],
                                'goal': [100, 0], 'speed_kmh': 60})
    assert npc['speed_kmh'] == 60.0


def test_an_unchosen_speed_stays_empty():
    """빈 칸이 "안 골랐다" 다. 기본값을 채워 넣으면 내장 AI 에 맡긴 run 과
    30 km/h 를 건 run 이 설정에서 구분되지 않는다."""
    npc = cfgmod.normalize_npc({'kind': 'DRIVING', 'start': [0, 0],
                                'goal': [100, 0]})
    assert npc['speed_kmh'] is None


def test_a_stopped_npc_drops_the_speed():
    """정지 차량은 내장 AI 를 켜지 않는다. 속도가 남아 있으면 설정만 보고
    "이 차는 40 으로 달린다" 고 읽게 된다."""
    npc = cfgmod.normalize_npc({'kind': 'STOPPED', 'start': [0, 0],
                                'speed_kmh': 40})
    assert npc['speed_kmh'] is None


def test_a_speed_outside_the_range_is_rejected():
    for bad in (0, 200):
        with pytest.raises(cfgmod.ConfigError):
            cfgmod.normalize_npc({'kind': 'DRIVING', 'start': [0, 0],
                                  'goal': [100, 0], 'speed_kmh': bad})


def test_the_speed_survives_a_save_and_load():
    npc = cfgmod.normalize_npc({'kind': 'DRIVING', 'start': [0, 0],
                                'goal': [100, 0], 'speed_kmh': 55})
    again = cfgmod.normalize({'npcs': [npc]})['npcs'][0]
    assert again['speed_kmh'] == 55.0


# ── 도착 감시 ───────────────────────────────────────────────
class FakeSim:
    """states 를 우리가 정하는 가짜 시뮬레이터. 호출을 기록한다."""

    def __init__(self):
        self.calls = []
        self._states = {}

    def actor(self, vid):
        return {'id': {'value': str(vid)}}

    def states(self, timeout=None):
        return self._states

    def call(self, method, payload=None, timeout=None):
        self.calls.append((method, payload))
        return {}

    def soft(self, method, payload=None, timeout=None):
        self.calls.append((method, payload))
        return {}

    def at(self, vid, x, y, kmh=0.0):
        self._states[vid] = {
            'actor_info': {'id': {'value': vid},
                           'object_type': 'OBJECT_TYPE_VEHICLE'},
            'transform': {'location': {'x': x, 'y': y, 'z': 0.0},
                          'rotation': {'x': 0, 'y': 0, 'z': 0}},
            'velocity': {'x': kmh, 'y': 0.0, 'z': 0.0},
        }


def traffic(goal=(100.0, 0.0), action='STOP'):
    sim = FakeSim()
    npcs = NpcTraffic(sim, log=lambda *a: None)
    # `started` 는 **출발했는가** 다. 대기 차량(`WAITING`)만 False 로 뜨고,
    # 도착 감시는 그 칸을 보고 건너뛴다 (`runtime/npc.py`, S15P21A205-227).
    npcs.cars = [{'id': ID_PREFIX + '1', 'kind': 'DRIVING', 'goal': list(goal),
                  'on_arrival': action, 'done': False, 'started': True,
                  'near': float('inf')}]
    return sim, npcs


def test_nothing_happens_while_far_away():
    sim, npcs = traffic()
    sim.at(ID_PREFIX + '1', 0.0, 0.0, 30.0)
    assert npcs.step(sim.states()) == []
    assert npcs.cars[0]['done'] is False


def test_arrival_fires_once_inside_the_radius():
    sim, npcs = traffic()
    sim.at(ID_PREFIX + '1', 100.0 - ARRIVAL_RADIUS + 1.0, 0.0, 12.0)
    events = npcs.step(sim.states())
    assert len(events) == 1 and events[0]['action'] == 'STOP'
    # 두 번째 틱에서는 다시 발동하지 않는다
    assert npcs.step(sim.states()) == []


def test_overshooting_still_counts_as_arrival():
    """목적지를 살짝 비껴 지나가면 반경 안에 안 들어온다. 그래도 세워야 한다."""
    sim, npcs = traffic()
    sim.at(ID_PREFIX + '1', 88.0, 0.0, 30.0)     # 12 m — 반경 밖, 접근 기록됨
    assert npcs.step(sim.states()) == []
    sim.at(ID_PREFIX + '1', 130.0, 0.0, 30.0)    # 지나쳐 멀어진다
    assert len(npcs.step(sim.states())) == 1


def test_a_car_that_never_came_close_is_not_arrived():
    """멀리서 스쳐 지나간 것을 도착으로 보면 안 된다."""
    sim, npcs = traffic()
    sim.at(ID_PREFIX + '1', 0.0, 500.0, 30.0)
    assert npcs.step(sim.states()) == []
    sim.at(ID_PREFIX + '1', 0.0, 900.0, 30.0)
    assert npcs.step(sim.states()) == []


def test_stop_action_disables_ai_and_parks():
    sim, npcs = traffic(action='STOP')
    sim.at(ID_PREFIX + '1', 100.0, 0.0, 10.0)
    npcs.step(sim.states())
    methods = [m for m, _ in sim.calls]
    assert any('SetAI' in m for m in methods)
    assert any('SetVehicleGear' in m for m in methods)
    assert not any('DestroyActor' in m for m in methods)


def test_destroy_action_removes_the_car():
    sim, npcs = traffic(action='DESTROY')
    sim.at(ID_PREFIX + '1', 100.0, 0.0, 10.0)
    npcs.step(sim.states())
    assert any('DestroyActor' in m for m, _ in sim.calls)


def test_a_vanished_car_stops_being_watched():
    sim, npcs = traffic()
    assert npcs.step({}) == []
    assert npcs.cars[0]['done'] is True


def test_cleanup_destroys_everything_once():
    sim, npcs = traffic()
    npcs.cleanup()
    assert sum(1 for m, _ in sim.calls if 'DestroyActor' in m) == 1
    npcs.cleanup()                              # 두 번 불려도 안전하다
    assert sum(1 for m, _ in sim.calls if 'DestroyActor' in m) == 1


def test_npc_ids_never_collide_with_patrol_or_suspect():
    """PATROL 은 0 · SUSPECT 는 1 이다. 겹치면 제어가 엉뚱한 차로 나간다."""
    sim = FakeSim()
    npcs = NpcTraffic(sim, log=lambda *a: None)
    ids = ['%s%d' % (ID_PREFIX, i + 1) for i in range(5)]
    assert not ({'0', '1'} & set(ids))
    assert all(i.startswith('npc_') for i in ids)


# ── 경로와 속도 지정 (대량 수집) ────────────────────────────
#
# `SetVehicleRoute` 는 아직 실측되지 않았다. 여기서 고정하는 것은 **먹지 않았을
# 때 목적지 방식으로 되돌아간다**는 것이다 — 그것이 안 되면 NPC 가 아예 안
# 움직인다. 속도 쪽은 단위(m/s)가 실측됐고 아래에서 그것을 고정한다.
class RouteSim(FakeSim):
    """어느 RPC 를 거절할지 정할 수 있는 가짜 시뮬레이터."""

    def __init__(self, refuse=()):
        FakeSim.__init__(self)
        self.refuse = set(refuse)

    def soft(self, method, payload=None, timeout=None):
        self.calls.append((method, payload))
        return None if method.rsplit('/', 1)[-1] in self.refuse else {}


def batch_spec(**kw):
    """`runtime/traffic.py` 가 내놓는 모양."""
    spec = {'kind': 'DRIVING', 'start': [0.0, 0.0], 'heading': 90.0,
            'link': 'L1', 'goal': [500.0, 0.0],
            'route_links': ['L1', 'L2', 'L3'], 'speed_kmh': 42.0,
            'on_arrival': 'DESTROY', 'slot': 'AHEAD_1'}
    spec.update(kw)
    return spec


def spawn_one(sim, spec):
    npcs = NpcTraffic(sim, log=lambda *a: None)
    npcs.spawn([spec])
    return npcs


def sent(sim, name):
    return [p for m, p in sim.calls if m.rsplit('/', 1)[-1] == name]


def test_a_batch_npc_gets_its_links_and_speed():
    sim = RouteSim()
    spawn_one(sim, batch_spec())
    route = sent(sim, 'SetVehicleRoute')
    # **`LinkInfo` 메시지 목록이다.** 문자열 목록으로 보내면 시뮬레이터에 닿기도
    # 전에 직렬화에서 깨지고 `soft` 가 그 예외를 삼킨다 — 2026-09-25 까지 이
    # RPC 가 한 번도 안 나간 까닭이다 (`sim/world.py:set_route`). 모양 자체는
    # 디스크립터와 대조한다 (`test/test_npc_route.py`).
    assert route and route[0]['links'] == [{'id': {'value': 'L1'}},
                                           {'id': {'value': 'L2'}},
                                           {'id': {'value': 'L3'}}]
    limit = sent(sim, 'SetVehicleDynamicsSpeedLimit')
    # 설정은 km/h, RPC 는 m/s 다 (`sim/world.py:set_speed_limit` — 2026-09-24 실측)
    assert limit and limit[0]['speed_limit'] == pytest.approx(42.0 / 3.6)
    assert limit[0]['speed_limiter'] is True


def test_the_speed_is_set_before_the_ai_starts():
    """AI 를 켠 뒤에 걸면 그 사이에 차가 제 속도로 출발했다가 감속하는 구간이
    기록 첫머리에 남는다."""
    sim = RouteSim()
    spawn_one(sim, batch_spec())
    names = [m.rsplit('/', 1)[-1] for m, _ in sim.calls]
    # activate() 가 SetAI(false) 를 먼저 부르므로 **마지막** SetAI 를 본다
    assert (names.index('SetVehicleDynamicsSpeedLimit')
            < len(names) - 1 - names[::-1].index('SetAI'))


def test_it_falls_back_to_a_destination_when_routing_is_refused():
    """시뮬레이터가 그 길을 따라가는지는 아직 실측 전이다 (`--route` 로 본다).
    거부되면 지금까지처럼 목적지만 주고 몬다."""
    sim = RouteSim(refuse={'SetVehicleRoute'})
    npcs = spawn_one(sim, batch_spec())
    assert sent(sim, 'SetVehicleDestination')
    assert npcs.cars[0]['routed'] is False


def test_routing_replaces_the_destination_when_it_works():
    sim = RouteSim()
    npcs = spawn_one(sim, batch_spec())
    assert not sent(sim, 'SetVehicleDestination')
    assert npcs.cars[0]['routed'] is True


def test_a_hand_placed_npc_is_driven_the_old_way():
    """길을 못 찾아 링크가 비어 있는 NPC 다 (`runtime/app._route_npc` 의 경고).
    목적지만 받고, 그 차는 run 마다 다른 길로 갈 수 있다."""
    sim = RouteSim()
    spawn_one(sim, batch_spec(route_links=None, speed_kmh=None))
    assert sent(sim, 'SetVehicleDestination')
    assert not sent(sim, 'SetVehicleDynamicsSpeedLimit')


def test_a_hand_placed_speed_still_reaches_the_simulator():
    """관리 페이지에서 고른 속도다. 밟을 링크는 없어도 속도는 걸려야 한다 —
    사람은 도착점 하나만 찍으므로 경로가 없을 뿐이다."""
    sim = RouteSim()
    npcs = spawn_one(sim, batch_spec(route_links=None, slot=None, speed_kmh=60.0))
    assert sent(sim, 'SetVehicleDestination')
    limit = sent(sim, 'SetVehicleDynamicsSpeedLimit')
    assert limit and limit[0]['speed_limit'] == pytest.approx(60.0 / 3.6)
    # 기록에는 사람이 고른 km/h 가 그대로 남아야 한다 — m/s 가 새면 `meta.json`
    # 의 speed_kmh 를 읽는 쪽이 전부 3.6배 틀린 속도를 본다.
    assert npcs.cars[0]['speed_kmh'] == 60.0


def test_the_speed_goes_out_in_metres_per_second():
    """**이 변환이 이 기능의 전부다.** 전에는 km/h 를 그대로 보내 40 이 144 km/h
    가 됐고, 제한이 안 걸린 채로 `speed_limited: true` 만 기록에 남았다
    (2026-09-24 실측 — `test/probe_npc.py --cruise`)."""
    sim = RouteSim()
    spawn_one(sim, batch_spec(speed_kmh=36.0))
    limit = sent(sim, 'SetVehicleDynamicsSpeedLimit')
    assert limit and limit[0]['speed_limit'] == pytest.approx(10.0)


def test_clearing_the_speed_resets_instead_of_sending_zero():
    """해제는 `reset` 이다. 0 을 보내면 그 차가 못 움직인다."""
    sim = RouteSim()
    W.set_speed_limit(sim, 'npc_1', None)
    limit = sent(sim, 'SetVehicleDynamicsSpeedLimit')
    assert limit and limit[0]['reset'] is True
    assert limit[0]['speed_limiter'] is False


def test_a_stopped_npc_gets_neither():
    sim = RouteSim()
    spawn_one(sim, {'kind': 'STOPPED', 'start': [0.0, 0.0], 'heading': 0.0})
    assert not sent(sim, 'SetVehicleRoute')
    assert not sent(sim, 'SetVehicleDynamicsSpeedLimit')


# ── 기록 ───────────────────────────────────────────────────
def test_the_roster_says_what_actually_took():
    """자리와 속도만 적으면, 속도 지정이 안 먹어 NPC 가 제멋대로 달린 run 과
    먹은 run 이 기록에서 구분되지 않는다."""
    sim = RouteSim(refuse={'SetVehicleDynamicsSpeedLimit'})
    npcs = spawn_one(sim, batch_spec())
    row = npcs.roster()[0]
    assert row['slot'] == 'AHEAD_1'
    assert row['speed_kmh'] == 42.0
    assert row['speed_limited'] is False        # 거절당했다
    assert row['routed'] is True
    assert row['links'] == 3


def test_observed_hands_the_recorder_what_it_needs():
    sim = RouteSim()
    npcs = spawn_one(sim, batch_spec())
    sim.at(ID_PREFIX + '1', 12.0, 3.5, 40.0)
    rows = npcs.observed(sim.states())
    assert len(rows) == 1
    assert rows[0]['id'] == ID_PREFIX + '1'
    assert rows[0]['slot'] == 'AHEAD_1'
    assert rows[0]['kmh'] == 40.0
    assert rows[0]['state'] is sim.states()[ID_PREFIX + '1']


def test_a_vanished_npc_leaves_no_row():
    """`DESTROY` 로 지워진 NPC 에 빈 상태를 넣으면 좌표 0,0 짜리 행이 쌓여
    "원점에 차가 있었다" 가 된다."""
    sim = RouteSim()
    npcs = spawn_one(sim, batch_spec())
    assert npcs.observed({}) == []


# ── 겉모습 — 차종과 색 ──────────────────────────────────────
#
# 관리 페이지에서 NPC 마다 고른다 (S15P21A205-133). 여기서 고정하는 것은 세 가지다.
#
#     고른 것이 그대로 `SpawnVehicle` 에 실린다
#     고르지 않은 것은 지금까지와 같은 차로 뜬다 (옛 설정 파일이 그렇다)
#     고른 차종이 거부되면 기본 차종으로 되받고, 그 사실이 기록에 남는다
class RefusingSim(RouteSim):
    """특정 차종의 `SpawnVehicle` 만 거절하는 가짜 시뮬레이터.

    미검증 차종이 `NOT_FOUND_OPTION_NAME` 으로 거부되는 경우다
    (`config.NPC_MODELS` 의 `verified`).
    """

    def __init__(self, bad_model):
        RouteSim.__init__(self)
        self.bad_model = bad_model

    def call(self, method, payload=None, timeout=None):
        self.calls.append((method, payload))
        if (method.endswith('SpawnVehicle')
                and (payload or {}).get('spawn_info', {}).get('model_name')
                == self.bad_model):
            raise SimError('NOT_FOUND_OPTION_NAME')
        return {}


def spawned(sim):
    return sent(sim, 'SpawnVehicle')[0]['spawn_info']


def test_the_chosen_model_and_colour_go_out_with_the_spawn():
    sim = RouteSim()
    spawn_one(sim, batch_spec(model='2017_Kia_Sorento', color='WHITE'))
    info = spawned(sim)
    assert info['model_name'] == '2017_Kia_Sorento'
    assert info['color'] == cfgmod.npc_color_rgba('WHITE')


def test_an_npc_without_a_choice_stays_the_old_car():
    """옛 설정 파일에는 이 두 칸이 없다. 그때도 지금까지와 같은 차여야 한다."""
    sim = RouteSim()
    spawn_one(sim, batch_spec())
    info = spawned(sim)
    assert info['model_name'] == cfgmod.NPC_MODEL_DEFAULT
    assert info['color'] == cfgmod.npc_color_rgba(cfgmod.NPC_COLOR_DEFAULT)


def test_a_refused_model_falls_back_to_the_default_one():
    """자리가 비는 것보다 낫다 — 걸어 둔 대수만큼 차가 서야 한다."""
    sim = RefusingSim('2016_Hyundai_Ioniq')
    npcs = spawn_one(sim, batch_spec(model='2016_Hyundai_Ioniq', color='BLACK'))
    models = [p['spawn_info']['model_name'] for p in sent(sim, 'SpawnVehicle')]
    assert models == ['2016_Hyundai_Ioniq', cfgmod.NPC_MODEL_DEFAULT]
    assert len(npcs.cars) == 1
    # 색은 되받아도 고른 그대로다 — 거부된 것은 차종이다
    assert sent(sim, 'SpawnVehicle')[-1]['spawn_info']['color'] == \
        cfgmod.npc_color_rgba('BLACK')


def test_the_fallback_is_written_down():
    """고른 차와 다른 차가 선 run 은 기록만 보고 가려낼 수 있어야 한다."""
    sim = RefusingSim('2016_Hyundai_Ioniq')
    npcs = spawn_one(sim, batch_spec(model='2016_Hyundai_Ioniq'))
    row = npcs.roster()[0]
    assert row['model'] == cfgmod.NPC_MODEL_DEFAULT
    assert row['model_fallback'] is True


def test_a_refused_default_model_is_not_retried():
    """기본 차종까지 거부되면 시뮬레이터 쪽 문제다. 두 번 부딪히지 않는다."""
    sim = RefusingSim(cfgmod.NPC_MODEL_DEFAULT)
    npcs = spawn_one(sim, batch_spec())
    assert len(sent(sim, 'SpawnVehicle')) == 1
    assert npcs.cars == []                      # 한 대가 빠져도 나머지는 계속한다


def test_the_roster_carries_the_looks():
    sim = RouteSim()
    npcs = spawn_one(sim, batch_spec(model='2017_Kia_Sorento', color='GREEN'))
    row = npcs.roster()[0]
    assert row['model'] == '2017_Kia_Sorento'
    assert row['color'] == 'GREEN'
    assert row['model_fallback'] is False


# ── 설정 ───────────────────────────────────────────────────
def test_the_looks_survive_a_save_and_load():
    npc = cfgmod.normalize_npc({'kind': 'STOPPED', 'start': [0, 0],
                                'model': '2016_Hyundai_Ioniq', 'color': 'BLACK'})
    again = cfgmod.normalize({'npcs': [npc]})['npcs'][0]
    assert again['model'] == '2016_Hyundai_Ioniq'
    assert again['color'] == 'BLACK'


def test_an_unchosen_look_stays_empty():
    """기본값 이름을 박아 넣으면 저장된 설정이 그 이름에 묶인다."""
    npc = cfgmod.normalize_npc({'kind': 'STOPPED', 'start': [0, 0]})
    assert npc['model'] is None and npc['color'] is None


def test_an_unknown_model_or_colour_is_rejected():
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize_npc({'kind': 'STOPPED', 'start': [0, 0],
                              'model': '1998_Daewoo_Tico'})
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize_npc({'kind': 'STOPPED', 'start': [0, 0],
                              'color': 'PUCE'})


def test_every_palette_colour_is_a_real_rgb():
    for key, spec in cfgmod.NPC_COLORS.items():
        rgb = spec['rgb']
        assert len(rgb) == 3, key
        assert all(0 <= v <= 255 for v in rgb), key
        assert cfgmod.npc_color_hex(key).startswith('#')


def test_the_default_npc_model_is_in_the_table():
    assert cfgmod.NPC_MODEL_DEFAULT in cfgmod.NPC_MODELS
    assert cfgmod.NPC_COLOR_DEFAULT in cfgmod.NPC_COLORS
    # 기본 차종은 지금까지 스폰에 쓰이던 것이어야 한다 (`sim/world.py`).
    assert cfgmod.NPC_MODEL_DEFAULT == W.SUSPECT_MODEL


# ── 표가 시뮬레이터 목록 그대로인가 (S15P21A205-243) ────────
#
# 키는 `SpawnVehicle` 에 그대로 실리는 option name 이다. 한 글자만 어긋나도
# `NOT_FOUND_OPTION_NAME` 으로 거부되고 기본 차종이 대신 뜨는데, 시나리오는
# 멈추지 않으므로 **그 run 이 끝나고 나서야** 알게 된다. 그래서 철자를 눈이
# 아니라 테스트로 지킨다. 목록은 시뮬레이터 NPC 추가 화면이다 (2026-09-24).
SIM_NPC_LIST = (
    # Sedan
    '2016_Hyundai_Genesis_DH',
    '2016_Hyundai_Ioniq',
    '2019_Toyota_Prius',
    '2019_hyundai_genesis_g90',
    '2020_Kia_Stinger',
    '2021_Hyundai_G80',
    # SUV
    '2016_Hyundai_Santafe',
    '2017_Kia_Niro(HEV)',
    '2017_Kia_Sorento',
    '2019_Hyundai_Nexo',
    '2020_volvo_xc90',
    '2021_Hyundai_Genesis_GV80',
    '2021_Volkswagen_Golf_GTI',
)


def test_the_table_holds_the_whole_simulator_list():
    assert set(cfgmod.NPC_MODELS) == set(SIM_NPC_LIST)


def test_no_model_key_has_been_tidied_up():
    """대소문자·괄호·공백을 '고쳐' 두면 거부된다 — g90 · xc90 은 소문자다."""
    for key in cfgmod.NPC_MODELS:
        assert key == key.strip(), key
        assert cfgmod.npc_model_name(key) == key, key


def test_every_model_is_pickable_and_labelled():
    labels = [spec['label'] for spec in cfgmod.NPC_MODELS.values()]
    assert len(set(labels)) == len(labels), '이름표가 겹치면 화면에서 못 고른다'
    # 섞기는 표 전체에서 뽑는다 — 차종을 늘렸는데 대량 수집만 옛 세 종을
    # 돌리면 늘린 뜻이 없다 (`runtime/traffic.py:MIX_MODELS`).
    from eagleeye_scenario.runtime import traffic
    assert set(traffic.MIX_MODELS) == set(cfgmod.NPC_MODELS)
