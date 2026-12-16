# -*- coding: utf-8 -*-
"""동행 차량 — 설정 · 길 짚기 · 스폰 · 주행 한 틱 (`runtime/escorts.py`).

    cd ros2/eagleeye_scenario && python -m pytest test/test_escorts.py -v

MGeo 만 읽는다. 시뮬레이터도 ROS 도 필요 없다 — 참값 AD 는 실제로 돌리고,
gRPC 만 가짜로 받는다. 그래서 **제어 명령이 정말 나가는지**까지 여기서 잡힌다.

지키려는 것 —

  · **multi_ego 로 띄운다.** `multi_ego=false` 로 띄우면 우리 제어가 안 먹고
    시뮬레이터 내장 AI 가 모는 NPC 가 된다. 화면에서는 "차가 제멋대로 간다"
    로만 보인다
  · **스폰이 남의 차를 지우지 않는다.** `spawn_suspect` 는 반경 6 m 를 치우는데
    동행 차량은 정의상 다른 차 옆에 선다 — SUSPECT 를 지우게 된다
  · **자기 자신을 장애물로 보지 않는다.** 안 빼면 제 위치에 차가 있다고 보고
    급제동한다
  · **신호는 차마다 따로 읽는다.** 한 벌을 나눠 쓰면 남의 신호 색을 물려받아
    그 차가 적색을 그냥 지나간다 (`runtime/lights.py`)
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo.graph import LinkGraph, MGeoError      # noqa: E402
from eagleeye_scenario.runtime import config as cfgmod             # noqa: E402
from eagleeye_scenario.runtime.escorts import (ARRIVAL_RADIUS,     # noqa: E402
                                               EscortTraffic, is_escort,
                                               vehicle_id)

# 곧고 긴 차로 하나. 다른 시험과 같은 것을 쓴다 (`test_npc_path.py`).
ONE = 'A219AR140003'


@pytest.fixture(scope='module')
def graph():
    try:
        return LinkGraph()
    except MGeoError as exc:
        pytest.skip('MGeo 데이터를 찾을 수 없다: %s' % exc)


class FakeSim:
    """호출을 기록하는 가짜 시뮬레이터. 스폰하면 그 자리에 차가 생긴다."""

    key = 'eagleeye-scenario'

    def __init__(self, refuse_spawn=(), vanish=()):
        self.calls = []
        self._states = {}
        self.refuse_spawn = set(refuse_spawn)
        # 스폰 응답은 성공인데 차가 안 생기는 경우 (스폰 지점이 막힌 것).
        self.vanish = set(vanish)

    def actor(self, vid):
        return {'id': {'value': str(vid)}, 'object_type': 'OBJECT_TYPE_VEHICLE',
                'client_key': self.key}

    def states(self, timeout=None):
        return self._states

    def call(self, method, payload=None, timeout=None):
        self.calls.append((method, payload))
        name = method.rsplit('/', 1)[-1]
        if name == 'SpawnVehicle':
            vid = payload['spawn_info']['actor_info']['id']['value']
            if vid in self.refuse_spawn:
                from eagleeye_scenario.sim.client import SimError
                raise SimError('거부됨')
            if vid not in self.vanish:
                loc = payload['spawn_info']['transform']['location']
                self.at(vid, loc['x'], loc['y'])
        return {}

    def soft(self, method, payload=None, timeout=None):
        self.calls.append((method, payload))
        return {}

    def at(self, vid, x, y, kmh=0.0, yaw=0.0):
        self._states[vid] = {
            'actor_info': {'id': {'value': vid},
                           'object_type': 'OBJECT_TYPE_VEHICLE'},
            'transform': {'location': {'x': x, 'y': y, 'z': 0.0},
                          'rotation': {'x': 0.0, 'y': 0.0, 'z': yaw}},
            'velocity': {'x': kmh, 'y': 0.0, 'z': 0.0},
        }

    def sent(self, name):
        return [p for m, p in self.calls if m.rsplit('/', 1)[-1] == name]


def spec_on(graph, start_i=1, goal_i=300, **kw):
    """`runtime/app.add_escort` 가 내놓는 모양 — 이미 길이 짚여 있다."""
    points = graph.links[ONE]['points']
    out = {'start': list(points[start_i]), 'goal': list(points[goal_i]),
           'vias': [], 'heading': 0.0, 'link': ONE, 'route_links': [ONE],
           'max_velocity_kmh': 40.0, 'model': None, 'color': None}
    out.update(kw)
    return out


def traffic(graph, specs, **kw):
    sim = FakeSim(**kw)
    escorts = EscortTraffic(sim, graph=graph, rate_hz=30.0, log=lambda *a: None)
    escorts.spawn(specs)
    return sim, escorts


# ── 설정 ───────────────────────────────────────────────────
def test_an_escort_needs_a_goal():
    """갈 데가 없는 동행 차량은 뜻이 없다. 세워 둘 차는 NPC 로 놓는다."""
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize_escort({'start': [0, 0]})


def test_the_speed_is_a_target_not_a_cap():
    """비우면 SUSPECT 목표 속도를 따라간다 — 기본값을 박아 두지 않는다."""
    escort = cfgmod.normalize_escort({'start': [0, 0], 'goal': [10, 0]})
    assert escort['max_velocity_kmh'] is None


def test_more_than_the_cap_is_refused():
    """틱 예산이 정하는 한계다 (`config.MAX_ESCORTS`)."""
    one = {'start': [0, 0], 'goal': [10, 0]}
    cfg = {'escorts': [one] * (cfgmod.MAX_ESCORTS + 1)}
    with pytest.raises(cfgmod.ConfigError):
        cfgmod.normalize(cfg)


def test_escorts_survive_a_save_and_load():
    escort = cfgmod.normalize_escort({'start': [0, 0], 'goal': [100, 0],
                                      'vias': [[50, 0]], 'route_links': ['L1'],
                                      'max_velocity_kmh': 45})
    again = cfgmod.normalize({'escorts': [escort]})['escorts'][0]
    assert again['vias'] == [[50.0, 0.0]]
    assert again['max_velocity_kmh'] == 45.0


def test_the_id_does_not_collide_with_the_others():
    """PATROL(0) · SUSPECT(1) · NPC(`npc_*`) 와 겹치면 큐도 기록도 엉킨다."""
    assert vehicle_id(0) == 'escort_1'
    assert is_escort('escort_1') and not is_escort('npc_1')
    assert not is_escort('1') and not is_escort('0')


# ── 스폰 ───────────────────────────────────────────────────
def test_it_spawns_as_multi_ego(graph):
    """**이 한 줄이 NPC 와 갈리는 곳이다.** false 면 우리 제어가 안 먹는다."""
    sim, escorts = traffic(graph, [spec_on(graph)])
    body = sim.sent('SpawnVehicle')
    assert body and body[0]['multi_ego'] is True
    assert len(escorts.cars) == 1


def test_it_does_not_destroy_its_neighbours(graph):
    """`spawn_suspect` 는 반경 6 m 를 치운다. 그대로 쓰면 **SUSPECT 를 지운다.**"""
    sim = FakeSim()
    sim.at('1', 0.0, 0.0)                       # SUSPECT 가 바로 옆에 있다
    escorts = EscortTraffic(sim, graph=graph, log=lambda *a: None)
    escorts.spawn([spec_on(graph)])
    assert not sim.sent('DestroyActor'), '스폰이 남의 차를 지웠다'
    assert '1' in sim.states()


def test_a_car_that_never_appears_is_not_kept(graph):
    """응답이 성공이어도 차가 없을 수 있다 — 액터 목록으로 확인한다."""
    sim, escorts = traffic(graph, [spec_on(graph)], vanish={'escort_1'})
    assert escorts.cars == []


def test_one_failure_does_not_stop_the_rest(graph):
    sim, escorts = traffic(graph, [spec_on(graph), spec_on(graph, start_i=150)],
                           refuse_spawn={'escort_1'})
    assert [c['id'] for c in escorts.cars] == ['escort_2']


def test_a_car_without_links_is_refused(graph):
    """길이 없으면 몰 수가 없다. NPC 와 다른 점이다 (그쪽은 도착점만으로 간다)."""
    sim, escorts = traffic(graph, [spec_on(graph, route_links=None)])
    assert escorts.cars == []


def test_the_speed_falls_back_to_the_suspect(graph):
    """나란히 달리는 것이 이 차들의 일이다."""
    sim = FakeSim()
    escorts = EscortTraffic(sim, graph=graph, log=lambda *a: None)
    escorts.spawn([spec_on(graph, max_velocity_kmh=None)], default_kmh=33.0)
    assert escorts.cars[0]['kmh'] == 33.0


# ── 주행 ───────────────────────────────────────────────────
def test_one_tick_sends_a_control_command(graph):
    """참값 AD 를 실제로 돌린다. 제어가 안 나가면 차는 서 있기만 한다."""
    sim, escorts = traffic(graph, [spec_on(graph)])
    escorts.step(sim.states())
    control = sim.sent('ControlVehicle')
    assert control, '제어 명령이 한 번도 안 나갔다'
    assert control[-1]['actor_info']['id']['value'] == 'escort_1'
    # 정지 상태에서 목표 속도로 가려면 가속이어야 한다
    assert control[-1]['throttle'] > 0.0


def test_it_does_not_see_itself_as_an_obstacle(graph):
    """제 위치에 차가 있다고 보면 급제동한다 (`runner._objects` 와 같은 규약)."""
    sim, escorts = traffic(graph, [spec_on(graph)])
    seen = escorts._objects(sim.states(), 'escort_1')
    assert all(o.name != 'escort_1' for o in seen)


def test_it_does_see_the_suspect(graph):
    """앞차로 보고 서야 나란히 달리고 신호에서 같이 선다."""
    sim, escorts = traffic(graph, [spec_on(graph)])
    sim.at('1', 999.0, 999.0)
    seen = escorts._objects(sim.states(), 'escort_1')
    assert any(o.name == '1' for o in seen)


def test_each_car_reads_its_own_light(graph):
    """한 벌을 나눠 쓰면 **남의 신호 색을 물려받는다** (`runtime/lights.py`)."""
    sim, escorts = traffic(graph, [spec_on(graph), spec_on(graph, start_i=150)])
    assert len(escorts.cars) == 2
    assert escorts.cars[0]['lights'] is not escorts.cars[1]['lights']


def test_arrival_stops_the_car_where_it_is(graph):
    """도착하면 그 자리에 선다. **지우지 않는다** — 시연 중에 장면이 빈다."""
    sim, escorts = traffic(graph, [spec_on(graph)])
    goal = escorts.cars[0]['goal']
    sim.at('escort_1', goal[0], goal[1], kmh=5.0)
    events = escorts.step(sim.states())
    assert len(events) == 1 and events[0]['id'] == 'escort_1'
    assert escorts.cars[0]['done'] is True
    assert not sim.sent('DestroyActor'), '도착한 차를 지웠다'
    # 다음 틱에도 세워 두기만 하고 다시 알리지는 않는다
    assert escorts.step(sim.states()) == []
    assert sim.sent('ControlVehicle')[-1]['brake'] == 1.0


def test_nothing_happens_while_far_from_the_goal(graph):
    sim, escorts = traffic(graph, [spec_on(graph)])
    goal = escorts.cars[0]['goal']
    sim.at('escort_1', goal[0] - ARRIVAL_RADIUS * 3, goal[1], kmh=30.0)
    assert escorts.step(sim.states()) == []
    assert escorts.cars[0]['done'] is False


def test_a_vanished_car_is_noticed_once(graph):
    sim, escorts = traffic(graph, [spec_on(graph)])
    said = []
    escorts.log = said.append
    sim._states.pop('escort_1')
    escorts.step(sim.states())
    escorts.step(sim.states())
    assert len(said) == 1, '사라진 차를 매 틱 알렸다'


def test_each_car_gets_its_own_stop_lines(graph):
    """**SUSPECT 것을 물려받으면 안 된다.** `StopLineMap` 은 그 경로 위의
    호길이로 정지선을 재므로, 다른 길을 가는 차가 받으면 엉뚱한 자리에서 선다.

    두 차가 다른 구간을 달리면 지도도 달라야 한다. 같은 객체를 나눠 쓰고 있으면
    여기서 잡힌다.
    """
    sim, escorts = traffic(graph, [spec_on(graph, start_i=1, goal_i=150),
                                   spec_on(graph, start_i=150, goal_i=300)])
    assert len(escorts.cars) == 2
    maps = [c['driver'].stop_line_planner for c in escorts.cars]
    # 정지선이 없는 맵이면 계획기 자체가 None 일 수 있다. 그 경우도 **공유는
    # 아니어야** 한다 — 둘 다 None 이면 나눠 쓴 것이 아니라 둘 다 없는 것이다.
    if all(m is not None for m in maps):
        assert maps[0].stop_line_map is not maps[1].stop_line_map


def test_the_labels_are_cut_with_the_points(graph):
    """한 칸만 밀려도 엉뚱한 링크의 신호가 정지선에 붙는다
    (`ad/stoplines.build` 가 길이를 대조해 끊는다)."""
    sim = FakeSim()
    escorts = EscortTraffic(sim, graph=graph, log=lambda *a: None)
    points, labels = escorts._path(spec_on(graph))
    assert len(points) == len(labels)


# ── 기록 ───────────────────────────────────────────────────
def test_the_record_says_who_drove(graph):
    """`npc_gt/gt.csv` 에서 **우리가 몬 차와 내장 AI 가 몬 차**를 가려야 한다."""
    sim, escorts = traffic(graph, [spec_on(graph)])
    rows = escorts.observed(sim.states())
    assert rows and rows[0]['kind'] == 'ESCORT'
    assert rows[0]['id'] == 'escort_1'


def test_a_gone_car_leaves_no_row(graph):
    """빈 상태로 행을 남기면 좌표 0,0 짜리가 쌓여 "원점에 차가 있었다" 가 된다."""
    sim, escorts = traffic(graph, [spec_on(graph)])
    sim._states.pop('escort_1')
    assert escorts.observed(sim.states()) == []


def test_the_roster_keeps_what_we_placed(graph):
    sim, escorts = traffic(graph, [spec_on(graph)])
    row = escorts.roster()[0]
    assert row['id'] == 'escort_1' and row['max_velocity_kmh'] == 40.0


def test_cleanup_removes_them(graph):
    sim, escorts = traffic(graph, [spec_on(graph)])
    escorts.cleanup()
    assert sim.sent('DestroyActor')
    assert escorts.cars == []
    escorts.cleanup()                           # 두 번 불려도 안전하다


# ── 관리 페이지가 놓는 자리 (`runtime/app.py`) ──────────────
@pytest.fixture
def app():
    from eagleeye_scenario.runtime.app import ScenarioApp
    out = ScenarioApp()
    try:
        out.graph()
    except MGeoError as exc:
        pytest.skip('MGeo 데이터를 찾을 수 없다: %s' % exc)
    return out


def on_road(app, i):
    points = app.graph().links[ONE]['points']
    return list(points[i])


def test_placing_one_paves_its_links(app):
    """찍은 점에서 밟을 링크가 나온다 — 그것이 곧 주행 경로가 된다."""
    views = app.add_escort({'start': on_road(app, 1), 'goal': on_road(app, 300)})
    assert views[0]['route_links']
    assert views[0]['path'] and views[0]['path_m'] > 0
    assert views[0]['vehicle_id'] == 'escort_1'


def test_a_via_is_kept(app):
    view = app.add_escort({'start': on_road(app, 1), 'vias': [on_road(app, 150)],
                           'goal': on_road(app, 300)})[0]
    assert len(view['vias']) == 1


def test_a_road_that_does_not_connect_is_refused(app):
    """**NPC 와 다르다.** 그쪽은 도착점만 주고 넘어갈 수 있지만, 이 차는 우리가
    점열을 따라 몰기 때문에 길이 없으면 놓을 수가 없다."""
    with pytest.raises((MGeoError, cfgmod.ConfigError)):
        app.add_escort({'start': on_road(app, 1), 'goal': [99999.0, 99999.0]})


def test_the_cap_is_enforced_before_the_run(app):
    """주행을 시작하고 알면 늦다 — 그때는 SUSPECT 주행이 같이 흔들린다."""
    for n in range(cfgmod.MAX_ESCORTS):
        app.add_escort({'start': on_road(app, 1 + n), 'goal': on_road(app, 300)})
    with pytest.raises(cfgmod.ConfigError):
        app.add_escort({'start': on_road(app, 1), 'goal': on_road(app, 300)})


def test_removing_one_keeps_the_rest(app):
    app.add_escort({'start': on_road(app, 1), 'goal': on_road(app, 300)})
    app.add_escort({'start': on_road(app, 50), 'goal': on_road(app, 300)})
    left = app.remove_escort(0)
    assert len(left) == 1 and left[0]['index'] == 0


def test_loading_a_preset_re_paves_them(app, tmp_path):
    """저장에는 좌표만 남는다. 링크열은 불러올 때 다시 짚는다."""
    app.presets.dir = str(tmp_path)
    app.add_escort({'start': on_road(app, 1), 'goal': on_road(app, 300)})
    app.save_preset('escort-test')
    saved = app.presets.load('escort-test')
    for escort in saved['escorts']:
        escort['route_links'] = None
    app.presets.save('escort-test', saved)

    escorts = app.load_preset('escort-test')['escorts']
    assert escorts and escorts[0]['route_links']


def test_changing_the_map_drops_them(app):
    """지난 맵의 링크를 들고 있으면 새 지도에서 그 길을 이을 수 없다."""
    app.add_escort({'start': on_road(app, 1), 'goal': on_road(app, 300)})
    maps = [m for m in app.available_maps() if m != app.config['map']]
    if not maps:
        pytest.skip('다른 맵이 없다')
    app.update_config({'map': maps[0]})
    assert app.config['escorts'] == []
