# -*- coding: utf-8 -*-
"""NPC 가 갈 길 — 지도에 그릴 점열 (`runtime/app._npc_path`).

    cd ros2/eagleeye_scenario && python -m pytest test/test_npc_path.py -v

KIAPI MGeo 만 읽는다. 시뮬레이터도 ROS 도 필요 없다.

지키려는 것 셋 —

  · **대기 차량도 길을 받는다.** 종류로 가르면 안 된다 — 출발만 미룰 뿐 주행
    차량과 같은 길을 간다 (`runtime/npc.py` 의 WAITING)
  · **밟을 링크를 든 차는 탐색하지 않는다.** 대량 수집은 run 마다 NPC 를
    갈아끼우는데, 14대마다 Dijkstra 를 돌리면 배치가 그만큼 느려진다. 손으로
    놓은 차도 이제 링크를 들고 있다 (`app._route_npc`, S15P21A205-239)
  · **그린 길은 차가 달릴 구간까지다.** 링크는 통째로 세지만 차는 링크
    중간에서 출발하고 멈춘다 — 안 자르면 목록의 거리가 갈 거리와 다르다
  · **길을 못 찾아도 화면이 죽지 않는다.** 도로가 이어지지 않은 두 점을 찍는
    일은 흔하고, 그때는 화면이 직선으로 떨어진다
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo.graph import LinkGraph, MGeoError  # noqa: E402

# 곧고 긴 900 m 차로 하나. `test_route_through.py` 와 같은 묶음이다.
ONE = 'A219AR140003'


@pytest.fixture(scope='module')
def graph():
    return LinkGraph()


@pytest.fixture()
def app():
    from eagleeye_scenario.runtime.app import ScenarioApp
    return ScenarioApp()


def _point(graph, link_idx, i):
    return list(graph.links[link_idx]['points'][i])


def _place(app, graph, kind, start_i=1, goal_i=300):
    """NPC 하나를 놓고 그 화면 표시를 돌려준다."""
    views = app.add_npc({'kind': kind,
                         'start': _point(graph, ONE, start_i),
                         'goal': _point(graph, ONE, goal_i)})
    return views[-1]


# ── 길이 붙는가 ────────────────────────────────────────────
def test_a_driving_npc_gets_a_path(app, graph):
    view = _place(app, graph, 'DRIVING')
    assert view['path'] and len(view['path']) > 1
    assert view['path_m'] > 0


def test_a_waiting_npc_gets_the_same_path(app, graph):
    """**종류로 가르지 않는다.** 대기 차량은 출발만 미룰 뿐 같은 길을 간다."""
    driving = _place(app, graph, 'DRIVING')
    waiting = _place(app, graph, 'WAITING')
    assert waiting['path'] == driving['path']
    assert waiting['path_m'] == driving['path_m']


def test_a_stopped_npc_has_no_path(app, graph):
    """정지 차량은 도착점이 없다. 그릴 길도 없다."""
    views = app.add_npc({'kind': 'STOPPED', 'start': _point(graph, ONE, 1)})
    assert views[-1]['path'] is None and views[-1]['path_m'] is None


def test_the_path_follows_the_road(app, graph):
    """직선거리가 아니라 **도로를 따라간 길이**다. 곧은 링크라도 점을 다 밟는다."""
    view = _place(app, graph, 'WAITING', start_i=1, goal_i=300)
    assert len(view['path']) > 10, '두 점짜리면 직선을 그린 것이다'


def test_the_path_starts_and_ends_where_the_car_does(app, graph):
    view = _place(app, graph, 'WAITING')
    first, last = view['path'][0], view['path'][-1]
    assert abs(first[0] - view['start'][0]) < 5.0
    assert abs(last[0] - view['goal'][0]) < 5.0


# ── 밟을 링크를 든 차 ───────────────────────────────────────
def test_a_car_with_route_links_is_not_searched(app, graph, monkeypatch):
    """**Dijkstra 를 한 번도 돌리지 않는다.** 대량 수집이 run 마다 14대를
    갈아끼우는데 그때마다 탐색하면 배치가 그만큼 느려진다."""
    links = [ONE]
    app.set_npcs([{'kind': 'DRIVING',
                   'start': _point(graph, ONE, 1),
                   'goal': _point(graph, ONE, 300),
                   'heading': 0.0, 'link': ONE, 'route_links': links}])

    called = []
    monkeypatch.setattr(type(app.graph()), 'route_between',
                        lambda self, *a, **k: called.append(1))
    app._npc_paths = {}                         # 캐시를 비워 다시 만들게 한다
    view = app._npc_views()[0]

    assert not called, '링크를 들고 있는데 탐색했다'
    assert view['path'] and view['path_m'] > 0


def test_unknown_links_fall_back_instead_of_breaking(app, graph):
    """맵에 없는 링크가 실려 와도 화면은 살아 있어야 한다."""
    app.set_npcs([{'kind': 'DRIVING',
                   'start': _point(graph, ONE, 1),
                   'goal': _point(graph, ONE, 300),
                   'heading': 0.0, 'link': ONE,
                   'route_links': ['없는링크']}])
    view = app._npc_views()[0]
    assert view['path'] is None and view['path_m'] is None


def test_join_links_refuses_an_id_the_map_does_not_have(graph):
    with pytest.raises(MGeoError):
        graph.join_links([ONE, '없는링크'])


# ── 못 찾았을 때 ────────────────────────────────────────────
def test_a_goal_with_no_road_between_gives_no_path(app, graph, monkeypatch):
    """도로가 이어지지 않으면 None 이다. 화면이 직선으로 떨어진다.

    **탐색 두 곳을 다 막아야 한다.** NPC 를 놓을 때 `route_through` 로 밟을
    링크를 먼저 짚고(`app._route_npc`), 그것이 없을 때만 `route_between` 으로
    그릴 길을 찾는다 (`app._npc_path_points`). 한쪽만 막으면 다른 쪽이 길을
    찾아 내 이 시험이 아무것도 지키지 않는다.
    """
    def no_road(self, *a, **k):
        raise MGeoError('길이 없다')
    monkeypatch.setattr(type(app.graph()), 'route_through', no_road)
    monkeypatch.setattr(type(app.graph()), 'route_between', no_road)
    view = _place(app, graph, 'WAITING')
    assert view['path'] is None and view['path_m'] is None


# ── 캐시 ───────────────────────────────────────────────────
def test_the_path_is_searched_once(app, graph, monkeypatch):
    """`_npc_views` 는 설정을 볼 때마다 불린다. 볼 때마다 탐색하면 안 된다."""
    _place(app, graph, 'WAITING')
    calls = []
    real = type(app.graph()).route_between
    monkeypatch.setattr(type(app.graph()), 'route_between',
                        lambda self, *a, **k: (calls.append(1), real(self, *a, **k))[1])
    app._npc_views()
    app._npc_views()
    assert not calls, '이미 찾아 둔 길을 다시 찾았다'


def test_changing_the_map_drops_the_old_maps_paths(app, graph):
    """지난 맵에서 찾아 둔 길은 버린다.

    비운 자리가 **곧바로 다시 찬다** — `update_config` 는 끝에 `config_view` 를
    돌려주고, 그때 남아 있는 NPC 의 길을 새 맵에서 다시 찾는다. 그래서 비었는지가
    아니라 **지난 맵의 것이 없는지**를 본다 (새 맵에서는 대개 길이 없어 None 이다).
    """
    old = app.config['map']
    _place(app, graph, 'WAITING')
    assert any(key[0] == old for key in app._npc_paths)
    app.update_config({'map': 'R_KR_PG_K-City'})
    assert not any(key[0] == old for key in app._npc_paths)
