# -*- coding: utf-8 -*-
"""경로점 번호로 차선 정보를 되찾는 부분.

`reference/morai_standard` 의 `mgeo/lane_map.py` 와 규칙이 같아야 한다. 그쪽은
MGeo 객체를, 여기는 `link_set.json` dict 를 받는다는 점만 다르다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_lanes.py -v
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo.graph import LinkGraph, MGeoError  # noqa: E402
from eagleeye_scenario.mgeo.lanes import DEFAULT_WIDTH, LaneMap  # noqa: E402


def link(idx='L1', left=False, right=False, ldst=None, rdst=None,
         width=3.5, ego_lane=1, lane_change=False, opp=False):
    return {
        'idx': idx, 'can_move_left_lane': left, 'can_move_right_lane': right,
        'left_dst': ldst, 'right_dst': rdst, 'opp_traffic': opp,
        'width_start': width, 'width_end': width, 'ego_lane': ego_lane,
        'is_lane_change': lane_change,
    }


# ── 허가 판정 ───────────────────────────────────────────────
def test_flag_alone_is_not_enough():
    """플래그가 켜져 있어도 목적지 링크가 없으면 갈 곳이 없다."""
    links = {'L1': link('L1', left=True, ldst=None)}
    lanes = LaneMap(['L1'], links)
    assert lanes.at(0).can_move_left is False


def test_destination_on_the_opposite_side_is_refused():
    """목적지가 반대 차로면 역주행이다. 마지막 방어선."""
    links = {'L1': link('L1', left=True, ldst='L2'),
             'L2': link('L2', opp=True)}
    assert LaneMap(['L1'], links).at(0).can_move_left is False


def test_allowed_when_flag_and_destination_agree():
    links = {'L1': link('L1', right=True, rdst='L2'), 'L2': link('L2')}
    info = LaneMap(['L1'], links).at(0)
    assert info.can_move_right is True
    assert info.can_move_left is False


def test_lane_change_link_forbids_further_change():
    """차선 변경 중인 링크 위에서 또 바꾸면 두 칸을 건너뛴다."""
    links = {'L1': link('L1', left=True, ldst='L2', right=True, rdst='L2',
                        lane_change=True),
             'L2': link('L2')}
    info = LaneMap(['L1'], links).at(0)
    assert (info.can_move_left, info.can_move_right) == (False, False)


# ── 폭 ─────────────────────────────────────────────────────
def test_width_falls_back_when_unset():
    """width -1 은 '자동 설정' 이다. 그대로 쓰면 오프셋이 음수가 된다."""
    links = {'L1': link('L1', width=-1)}
    assert LaneMap(['L1'], links).at(0).width == DEFAULT_WIDTH


def test_width_takes_the_narrower_end():
    links = {'L1': dict(link('L1'), width_start=3.5, width_end=2.8)}
    assert LaneMap(['L1'], links).at(0).width == 2.8


# ── 범위 ───────────────────────────────────────────────────
def test_out_of_range_is_none_on_open_path():
    lanes = LaneMap(['L1', 'L1'], {'L1': link('L1')})
    assert lanes.at(-1) is None
    assert lanes.at(2) is None


def test_closed_path_wraps():
    lanes = LaneMap(['L1', 'L1'], {'L1': link('L1')}, is_closed=True)
    assert lanes.at(5) is not None


def test_unknown_link_is_none():
    """경로에 있는 링크를 맵에서 못 찾으면 회피를 하지 않는 쪽이 안전하다."""
    assert LaneMap(['없는링크'], {'L1': link('L1')}).at(0) is None


# ── 구간 AND ────────────────────────────────────────────────
def test_window_forbids_when_any_link_forbids():
    """회피 램프가 걸친 구간 중 하나라도 금지면 시작하면 안 된다."""
    links = {'A': link('A', left=True, ldst='Z'),
             'B': link('B', left=False),
             'Z': link('Z')}
    lanes = LaneMap(['A', 'A', 'B'], links)
    assert lanes.at(0).can_move_left is True
    assert lanes.window(0, 3).can_move_left is False


def test_window_takes_the_narrowest_width():
    links = {'A': link('A', width=3.5), 'B': dict(link('B'), width_start=3.0,
                                                  width_end=3.0)}
    assert LaneMap(['A', 'B'], links).window(0, 2).width == 3.0


def test_window_keeps_head_identity():
    """차선 번호와 링크 id 는 시작점 것이어야 한다. 회피 판단의 기준점이다."""
    links = {'A': link('A', ego_lane=2), 'B': link('B', ego_lane=5)}
    info = LaneMap(['A', 'B'], links).window(0, 2)
    assert (info.ego_lane, info.link_id) == (2, 'A')


def test_window_stops_at_the_end_of_an_open_path():
    links = {'A': link('A', left=True, ldst='Z'), 'Z': link('Z')}
    lanes = LaneMap(['A', 'A'], links)
    assert lanes.window(0, 50).can_move_left is True


# ── 실제 맵 ─────────────────────────────────────────────────
@pytest.fixture(scope='module')
def graph():
    try:
        return LinkGraph('R_KR_PG_KIAPI')
    except MGeoError as exc:
        pytest.skip('MGeo 데이터를 찾을 수 없다: %s' % exc)


def test_real_route_has_lane_info_everywhere(graph):
    """실제 경로의 모든 점에서 차선 정보가 나와야 한다. 없으면 회피가 꺼진다."""
    route = graph.shortest_path('A119AR140249', 'A119AR140241',
                                close_loop=True, point_spacing=0.5)
    lanes = LaneMap(route['link_of_point'], graph.links, is_closed=True)
    missing = sum(1 for i in range(len(route['points'])) if lanes.at(i) is None)
    assert missing == 0


def test_kiapi_widths_are_all_35(graph):
    """실측 — KIAPI 274개 링크 전부 3.5 m 다. 기본값이 쓰이지 않는다."""
    route = graph.shortest_path('A119AR140249', 'A119AR140241',
                                close_loop=True, point_spacing=0.5)
    lanes = LaneMap(route['link_of_point'], graph.links, is_closed=True)
    widths = {lanes.at(i).width for i in range(0, len(route['points']), 97)}
    assert widths == {3.5}


def test_some_of_the_real_route_allows_a_lane_change(graph):
    """전 구간이 금지면 회피를 켜도 아무 일도 안 일어난다. 그걸 먼저 확인한다."""
    route = graph.shortest_path('A119AR140249', 'A119AR140241',
                                close_loop=True, point_spacing=0.5)
    lanes = LaneMap(route['link_of_point'], graph.links, is_closed=True)
    n = len(route['points'])
    movable = sum(1 for i in range(0, n, 10)
                  if lanes.at(i).can_move_left or lanes.at(i).can_move_right)
    assert movable > 0
