# -*- coding: utf-8 -*-
"""경유 경로 — 차선 변경 링크가 있는 지도. 시뮬레이터도 ROS 도 필요 없다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_route_through_sangam.py -v

**KIAPI 로는 이 시험을 대신할 수 없다.** KIAPI·KATRI 는 MGeo 차선 변경 링크가
0개인데 상암은 1,937개로 **전체 링크의 45%** 다. 그 링크가 차로와 차로를
그래프상으로 이어 놓기 때문에, 연결만 보고 판단하는 코드는 상암에서 조용히
다르게 동작한다 (실측 2026-09-22 — 같은 차선 앞쪽을 찍은 196건 중 125건을
차선 변경으로 읽었다).

여기 박아 둔 숫자는 R_KR_PR_Sangam_NoBuildings 실측이다.
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo.graph import (LinkGraph, MGeoError,  # noqa: E402
                                          cumulative_length, project_on_path)
from eagleeye_scenario.mgeo.render import map_payload  # noqa: E402

MAP = 'R_KR_PR_Sangam_NoBuildings'


@pytest.fixture(scope='module')
def graph():
    try:
        return LinkGraph(MAP)
    except MGeoError as exc:
        pytest.skip('%s 를 찾지 못했다: %s' % (MAP, exc))


@pytest.fixture(scope='module')
def lanes(graph):
    """실제 차로 링크만. 차선 변경 연결선은 지나다니는 길이 아니다."""
    return [idx for idx, link in sorted(graph.links.items())
            if not link.get('is_lane_change') and link['length'] > 40.0]


def _forward(graph, link_idx):
    """같은 차선으로 이어지는 다음 링크. 없으면 None."""
    for nxt in graph.out_links.get(graph.links[link_idx]['to'], ()):
        if not graph.links[nxt].get('is_lane_change'):
            return nxt
    return None


def test_the_map_really_has_lane_change_links(graph):
    """이 시험의 전제. 없어졌으면 시험이 아무것도 안 지키고 있는 것이다."""
    lc = [l for l in graph.links.values() if l.get('is_lane_change')]
    assert len(lc) > 1000
    # 점 2개짜리 자동 생성 직선이다 — 차가 따라가면 꺾인다
    assert all(len(l['points']) == 2 for l in lc)


def test_same_lane_clicks_do_not_become_lane_changes(graph, lanes):
    """**같은 차선을 찍었으면 차선을 바꾸지 않는다.**

    상암은 차로끼리 차선 변경 링크로 이어져 있어, 연결만 보고 판단하면 같은
    차선 앞쪽을 찍은 것도 "옆 차선으로 갈 수 있다" 가 된다. 실제로 그래서
    같은 차선을 찍어도 경로가 안 만들어졌다.
    """
    tried = made = 0
    for idx in lanes[:200]:
        nxt = _forward(graph, idx)
        if nxt is None:
            continue
        pts = graph.links[idx]['points']
        tail = graph.links[nxt]['points']
        tried += 1
        route = graph.route_through([list(pts[1]), list(pts[-2]), list(tail[-2])])
        assert route['lane_changes'] == [], (idx, nxt)
        made += 1
    assert tried > 50
    assert made == tried


def test_routes_never_drive_the_lane_change_connectors(graph, lanes):
    """경로가 그 연결선을 밟지 않는다.

    점 2개짜리 직선이라 밟으면 차가 그 자리에서 꺾인다 (`lane_change_route`
    머리말). 최단경로가 질러가기 좋은 모양이라 막지 않으면 실제로 밟는다.
    """
    checked = 0
    for idx in lanes[:150]:
        nxt = _forward(graph, idx)
        if nxt is None:
            continue
        pts = graph.links[idx]['points']
        tail = graph.links[nxt]['points']
        route = graph.route_through([list(pts[1]), list(pts[-2]), list(tail[-2])])
        for link_idx in route['link_path']:
            assert not graph.links[link_idx].get('is_lane_change'), \
                '%s 를 밟았다 (%s)' % (link_idx, idx)
        checked += 1
    assert checked > 50


def test_side_lane_clicks_still_change_lanes(graph, lanes):
    """옆 차선을 찍으면 전이를 합성한다 — 연결선을 밟는 것이 아니라."""
    made = tried = 0
    for idx in lanes[:200]:
        for side in ('left', 'right'):
            nb = graph.lane_neighbour(idx, side)
            if nb is None:
                continue
            start = list(graph.links[idx]['points'][len(graph.links[idx]['points']) // 5])
            npts = graph.links[nb]['points']
            ncum = cumulative_length(npts)
            here = ncum[project_on_path(npts, start)['index']]
            want = min(ncum[-1] - 1.0, here + 100.0)
            if want - here < 55.0:          # 전이가 물리적으로 안 들어간다
                continue
            j = min(range(len(ncum)), key=lambda k: abs(ncum[k] - want))
            tried += 1
            try:
                route = graph.route_through([start, list(npts[j])])
            except MGeoError:
                continue                     # 옆 차선 체인이 끊긴 자리
            if route['lane_changes']:
                made += 1
                for link_idx in route['link_path']:
                    assert not graph.links[link_idx].get('is_lane_change')
    assert tried > 50
    # 실측 2026-09-22 — 225건 중 201건(89%)
    assert made > tried * 0.75, '%d/%d' % (made, tried)


def test_waypoints_never_snap_to_a_connector(graph, lanes):
    """경유점은 차로 위에 놓인다. 연결선은 지나갈 자리가 아니다."""
    for idx in lanes[:100]:
        pts = graph.links[idx]['points']
        nxt = _forward(graph, idx)
        if nxt is None:
            continue
        route = graph.route_through(
            [list(pts[1]), list(pts[len(pts) // 2]),
             list(graph.links[nxt]['points'][-2])])
        for via in route['vias']:
            assert not graph.links[via['link']].get('is_lane_change'), via


def test_in_lane_reachability_is_narrower(graph, lanes):
    """차선을 지킨 도달 집합이 더 좁아야 한다. 같으면 구분이 없는 것이다."""
    node = graph.links[lanes[0]]['to']
    assert graph.reachable_from(node, in_lane=True) < graph.reachable_from(node)


def test_a_loop_around_is_not_the_same_lane(graph, lanes):
    """한참 돌아가야 닿는 곳은 같은 차선이 아니다 (`near_in_lane`).

    닿는지만 보면 순환로에서 옆 차로도 한 바퀴 돌아 닿는다 — KIAPI 실측 3.7 km.
    """
    idx = lanes[0]
    link = graph.links[idx]
    nxt = _forward(graph, idx)
    if nxt is None:
        pytest.skip('이어지는 링크가 없다')
    # 바로 앞은 가깝게 닿는다
    assert graph.near_in_lane(link['to'], graph.links[nxt]['from'], 200.0)
    # 한도를 0 으로 두면 자기 자신 말고는 못 닿는다
    assert not graph.near_in_lane(link['to'], graph.links[nxt]['to'], 0.0)


def test_the_map_payload_marks_the_connectors(graph):
    """화면이 연결선을 구분해 그릴 수 있어야 한다.

    도로와 같은 굵기로 그리면 차선마다 사선이 부챗살로 뻗어 나가, 길이 여러
    갈래로 갈라지는 것처럼 보인다. 실제로 지도를 읽을 수 없다는 보고가 있었다.
    """
    payload = map_payload(graph)
    marked = [l for l in payload['links'] if l.get('lc')]
    plain = [l for l in payload['links'] if not l.get('lc')]
    assert len(marked) > 1000
    assert len(plain) > 1000
    for item in marked:
        assert graph.links[item['i']].get('is_lane_change')
