# -*- coding: utf-8 -*-
"""경유 경로 — 시작·경유점·도착을 순서대로 잇는다. 시뮬레이터도 ROS 도 필요 없다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_route_through.py -v

여기 박아 둔 링크와 숫자는 R_KR_PG_KIAPI 실측이다. **이어 붙인 자리를 재는
시험이 본체다** — leg 을 따로 만들어 붙이는 방식이라 이음매에서 조용히 틀릴 수
있는 것이 셋이다.

    차로가 갈린다     앞 leg 이 도착한 차로와 뒤 leg 이 출발한 차로가 다르면
                      경로가 3.5 m 옆으로 순간이동한다
    꼬리표가 밀린다   점과 링크 꼬리표가 한 칸이라도 어긋나면 회피가 엉뚱한
                      차선의 허가를 읽는다 (`mgeo/graph.py` 의 `_checked`)
    조향이 꺾인다     이어 붙인 자리의 헤딩이 튀면 그대로 학습 데이터의 거동이
                      된다
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo.graph import (LANE_CHANGE_MIN_M,  # noqa: E402
                                          LinkGraph, MGeoError, cumulative_length,
                                          heading_at, lane_change_length,
                                          project_on_path)

# 나란한 세 차로. 왼쪽부터 BASE · ONE · TWO 이고 모두 900 m 다. 곧고 길어
# 차선 변경이 여유 있게 들어간다 (`test_lane_change.py` 도 같은 묶음을 쓴다).
BASE = 'A219AR140089'
ONE = 'A219AR140003'
TWO = 'A219AR140071'


@pytest.fixture(scope='module')
def graph():
    return LinkGraph()


def _point(graph, link_idx, i):
    return list(graph.links[link_idx]['points'][i])


def _max_step(points):
    """이웃한 두 점 사이 거리의 최댓값 [m]. 이음매가 벌어졌는지 본다."""
    return max(math.hypot(b[0] - a[0], b[1] - a[1])
               for a, b in zip(points, points[1:]))


def _max_turn(points, baseline=3.0):
    """점마다 헤딩이 얼마나 꺾이는가 [도]."""
    worst = 0.0
    for i in range(1, len(points) - 1):
        delta = (heading_at(points, i + 1, baseline)
                 - heading_at(points, i, baseline) + 540.0) % 360.0 - 180.0
        worst = max(worst, abs(delta))
    return worst


# ── 같은 차선 경유 ──────────────────────────────────────────
def test_two_points_in_one_lane_match_route_between(graph):
    """같은 차선의 두 점은 지금까지의 경로와 같은 길을 간다.

    경유 경로를 넣으면서 기존 경로 지정이 달라지면 지금까지 모은 데이터와
    이어지지 않는다. (`경로 지정` 모드는 아예 `route_between` 을 직접 부른다 —
    `runtime/app.py` 의 `set_route`.)
    """
    a, b = _point(graph, BASE, 1), _point(graph, BASE, -2)
    mine = graph.route_through([a, b])
    theirs = graph.route_between(a, b)
    assert mine['link_path'] == theirs['link_path']
    assert mine['length'] == pytest.approx(theirs['length'], abs=0.5)
    assert mine['lane_changes'] == []


def test_two_points_across_lanes_still_change_lane(graph):
    """**점이 둘일 때도 차선을 바꾼다.**

    화면은 찍을 때마다 지금까지의 점을 통째로 보내므로 두 번째 클릭은 늘 점
    두 개다. 여기서 두 점 경로(`route_between`)로 넘기면 그 클릭에서만 차선
    변경이 빠지는데, 그쪽은 스냅 거리 합으로 후보를 골라 **옆 차선을 찍어도
    조용히 같은 차선에 붙는다.** 실제로 그래서 옆 차선을 못 찍었다.
    """
    a, b = _point(graph, BASE, 1), _point(graph, ONE, 200)
    route = graph.route_through([a, b])
    assert len(route['lane_changes']) == 1
    assert route['lane_changes'][0]['side'] == 'right'
    # 끝나는 자리가 옆 차선이다 — 같은 차선에 붙었으면 BASE 다
    assert route['link_of_point'][-1] == ONE


def test_lane_change_run_up_may_cross_links(graph):
    """전이 구간을 링크 하나에 가두지 않는다.

    KIAPI 는 링크 길이 중앙값이 35 m 다 (274개 중 177개가 60 m 미만). 한 링크
    안에서만 바꾸게 하면 40 km/h 전이(44 m)가 지도의 대부분에서 성립하지 않는다.
    """
    short = [i for i, link in graph.links.items()
             if link['length'] < 40.0 and graph.lane_neighbour(i, 'right')]
    assert short, '60 m 미만이면서 옆 차선이 있는 링크가 있어야 시험이 성립한다'
    made = 0
    for idx in short:
        side = graph.links[graph.lane_neighbour(idx, 'right')]['points']
        try:
            route = graph.route_through([_point(graph, idx, 1), list(side[-2])])
        except MGeoError:
            continue
        if route['lane_changes']:
            made += 1
    assert made, '짧은 링크에서 시작하는 차선 변경이 하나도 안 만들어졌다'


def test_passes_through_every_via(graph):
    marks = [_point(graph, BASE, 1), _point(graph, BASE, 100),
             _point(graph, BASE, 200), _point(graph, BASE, -2)]
    route = graph.route_through(marks)
    for via in route['vias']:
        assert via['snap_distance'] < 1.0, via
    # 찍은 차례대로 지난다 — 호길이가 늘어나야 한다
    assert [v['s'] for v in route['vias']] == sorted(v['s'] for v in route['vias'])


def test_via_lands_within_a_point_of_the_click(graph):
    """링크를 여럿 지나는 경로에서도 경유점을 **지나간다**.

    경로 점 간격이 0.5 m 이므로 그 안에 들어와야 한다. leg 의 끝은 MGeo 링크
    꼭짓점(KIAPI 2.36 m/점)에서 끊겨 몇 m 어긋날 수 있는데, 기록에 남기는 위치는
    완성된 경로에서 다시 찾는다 (`_refine_index`).
    """
    start = _point(graph, 'A219AR140001', 1)
    goal = _point(graph, 'A219AR140002', -2)
    base = graph.route_between(start, goal)
    assert len(base['link_path']) > 10
    # 0.5 m 로 다시 깐 점을 찍는다 — 링크 꼭짓점이 아닌 자리다
    pts = base['points']
    route = graph.route_through(
        [start, pts[len(pts) // 3], pts[2 * len(pts) // 3], goal])
    for via in route['vias']:
        assert via['snap_distance'] < 1.0, via
    # 돌아가지 않는다. 경유점을 넣었다고 길이가 달라질 이유가 없다
    assert route['length'] == pytest.approx(base['length'], rel=0.01)


def test_graph_search_still_runs_after_a_lane_change(graph):
    """차선을 바꾼 **뒤**의 구간도 제대로 탐색한다.

    바꾼 차선의 그 자리가 다음 leg 의 출발점이 된다. 못이 풀리면 여기서
    경로가 옆으로 튀거나 길이 없다고 나온다.
    """
    start = _point(graph, 'A219AR140001', 1)
    goal = _point(graph, 'A219AR140002', -2)
    side = graph.links[graph.lane_neighbour('A219AR140001', 'right')]['points']
    route = graph.route_through([start, list(side[len(side) // 2]), goal])
    assert len(route['lane_changes']) == 1
    assert len(route['link_path']) > 10
    assert _max_step(route['points']) <= 0.51
    assert route['vias'][0]['snap_distance'] < 1.0


def test_vias_are_the_middle_marks_only(graph):
    """출발·도착은 `start`·`goal` 로 이미 나간다. `vias` 는 가운데 것만이다."""
    marks = [_point(graph, BASE, 1), _point(graph, BASE, 100),
             _point(graph, BASE, 200), _point(graph, BASE, -2)]
    route = graph.route_through(marks)
    assert [v['order'] for v in route['vias']] == [1, 2]


def test_joins_without_a_gap_or_a_kink(graph):
    marks = [_point(graph, BASE, 1), _point(graph, ONE, 120),
             _point(graph, TWO, 240), _point(graph, TWO, -2)]
    route = graph.route_through(marks)
    # **이어 붙인 경로도 0.5 m 간격이다.** 못 박은 출발점이 링크 꼭짓점이라
    # 이음매만 1.2 m 까지 벌어졌었다 — 붙인 뒤 한 번 더 깔아 없앤다
    assert _max_step(route['points']) <= 0.51
    # 차선 변경이 두 번 든 경로다. smoothstep 의 꺾임이 이 안이면 된다
    assert _max_turn(route['points']) < 2.0


def test_labels_stay_in_step_with_points(graph):
    marks = [_point(graph, BASE, 1), _point(graph, ONE, 120),
             _point(graph, BASE, -2)]
    route = graph.route_through(marks)
    assert len(route['link_of_point']) == len(route['points'])
    # link_path 는 꼬리표를 접은 것이다
    folded = []
    for label in route['link_of_point']:
        if not folded or folded[-1] != label:
            folded.append(label)
    assert folded == route['link_path']


# ── 옆 차선 경유 ────────────────────────────────────────────
def test_side_lane_via_makes_a_lane_change(graph):
    """옆 차선에 찍은 경유점은 **탐색이 아니라 차선 변경**으로 간다.

    KIAPI 는 차선 변경 링크가 0개다. 탐색으로 풀면 "길이 없다" 가 나거나
    루프를 한 바퀴 도는 경로가 나온다 (`graph.route_through` 머리말).
    """
    marks = [_point(graph, BASE, 1), _point(graph, ONE, 120),
             _point(graph, ONE, -2)]
    route = graph.route_through(marks)
    changes = route['lane_changes']
    assert len(changes) == 1
    assert changes[0]['side'] == 'right'
    # 한 칸 우측이다. 부호 있는 실측값이고 우측이 음수다
    assert -6.5 < changes[0]['offset_m'] < -2.0
    # 경유점에 닿았을 때는 이미 옆 차선이다
    assert route['vias'][0]['link'] == ONE
    # 한 바퀴 돌지 않았다 — 세 차로가 900 m 니 그 언저리여야 한다
    assert 800.0 < route['length'] < 1000.0


def test_side_lane_change_starts_right_away(graph):
    """전이는 leg 이 시작하자마자 한다.

    경유점 앞에서 끝내면 이음매가 전이 한복판에 놓여 다음 leg 과 만나는 자리의
    곡률이 튄다. 일찍 바꾸고 그 차선을 유지하면 뒤에 곧은 꼬리가 남는다.
    """
    marks = [_point(graph, BASE, 1), _point(graph, ONE, 200),
             _point(graph, ONE, -2)]
    route = graph.route_through(marks)
    change = route['lane_changes'][0]
    assert change['start_s'] == pytest.approx(LinkGraph.LANE_LEAD_M, abs=0.6)
    # 전이가 끝나고도 경유점까지 한참 남는다
    assert change['start_s'] + change['length_m'] < route['vias'][0]['s'] - 50.0


def test_two_lanes_over_changes_twice(graph):
    """두 칸 옆은 **한 칸씩 두 번** 바꾼다. 한 번에 7 m 를 옮기지 않는다."""
    marks = [_point(graph, BASE, 1), _point(graph, TWO, 260),
             _point(graph, TWO, -2)]
    route = graph.route_through(marks)
    changes = route['lane_changes']
    assert len(changes) == 2
    assert [c['side'] for c in changes] == ['right', 'right']
    for change in changes:
        assert -6.5 < change['offset_m'] < -2.0
    # 두 전이 사이에 자리를 잡는 구간이 있다
    first_end = changes[0]['start_s'] + changes[0]['length_m']
    assert changes[1]['start_s'] - first_end == \
        pytest.approx(LinkGraph.LANE_SETTLE_M, abs=1.0)
    assert route['vias'][0]['link'] == TWO
    assert route['vias'][0]['snap_distance'] < 1.0


def test_lane_change_uses_the_asked_transition_length(graph):
    marks = [_point(graph, BASE, 1), _point(graph, ONE, 200),
             _point(graph, ONE, -2)]
    route = graph.route_through(marks, change_m=lane_change_length(54.0))
    assert route['lane_changes'][0]['length_m'] == pytest.approx(60.0, abs=0.5)


def test_lane_change_shrinks_when_the_run_up_is_short(graph):
    """앞 구간이 짧으면 전이를 줄인다. 최소 아래로는 줄이지 않는다."""
    marks = [_point(graph, BASE, 1), _point(graph, ONE, 15),
             _point(graph, ONE, -2)]
    route = graph.route_through(marks)
    length = route['lane_changes'][0]['length_m']
    assert LANE_CHANGE_MIN_M <= length < lane_change_length(40.0)


def test_lane_change_segment_sits_on_the_route(graph):
    """화면이 덧칠할 좌표다. 경로 위에 있어야 한다."""
    marks = [_point(graph, BASE, 1), _point(graph, ONE, 200),
             _point(graph, ONE, -2)]
    route = graph.route_through(marks)
    change = route['lane_changes'][0]
    for key in ('position', 'position_end'):
        assert project_on_path(route['points'], change[key])['distance'] < 0.6
    cum = cumulative_length(route['points'])
    start = project_on_path(route['points'], change['position'], cum)
    assert start['s'] == pytest.approx(change['start_s'], abs=1.0)


# ── 거절 ────────────────────────────────────────────────────
def test_refuses_a_side_lane_via_that_is_too_close(graph):
    """**조용히 직진하면 안 된다.**

    가장 가까운 후보가 옆 차선이면 그것이 의도다. 다음 후보로 넘어가면 같은
    차선을 그대로 가는 leg 이 잡혀, 사용자는 차선을 바꾸라고 찍은 줄도 모르고
    안 바뀐 경로를 받는다.
    """
    marks = [_point(graph, BASE, 1), _point(graph, ONE, 4),
             _point(graph, ONE, -2)]
    with pytest.raises(MGeoError) as err:
        graph.route_through(marks)
    assert '경유점 1' in str(err.value)
    assert '차선 변경' in str(err.value)


def test_refuses_overlapping_marks(graph):
    """겹쳐 찍은 점 — 순환로에서는 "한 바퀴 돌아 제자리" 로 풀린다."""
    a = _point(graph, BASE, 1)
    with pytest.raises(MGeoError) as err:
        graph.route_through([a, list(a), _point(graph, BASE, -2)])
    assert '겹친다' in str(err.value)


def test_refuses_a_via_off_the_road(graph):
    marks = [_point(graph, BASE, 1), [10000.0, 10000.0], _point(graph, BASE, -2)]
    with pytest.raises(MGeoError) as err:
        graph.route_through(marks)
    assert '경유점 1' in str(err.value)


def test_refuses_fewer_than_two_marks(graph):
    with pytest.raises(MGeoError):
        graph.route_through([_point(graph, BASE, 1)])


def test_names_the_goal_not_a_via(graph):
    """마지막 점은 `경유점 N` 이 아니라 `도착점` 이다. 화면에 그대로 나간다."""
    marks = [_point(graph, BASE, 1), _point(graph, BASE, 100), [10000.0, 10000.0]]
    with pytest.raises(MGeoError) as err:
        graph.route_through(marks)
    assert '도착점' in str(err.value)


# ── 관리 페이지 ─────────────────────────────────────────────
#
# 시뮬레이터도 ROS 도 없이 돈다 (`runtime/app.py` 머리말).
@pytest.fixture()
def app():
    from eagleeye_scenario.runtime.app import ScenarioApp
    return ScenarioApp()


def test_app_carries_vias_to_the_browser(app, graph):
    view = app.set_via_route([_point(graph, BASE, 1), _point(graph, ONE, 200),
                              _point(graph, ONE, -2)])
    assert [v['order'] for v in view['vias']] == [1]
    assert len(view['lane_changes']) == 1
    # 화면이 덧칠할 좌표가 같이 온다
    assert 'position' in view['lane_changes'][0]
    assert app.config['route']['vias'] == [_point(graph, ONE, 200)]


def test_app_uses_the_configured_speed_for_the_transition(app, graph):
    app.update_config({'suspect': {'max_velocity_kmh': 54.0}})
    view = app.set_via_route([_point(graph, BASE, 1), _point(graph, ONE, 200),
                              _point(graph, ONE, -2)])
    assert view['lane_changes'][0]['length_m'] == pytest.approx(60.0, abs=0.5)


def test_app_forgets_vias_when_the_route_goes(app, graph):
    app.set_via_route([_point(graph, BASE, 1), _point(graph, ONE, 200),
                       _point(graph, ONE, -2)])
    app.clear_route()
    assert app.config['route']['vias'] == []


def test_preset_brings_the_via_route_back(app, graph, tmp_path):
    from eagleeye_scenario.runtime import config as cfgmod
    app.presets = cfgmod.PresetStore(str(tmp_path))
    before = app.set_via_route([_point(graph, BASE, 1), _point(graph, ONE, 200),
                                _point(graph, ONE, -2)])
    app.save_preset('경유')
    app.clear_route()

    app.load_preset('경유')
    after = app.route_view()
    assert after is not None
    assert [v['order'] for v in after['vias']] == [1]
    assert len(after['lane_changes']) == len(before['lane_changes'])
    assert after['length'] == pytest.approx(before['length'], abs=0.1)
