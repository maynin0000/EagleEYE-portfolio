# -*- coding: utf-8 -*-
"""인접 차선 경로와 위치 후보 카탈로그 — 시뮬레이터도 ROS 도 필요 없다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_shapes.py -v

여기 박아 둔 숫자는 R_KR_PG_KIAPI 실측이다 (2026-09-17). 기준을 건드리면
후보가 늘거나 줄고, 그것이 곧 "무엇을 모으는가" 가 달라지는 일이므로 여기서
드러나야 한다.
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo import shapes  # noqa: E402
from eagleeye_scenario.runtime import kinds  # noqa: E402
from eagleeye_scenario.mgeo.graph import (LinkGraph, MGeoError,  # noqa: E402
                                          cumulative_length)


@pytest.fixture(scope='module')
def graph():
    return LinkGraph()


# ── 인접 차선 경로 ─────────────────────────────────────────
def test_parallel_route_follows_the_lane_change_link(graph):
    """**링크 사상으로 만든다.** 좌표를 밀어 다시 탐색하면 두 칸 옆이 잡힌다.

    실측 2026-09-17 — 끝점을 3.5 m 밀어 `route_between` 을 돌리면 기대한
    `A219AR140004` 대신 `A219AR140100` 이 나오고 횡간격이 4.9 m 가 됐다.
    """
    link = graph.links['A219AR140003']
    base = graph.route_between(link['points'][1], link['points'][-2])
    other = graph.parallel_route(base, 'right')
    assert other['link_path'] == [link['right_dst']]
    assert other['lane_side'] == 'right'
    # 받는 쪽이 기준 경로와 구분 없이 쓸 수 있어야 한다
    assert len(other['points']) == len(other['link_of_point'])
    assert other['points'] and len(other['points'][0]) == 2


def test_parallel_route_keeps_one_lane_of_separation(graph):
    link = graph.links['A219AR140003']
    base = graph.route_between(link['points'][1], link['points'][-2])
    other = graph.parallel_route(base, 'right')
    median, lo, hi = shapes.lane_separation(base['points'], other['points'])
    assert 3.0 <= median <= 4.5, median
    assert lo >= 3.0        # 붙어 있지 않다
    assert hi <= 6.0        # 두 칸 옆도 아니다


def test_parallel_route_lengths_match(graph):
    link = graph.links['A219AR140003']
    base = graph.route_between(link['points'][1], link['points'][-2])
    other = graph.parallel_route(base, 'right')
    # 나란한 경로라 길이가 비슷해야 한다. 크게 다르면 다른 길로 샌 것이다.
    assert abs(base['length'] - other['length']) < base['length'] * 0.1


def test_parallel_route_refuses_when_there_is_no_lane(graph):
    """차선 변경이 허용되지 않는 링크에서는 만들지 않는다 — 역주행·갓길 방지."""
    link = next(l for l in graph.links.values()
                if not l['can_move_right_lane'] and len(l['points']) > 4
                and l['length'] > 30)
    base = graph.route_between(link['points'][1], link['points'][-2])
    with pytest.raises(MGeoError):
        graph.parallel_route(base, 'right')


def test_parallel_route_refuses_unknown_side(graph):
    link = graph.links['A219AR140003']
    base = graph.route_between(link['points'][1], link['points'][-2])
    with pytest.raises(MGeoError):
        graph.parallel_route(base, 'up')


def test_lane_separation_ignores_the_shared_nodes(graph):
    """인접 링크는 노드에서 만난다 — 양 끝을 넣으면 멀쩡한 후보가 탈락한다.

    실측 — `A219AR140001` 과 `A219AR140004` 는 from·to 노드가 같아 경로 양 끝의
    횡간격이 0 으로 수렴한다.
    """
    a = graph.links['A219AR140001']['points']
    b = graph.links['A219AR140004']['points']
    trimmed = shapes.lane_separation(a, b, step=1, trim=0.1)
    whole = shapes.lane_separation(a, b, step=1, trim=0.0)
    assert whole[1] < 0.5          # 끝을 넣으면 붙어 있는 것으로 보인다
    assert trimmed[1] > whole[1]   # 잘라내면 실제 간격이 드러난다


# ── 직선 후보 ──────────────────────────────────────────────
def test_straight_candidates_are_actually_straight(graph):
    cands = shapes.straight_candidates(graph)
    assert len(cands) == 191
    for c in cands:
        assert c['length'] >= shapes.STRAIGHT_MIN_M
        assert abs(c['turn_deg']) <= shapes.STRAIGHT_TOL_DEG, c


def test_straight_candidate_route_is_drivable(graph):
    """후보 좌표로 경로가 실제로 만들어져야 한다. 안 되면 배치가 그 run 을 버린다."""
    for c in shapes.straight_candidates(graph)[:10]:
        route = graph.route_between(c['start'], c['goal'])
        assert route['length'] > shapes.STRAIGHT_MIN_M * 0.8


# ── 직선은 창으로 본다 (S15P21A205-202) ────────────────────
#
# 양끝 방향차 하나로 재던 판은 **되돌아오는 길을 직선으로 봤다.** 좌로 꺾은 만큼
# 우로 꺾으면 0도고, 한 바퀴 돌면 360도 ≡ 0도다. 연장이 생기기 전에는 후보가 곧
# 주행 구간이라(링크 하나 안) 드러나지 않았다.
def _max_offset(points):
    """시작-끝 직선에서 가장 멀리 벗어난 거리 [m]. '커브를 달렸나' 를 눈으로 잰다."""
    ax, ay = points[0][0], points[0][1]
    bx, by = points[-1][0], points[-1][1]
    dx, dy = bx - ax, by - ay
    span = math.hypot(dx, dy)
    if span < 1e-6:
        return 0.0
    return max(abs((p[0] - ax) * dy - (p[1] - ay) * dx) / span for p in points)


def _bends(turns, radius=200.0, step_deg=1.0):
    """방향을 적분해 만든 경로. `turns` 는 이어서 도는 각들이다 (좌가 양수).

    기본 반지름 200 m 는 KIAPI 본선 커브와 같은 규모다 — 1도마다 3.5 m 나아간다.
    """
    step_m = math.radians(step_deg) * radius
    points, heading = [[0.0, 0.0]], 0.0
    for total in turns:
        sign = 1.0 if total >= 0 else -1.0
        for _ in range(int(abs(total) / step_deg)):
            heading += sign * step_deg
            rad = math.radians(heading)
            points.append([points[-1][0] + step_m * math.cos(rad),
                           points[-1][1] + step_m * math.sin(rad)])
    return points


def _straight_line(length_m, step=5.0):
    return [[float(x) * step, 0.0] for x in range(int(length_m / step) + 1)]


def test_straight_ok_accepts_a_straight_line():
    assert shapes.straight_ok(_straight_line(1000.0))


def test_straight_ok_rejects_an_s_curve():
    """좌로 꺾은 만큼 우로 꺾으면 양끝 방향차는 0도다 — 그래도 직선이 아니다."""
    s_curve = _bends([30.0, -30.0])
    # 옛 잣대(양끝 방향차)는 통과시킨다. 이 테스트가 지키는 것이 그 차이다.
    assert (abs(shapes.heading_change(s_curve, 0, len(s_curve) - 1))
            <= shapes.STRAIGHT_TOL_DEG)
    assert not shapes.straight_ok(s_curve)


def test_straight_ok_rejects_a_full_loop():
    """한 바퀴는 360도 ≡ 0도다. 옛 잣대가 통과시키던 바로 그 모양이다."""
    loop = _bends([360.0])
    assert (abs(shapes.heading_change(loop, 0, len(loop) - 1))
            <= shapes.STRAIGHT_TOL_DEG)
    assert not shapes.straight_ok(loop)


def test_straight_ok_tolerates_drift_on_a_long_road(graph):
    """긴 직선이 좌표 잡음으로 걸리면 안 된다 — 누적합 대신 창을 쓰는 까닭이다.

    실측: `A219AR140067@0` 은 399.7 m 를 달리며 굽이의 절댓값 합이 15.2도인데
    (누적 15도 잣대면 탈락) 100 m 창으로는 어디도 8도를 넘지 않는다.
    """
    c = next(c for c in shapes.straight_candidates(graph)
             if c['id'] == 'A219AR140067@0')
    route = graph.route_between(c['start'], c['goal'])
    assert shapes.straight_ok(route['points'])
    assert _max_offset(route['points']) < 1.0


# 옛 잣대로 1000 m 를 요청하면 주행로를 **한 바퀴 돌아** 제자리 방향으로
# 돌아왔다 — 양끝 방향차 0.0도 / 0.4도, 직선에서 61.4 m / 111.7 m 벗어났다.
LOOPED_ON_NET_HEADING = ('A219AR140043@0', 'A219AR140061@0')


def test_straight_extension_no_longer_drives_a_loop(graph):
    """직선 유형으로 1000 m 를 걸어도 커브를 물고 오면 안 된다."""
    kind = kinds.get('STRAIGHT')
    catalog = {c['id']: c for c in kind.catalog(graph)}
    for cid in LOOPED_ON_NET_HEADING:
        c = catalog[cid]
        built = kind.build(graph, {'location': c, 'drive_m': 1000.0})
        points = built['route']['points']
        assert shapes.straight_ok(points), cid
        assert _max_offset(points) < 10.0, (
            '%s: 직선에서 %.1f m 벗어났다' % (cid, _max_offset(points)))


def test_straight_intent_measures_the_route_not_the_candidate(graph):
    """기록은 **달린 경로**를 말해야 한다.

    후보 값을 그대로 적으면 한 바퀴 돈 run 의 의도에도 0.7도가 남아 기록만 보고는
    가릴 수 없다.
    """
    kind = kinds.get('STRAIGHT')
    c = next(c for c in kind.catalog(graph) if c['id'] == 'A219AR140043@0')
    intent = kind.build(graph, {'location': c, 'drive_m': 1000.0})['intent']
    assert intent['bend_max_deg'] <= shapes.STRAIGHT_TOL_DEG
    assert intent['base_turn_deg'] == c['turn_deg']


# ── 회전 후보는 교차로다 (사용자 보고 2026-09-17) ──────────
#
# 회전을 "경로 접선의 누적 변화" 로 찾던 판은 KIAPI 에서 후보 3개를 내놓았고
# **전부 본선의 완만한 커브**였다 (400~900 m 짜리 단일 차선 링크 안쪽). 사용자가
# 회전 방향을 골라 돌린 run 들이 그래서 휘어진 차선을 따라 달렸다. 지금은 MGeo 의
# 교차로 연결로(`link_type` 1)를 밟는 경로만 후보다.
CURVES_NOT_TURNS = ('A219AR140011', 'A219AR140012', 'A219AR140014')


def test_turn_candidates_are_intersections_not_curves(graph):
    """**이 테스트가 그 결함을 고정한다.** 커브는 회전이 아니다."""
    cands = shapes.turn_candidates(graph)
    assert cands
    picked = [c['link'] for c in cands]
    for curve in CURVES_NOT_TURNS:
        assert not graph.links[curve]['intersection'], curve
        assert curve not in picked, '본선 커브가 회전 후보로 들어왔다: %s' % curve
    for c in cands:
        link = graph.links[c['link']]
        assert link['intersection'], c            # 교차로 안쪽 연결로인가
        assert link['link_type'] == '1'
        assert abs(shapes.link_turn_deg(link)) >= shapes.TURN_MIN_DEG, c


def test_turn_candidates_have_a_straight_lead_in(graph):
    """커브에서 스폰하면 주행이 깨진다 (README 「경로를 커브에 놓으면 실패한다」).

    진입 직선은 **추적 간격보다 길어야** SUSPECT 가 교차로 앞에서 출발한다 —
    그래서 길이를 후보에 실어 보낸다 (`runtime/kinds.SingleTurn._fit_gap`).
    """
    cands = shapes.turn_candidates(graph)
    assert cands
    for c in cands:
        assert c['approach_m'] >= shapes.TURN_APPROACH_MIN_M, c
        assert c['exit_m'] >= shapes.TURN_EXIT_MIN_M, c
        assert abs(c['turn_deg']) >= shapes.TURN_MIN_DEG, c
        assert c['side'] in ('LEFT', 'RIGHT')
        assert (c['turn_deg'] > 0) == (c['side'] == 'LEFT')


def test_kiapi_turns_both_ways(graph):
    """KIAPI 실측 — 꺾이는 교차로 연결로 35개 중 15개가 후보가 된다.

    나머지는 진입 직선이 30 m 를 못 채운다 (연결로 바로 앞이 또 커브거나
    8~16 m 짜리 짧은 링크다). 맵을 바꾸면 달라진다 — K-City 좌 13 · 우 12,
    KATRI 좌 19 · 우 14, Sangam 좌 60 · 우 35, Suburb_04 는 교차로 링크가 0개다.
    """
    cands = shapes.turn_candidates(graph)
    assert len([c for c in cands if c['side'] == 'LEFT']) == 9
    assert len([c for c in cands if c['side'] == 'RIGHT']) == 6


def test_turn_route_actually_crosses_the_intersection(graph):
    """경로가 그 연결로를 **밟아야** 한다. 스냅이 옆 차로를 고르면 안 지난다."""
    for c in shapes.turn_candidates(graph):
        route = graph.route_between(c['start'], c['goal'])
        assert c['link'] in route['link_path'], c
        assert c['link'] in route['link_of_point'], c
        # 회전 구간이 경로 어디인지도 좌표로 맞아야 한다
        s_a, s_b = c['turn_s']
        assert 0.0 < s_a < s_b <= route['length'] + 1.0, c


def test_turn_route_contains_exactly_one_turn(graph):
    """회전이 두 번 든 경로는 "한 번 돌고 끝" 이 아니다.

    꺾이는 교차로가 하나인지(도로망)와 큰 회전이 하나인지(기하)를 둘 다 본다.
    **직진으로 통과하는 교차로는 지나가도 된다** — 그것은 회전이 아니다.
    """
    for c in shapes.turn_candidates(graph):
        route = graph.route_between(c['start'], c['goal'])
        turning = [i for i in route['link_path']
                   if shapes.turning_intersection(graph, i)]
        assert turning == [c['link']], (c['link'], turning)
        cum = cumulative_length(route['points'])
        regions = shapes._turn_regions(route['points'], cum,
                                       shapes.TURN_WINDOW_M,
                                       shapes.TURN_REGION_MIN_DEG)
        assert len(regions) <= 1, (c['link'], regions)
        if regions:
            assert (regions[0][2] > 0) == (c['turn_deg'] > 0)


def test_straight_through_connectors_are_not_turns(graph):
    """교차로 연결로 55개 중 20개는 직진 통과다. 그것을 회전으로 세면 안 된다."""
    inter = [l for l in graph.links.values() if l['intersection']]
    assert len(inter) == 55
    straight_through = [l for l in inter
                        if abs(shapes.link_turn_deg(l)) < shapes.TURN_MIN_DEG]
    assert len(straight_through) == 20
    for link in straight_through:
        assert not shapes.turning_intersection(graph, link['idx'])


def test_heading_change_is_signed_left_positive():
    # 우회전(시계방향)은 음수여야 한다 — stage 라벨과 부호 규약이 같다
    pts = [[0.0, 0.0], [10.0, 0.0], [20.0, 0.0], [30.0, -10.0], [40.0, -20.0]]
    assert shapes.heading_change(pts, 0, len(pts) - 1) < 0
    mirrored = [[p[0], -p[1]] for p in pts]
    assert shapes.heading_change(mirrored, 0, len(pts) - 1) > 0


# ── 옆 차선 후보 ───────────────────────────────────────────
def test_lane_pair_candidates_reject_far_neighbours(graph):
    """인접 링크가 16.6 m 떨어진 곳이 실제로 있다 (`A219AR140026`)."""
    cands = shapes.lane_pair_candidates(graph, 'right')
    assert len(cands) == 98
    assert all(c['gap_min'] >= shapes.LANE_MIN_GAP_M for c in cands)
    assert 'A219AR140026' not in [c['link'] for c in cands]


def test_lane_pair_candidates_are_buildable(graph):
    """후보는 주행 직전이 아니라 **후보를 만들 때** 검증돼야 한다."""
    for c in shapes.lane_pair_candidates(graph, 'left')[:8]:
        base = graph.route_between(c['start'], c['goal'])
        other = graph.parallel_route(base, 'left')
        assert other['link_path']


# ── 직선 도로에서의 옆 차선 주행 (S15P21A205-218) ──────────
def test_straight_only_lane_candidates_are_straight(graph):
    """`직선 도로만` 후보는 **직선 주행과 같은 잣대**를 통과해야 한다.

    잣대가 갈리면 "직선 도로에서 모았다" 는 두 유형에서 서로 다른 뜻이 된다.
    """
    for side in ('right', 'left'):
        cands = shapes.lane_pair_candidates(graph, side, straight_only=True)
        assert cands
        assert len(cands) < len(shapes.lane_pair_candidates(graph, side))
        for c in cands:
            assert c['bend_max_deg'] <= shapes.STRAIGHT_TOL_DEG, c
        # 옆 차선은 그대로 성립해야 한다 — 좁힌 것은 길의 모양뿐이다
        for c in cands[:8]:
            base = graph.route_between(c['start'], c['goal'])
            assert shapes.straight_ok(base['points']), c['id']
            assert graph.parallel_route(base, side)['link_path']


def test_straight_only_cuts_the_bend_off_instead_of_dropping_the_link(graph):
    """끝이 굽었다고 링크를 통째로 버리지 않는다 — 곧은 앞부분은 살린다.

    실측(KIAPI 우측) — `A219AR140128` 은 156.9 m 후보에 굴곡 11.8도다. 통째로
    걸렀으면 이 자리가 사라지지만, 곧은 앞 71 m 에서는 옆 차선 주행을 모을 수
    있다. 쓸 수 있는 장소를 까닭 없이 줄이지 않는 것이 이 카탈로그의 판단이다
    (`shapes.CANDIDATE_START_STEP_M` 머리말).
    """
    full = [c for c in shapes.lane_pair_candidates(graph, 'right')
            if c['link'] == 'A219AR140128']
    cut = [c for c in shapes.lane_pair_candidates(graph, 'right',
                                                  straight_only=True)
           if c['link'] == 'A219AR140128']
    assert full and cut
    assert max(c['bend_max_deg'] for c in full) > shapes.STRAIGHT_TOL_DEG
    assert max(c['length'] for c in cut) < max(c['length'] for c in full)


def test_straight_only_narrows_the_lane_catalog(graph):
    """유형 설정이 카탈로그를 좁힌다 — 변동으로 둬도 좁은 쪽에 맞춘다."""
    kind = kinds.get('LANE_RELATIVE')
    wide = kind.catalog(graph, {'road_shape': {'mode': 'fixed', 'value': 'ANY'}})
    narrow = kind.catalog(graph, {'road_shape': {'mode': 'fixed',
                                                 'value': 'STRAIGHT_ONLY'}})
    assert 0 < len(narrow) < len(wide)
    # **카탈로그는 배치마다 한 번 만든다** (`runtime/batch.py:catalog`). 넓게
    # 두면 곧지 않은 자리가 뽑힌 run 이 `직선 도로만` 이라고 적힌 채 커브를 단다.
    mixed = kind.catalog(graph, {'road_shape': {'mode': 'vary',
                                                'choices': ['ANY',
                                                            'STRAIGHT_ONLY']}})
    assert len(mixed) == len(narrow)
    # 걸지 않은 사람의 데이터는 예전 그대로다
    assert len(kind.catalog(graph, None)) == len(wide)


def test_straight_only_runs_stay_straight_when_extended(graph):
    """연장이 커브를 물고 오면 `직선 도로만` 은 라벨만 남는다.

    후보(최장 900 m)보다 길게 걸어 **연장이 반드시 일어나는** 자리에서 본다.
    """
    kind = kinds.get('LANE_RELATIVE')
    settings = {'road_shape': {'mode': 'fixed', 'value': 'STRAIGHT_ONLY'},
                'lane_side': {'mode': 'fixed', 'value': 'RIGHT_1'}}
    cands = kind.catalog(graph, settings)
    assert cands
    for c in cands[:6]:
        built = kind.build(graph, {'location': c, 'drive_m': 600.0,
                                   'lane_side': 'RIGHT_1',
                                   'road_shape': 'STRAIGHT_ONLY'})
        assert shapes.straight_ok(built['route']['points']), c['id']
        intent = built['intent']
        assert intent['road_shape'] == 'STRAIGHT_ONLY'
        assert intent['bend_max_deg'] <= shapes.STRAIGHT_TOL_DEG, c['id']


def test_straight_only_does_not_turn_to_fill_the_distance():
    """`직선 도로만` 은 직선 주행처럼 교차로를 돌아 잇지 않는다.

    연장 판정의 직선 검사만으로도 거절되지만, 도는 가지를 먼저 고르고 물러서면
    곧은 길로 채울 수 있던 거리까지 잃는다 (`test_turning_is_only_used_when_...`).
    """
    kind = kinds.get('LANE_RELATIVE')
    assert kind._extend_allow_turn({'road_shape': 'STRAIGHT_ONLY'}) is False
    assert kind._extend_allow_turn({'road_shape': 'ANY'}) is True
    assert kind._extend_allow_turn({}) is True


# ── 주행 거리 자르기 ───────────────────────────────────────
def test_trim_route_shortens_the_goal(graph):
    link = graph.links['A219AR140003']
    route = graph.route_between(link['points'][1], link['points'][-2])
    start, goal = shapes.trim_route(route['points'], 200.0)
    assert start == list(route['points'][0])
    cut = graph.route_between(start, goal)
    assert 150.0 < cut['length'] < 260.0


def test_trim_route_keeps_short_candidates_whole(graph):
    link = graph.links['A219AR140003']
    route = graph.route_between(link['points'][1], link['points'][-2])
    _start, goal = shapes.trim_route(route['points'], 99999.0)
    assert goal == list(route['points'][-1])


def test_summarize_reports_every_kind(graph):
    out = shapes.summarize(graph)
    assert out['straight'] == 191
    assert out['lane_right'] == 98 and out['lane_left'] == 98
    assert out['turn_left'] == 9 and out['turn_right'] == 6


# ── 좌/우 플래그가 기하와 어긋난 구간 (실측 2026-09-17) ────
#
# KIAPI 의 5차로 구간은 `right_lane_change_dst_link_idx` 가 기하적으로 **왼쪽**
# 링크를 가리킨다. 크기만 검사하던 판이 이것을 통과시켜, 20세트 배치에서 3회가
# 반대쪽 차선을 달렸다 (`runs/20260917-123204-batch-lane_relative` run 4·10·15).
# 라벨(`lane_side`)은 RIGHT_1 로 남아 있었으므로 **부호를 직접 봐야 잡힌다.**
FLIPPED = {
    'A219AR140056': ('A219AR140057', None),          # MGeo 우 -> 실제 좌
    'A219AR140058': ('A219AR140060', 'A219AR140057'),
    'A219AR140060': ('A219AR140059', 'A219AR140058'),
}


def test_lane_neighbour_ignores_the_wrong_mgeo_flag(graph):
    for link_idx, (mgeo_right, real_right) in FLIPPED.items():
        assert graph.links[link_idx]['right_dst'] == mgeo_right
        assert graph.lane_neighbour(link_idx, 'right') == real_right, link_idx


def test_lane_neighbour_never_returns_the_wrong_side(graph):
    """맵 전체에서 이웃의 부호가 요청한 쪽과 같아야 한다."""
    from eagleeye_scenario.mgeo.graph import lane_offset_median
    for side, want_left in (('right', False), ('left', True)):
        for link in graph.links.values():
            other = graph.lane_neighbour(link['idx'], side)
            if other is None:
                continue
            offset = lane_offset_median(link['points'], graph.links[other]['points'])
            assert (offset > 0) == want_left, (link['idx'], other, offset)


def test_oncoming_neighbour_is_rejected(graph):
    """`opp_traffic` 이 274개 전부 False 라 플래그로는 역주행이 걸러지지 않는다.

    실측 — `A219AR140063` 과 `A219AR140093` 은 차선 변경 이웃으로 적혀 있으면서
    진행 방향이 169도 다르다. 그 차선에 SUSPECT 를 놓으면 마주 오게 된다.
    """
    assert graph.links['A219AR140063']['right_dst'] == 'A219AR140093'
    assert graph.lane_neighbour('A219AR140063', 'right') is None
    assert graph.lane_neighbour('A219AR140093', 'left') is None


def test_every_candidate_is_on_the_requested_side(graph):
    """후보 목록이 "어느 쪽" 을 담는 계약을 지키는지."""
    from eagleeye_scenario.mgeo.graph import lane_offset_median
    for side, want_left in (('right', False), ('left', True)):
        cands = shapes.lane_pair_candidates(graph, side)
        assert cands
        for c in cands:
            base = graph.route_between(c['start'], c['goal'])
            other = graph.parallel_route(base, side)
            offset = lane_offset_median(base['points'], other['points'])
            assert (offset > 0) == want_left, (c['link'], c['lane_link'], offset)
            assert (c['offset_median'] > 0) == want_left
            # 경로 자체도 부호를 들고 있어야 기록에서 사후 확인이 된다
            assert (other['lane_offset_m'] > 0) == want_left


def test_parallel_route_reports_the_signed_offset(graph):
    link = graph.links['A219AR140003']
    base = graph.route_between(link['points'][1], link['points'][-2])
    right = graph.parallel_route(base, 'right')
    assert right['lane_offset_m'] < 0          # 우측은 음수 (좌측 양수 규약)
    left = graph.parallel_route(base, 'left')
    assert left['lane_offset_m'] > 0


# ── 주행 거리 연장 (S15P21A205-201) ────────────────────────
#
# `trim_route` 는 줄이기만 한다. 후보가 링크 하나 안이라 KIAPI 의 옆 차선 후보는
# 최장 900 m 이고, 그래서 1000 m 를 걸어도 후보 길이만 달렸다. 길이 없어서가
# 아니라 후보가 링크 하나이기 때문이다 — 이어 붙이면 길은 있다.
def test_extend_route_reaches_the_requested_distance(graph):
    cands = shapes.lane_pair_candidates(graph, 'right')
    short = [c for c in cands if c['length'] < 200.0]
    assert short, '200 m 미만 후보가 있어야 이 테스트가 뜻이 있다'

    grew = []
    for c in short:
        link = graph.links[c['link']]
        base = graph.route_between(c['start'], c['goal'])
        route, reason = shapes.extend_route(graph, link, base, 1000.0)
        assert route['length'] >= base['length'] - 0.5, (
            '%s: 늘리려다 줄었다 %.1f -> %.1f'
            % (c['link'], base['length'], route['length']))
        if route['length'] > base['length'] + shapes.EXTEND_MIN_GAIN_M:
            grew.append(c['link'])
        if reason is None:
            assert route['length'] >= 1000.0 - shapes.SHORT_TOL_M
    assert grew, '짧은 후보가 하나도 늘어나지 않았다'


def test_extend_route_stops_where_the_next_lane_ends(graph):
    """옆 차선이 끊기는 지점을 넘어가면 안 된다.

    넘어가면 SUSPECT 가 한 칸 옆이 아닌 곳을 타고도 그 run 은 '1칸 우측' 이라고
    적힌다. 같은 착오를 카탈로그에서 한 번 겪었다.
    """
    cands = shapes.lane_pair_candidates(graph, 'right')
    checked = 0
    for c in cands:
        link = graph.links[c['link']]
        base = graph.route_between(c['start'], c['goal'])

        def ok(route):
            return shapes.lane_pair_ok(graph, route, 'right', link) is not None

        route, _ = shapes.extend_route(graph, link, base, 1000.0, ok)
        if route['length'] <= base['length'] + 0.5:
            continue                     # 늘지 않았으면 볼 것이 없다
        assert ok(route), '%s: 옆 차선이 끊긴 구간까지 늘렸다' % c['link']
        checked += 1
    assert checked, '늘어난 후보가 하나도 없다'


def test_extend_route_leaves_long_candidates_alone(graph):
    """후보가 이미 충분히 길면 손대지 않는다 — 자르는 것은 `trim_route` 몫이다."""
    cands = shapes.lane_pair_candidates(graph, 'right')
    longest = cands[0]
    link = graph.links[longest['link']]
    base = graph.route_between(longest['start'], longest['goal'])
    route, reason = shapes.extend_route(graph, link, base, 100.0)
    assert route is base
    assert reason is None


def test_lane_pair_ok_matches_the_two_separate_measurements(graph):
    """한 번만 재도록 합친 값이 예전 두 함수와 같아야 한다.

    `lane_separation` 과 `lane_offset_median` 을 따로 부르면 같은
    `lane_offsets` 를 두 번 돌아 확인 한 번이 12초였다. 합치면서 값이 달라지면
    후보 목록이 조용히 바뀐다.
    """
    cands = shapes.lane_pair_candidates(graph, 'right')
    link = graph.links[cands[0]['link']]
    base = graph.route_between(cands[0]['start'], cands[0]['goal'])
    pair = shapes.lane_pair_ok(graph, base, 'right', link)
    assert pair is not None

    from eagleeye_scenario.mgeo.graph import lane_offset_median
    other = pair['route']
    assert pair['gap'] == shapes.lane_separation(base['points'], other['points'])
    assert pair['offset'] == lane_offset_median(base['points'], other['points'])


def test_extension_allows_a_narrower_pinch_than_candidate_selection(graph):
    """늘린 구간은 좁아진 지점 하나로 버리지 않는다.

    3.0 m 는 링크 하나를 재려고 잡은 값이다. 400 m 경로의 **최솟값**에 같은 수를
    쓰면 A219AR140129 처럼 2.66 m 로 잠깐 좁아지는 곳이 통째로 버려진다
    (실측 2026-09-18).
    """
    assert shapes.LANE_EXTEND_MIN_GAP_M < shapes.LANE_MIN_GAP_M

    link = graph.links['A219AR140129']
    pts = link['points']
    base = graph.route_between(pts[1], pts[-2])

    def with_gap(min_gap):
        def ok(route):
            return shapes.lane_pair_ok(graph, route, 'right', link,
                                       min_gap=min_gap) is not None
        route, _ = shapes.extend_route(graph, link, base, 400.0, ok)
        return route['length']

    strict = with_gap(shapes.LANE_MIN_GAP_M)
    loose = with_gap(shapes.LANE_EXTEND_MIN_GAP_M)
    assert loose > strict, (strict, loose)
    assert loose >= 400.0 - shapes.SHORT_TOL_M

    # **부호와 중앙값은 그대로다** — 늦춘 것은 최소 간격뿐이다.
    def ok(route):
        return shapes.lane_pair_ok(graph, route, 'right', link,
                                   min_gap=shapes.LANE_EXTEND_MIN_GAP_M) is not None
    route, _ = shapes.extend_route(graph, link, base, 400.0, ok)
    pair = shapes.lane_pair_ok(graph, route, 'right', link,
                               min_gap=shapes.LANE_EXTEND_MIN_GAP_M)
    assert pair['offset'] < 0, '우측이면 부호가 음수여야 한다'
    assert abs(pair['gap'][0] - shapes._lane_width(link)) <= shapes.LANE_WIDTH_TOL_M


# ── 이어 붙일 길 찾기 (S15P21A205-201 후속) ───────────────
#
# 여기 숫자는 R_KR_PR_Sangam_NoBuildings 실측이다 (2026-09-19). KIAPI 에서는
# 드러나지 않는다 — 링크가 길고(중앙 100 m대) 갈림길이 성글어 곧은 링크 하나만
# 골라 걸어도 대개 이어진다. Sangam 은 링크 중앙값이 40 m 이고 **차로 단위로
# 회전 전용 차선이 갈려서**, 곧은 가지 하나만 보면 회전 전용 차로로 걸어 들어가
# 막힌다.
@pytest.fixture(scope='module')
def sangam():
    return LinkGraph('R_KR_PR_Sangam_NoBuildings')


def test_corridor_backs_out_of_a_dead_end_that_the_greedy_walk_takes(sangam):
    """갈림길을 하나만 보면 막히는 자리 — 되짚으면 곧은 길로 이어진다.

    실측 — `A219AS318019` 는 곧은 가지를 따라 걷다 3칸 만에 진출로가 회전 전용
    연결로뿐인 노드에 닿아 corridor 가 85.9 m 에서 끝났다. 옆 가지로 되짚으면
    회전 없이 558 m 가 나온다.
    """
    link = sangam.links['A219AS318019']
    greedy = shapes._chain(sangam, link, 400.0, shapes.TURN_MIN_DEG, True)
    greedy_m = cumulative_length(greedy)[-1] if len(greedy) > 1 else 0.0
    assert greedy_m < 400.0, '이 링크에서 greedy 가 막히지 않으면 시험이 뜻이 없다'

    _, reach = shapes._corridor_ahead(sangam, link, 400.0)
    assert reach >= 400.0, '갈림길을 되짚으면 400 m 가 나와야 한다 (%.1f)' % reach


def test_corridor_turns_where_every_exit_turns(sangam):
    """어느 진출로나 꺾이는 자리 — 곧은 길을 고집하면 거기서 끝이다.

    실측 — `A219AS318870` 앞 4칸의 교차로는 진출로가 셋인데 **셋 다** 86~92도
    꺾이는 연결로다. 곧은 길이 없으니 갈림길을 아무리 되짚어도 158 m 고, 그래서
    run 이 400 m 요청에 240 m 만 달렸다 (사용자 보고 2026-09-19). 돌면 582 m 다.
    """
    link = sangam.links['A219AS318870']
    _, straight = shapes._corridor_ahead(sangam, link, 400.0, False)
    assert straight < 400.0, '곧은 길만으로 되면 이 시험이 뜻이 없다'
    _, turned = shapes._corridor_ahead(sangam, link, 400.0, True)
    assert turned >= 400.0, '돌면 400 m 가 나와야 한다 (%.1f)' % turned


def test_corridor_prefers_the_straight_branch(sangam):
    """곧은 가지부터 본다 — `_chain` 이 되던 자리에서는 같은 길이 나와야 한다.

    막히지 않는 자리에서까지 다른 길을 고르면 "직선 구간에서 뽑았다" 의 뜻이
    조용히 달라진다.
    """
    same = 0
    for idx, link in list(sangam.links.items())[:400]:
        greedy = shapes._chain(sangam, link, 300.0, shapes.TURN_MIN_DEG, True)
        if len(greedy) < 2 or cumulative_length(greedy)[-1] < 300.0:
            continue                     # greedy 가 막힌 자리는 볼 것이 없다
        pts, _ = shapes._corridor_ahead(sangam, link, 300.0)
        assert [p[:2] for p in pts[:len(greedy)]] == [p[:2] for p in greedy], (
            '%s: greedy 가 되는데 다른 길로 갔다' % idx)
        same += 1
    assert same, 'greedy 가 되는 링크가 하나도 없었다'


def test_turning_is_only_used_when_the_straight_road_runs_out(sangam):
    """회전은 곧은 길이 모자랄 때만 쓴다.

    돌아가는 가지를 먼저 골라 놓고 `accept` 에 거절당해 물러서면, 회전을 아예
    막던 때보다 오히려 짧아진다.
    """
    checked = 0
    for c in shapes.lane_pair_candidates(sangam, 'right')[:60]:
        link = sangam.links[c['link']]
        _, straight_m = shapes._corridor_ahead(sangam, link, 400.0, False)
        if straight_m < 400.0:
            continue                     # 곧은 길이 모자란 자리는 볼 것이 없다
        base = sangam.route_between(c['start'], c['goal'])
        straight, _ = shapes.extend_route(sangam, link, base, 400.0)
        turned, _ = shapes.extend_route(sangam, link, base, 400.0,
                                        allow_turn=True)
        assert turned['length'] == straight['length'], (
            '%s: 곧은 길로 되는데 도는 길을 골랐다' % c['id'])
        checked += 1
    assert checked, '곧은 길만으로 400 m 가 되는 후보가 하나도 없었다'


def test_lane_drive_may_turn_but_straight_drive_may_not(sangam):
    """"곧게 달린다" 가 정체성인 유형만 회전을 막는다.

    차선 주행이 정하는 것은 SUSPECT 가 어느 차선에 있는가이지 길이 곧은가가
    아니다. 막아 두면 쓸 수 있는 장소만 까닭 없이 준다.
    """
    assert kinds.get('LANE_RELATIVE').EXTEND_ALLOW_TURN is True
    assert kinds.get('STRAIGHT').EXTEND_ALLOW_TURN is False


def test_the_reported_run_now_reaches_its_requested_distance(sangam):
    """사용자가 보고한 그 run — 400 m 요청에 240 m 만 달렸다 (2026-09-19)."""
    kind = kinds.get('LANE_RELATIVE')
    cands = shapes.lane_pair_candidates(sangam, 'right')
    picked = [c for c in cands if c['id'] == 'A219AS318870@0']
    assert picked, '후보 목록에서 그 자리가 사라졌다'
    drive = kind.drive_plan(sangam, {'location': picked[0], 'drive_m': 400.0,
                                     'lane_side': 'SAME'})
    assert drive['drive_short_reason'] is None, drive
    assert drive['drive_reached_m'] >= 400.0 - shapes.SHORT_TOL_M


# ── 후보는 "출발점" 이다 (S15P21A205-201) ──────────────────
def test_candidates_slide_the_start_within_a_link(graph):
    """긴 링크 하나가 출발점 여러 개를 낳는다.

    예전에는 링크 하나에 후보 하나였다. 후보가 곧 주행 구간이던 시절의 규칙인데,
    `extend_route` 가 모자란 만큼 이어 붙이는 지금은 쓸 수 있는 장소를 까닭 없이
    줄이기만 한다.
    """
    cands = shapes.lane_pair_candidates(graph, 'right')
    by_link = {}
    for c in cands:
        by_link.setdefault(c['link'], []).append(c)

    many = [v for v in by_link.values() if len(v) > 1]
    assert many, '출발점이 여러 개인 링크가 없다'

    # id 는 후보마다 달라야 한다 — 미리보기 캐시가 이것으로 묶는다
    assert len({c['id'] for c in cands}) == len(cands)

    for group in many:
        offsets = sorted(c['start_s'] for c in group)
        gaps = [b - a for a, b in zip(offsets, offsets[1:])]
        # 간격은 설정값 언저리다 (링크 점 간격만큼 어긋난다)
        assert all(abs(gk - shapes.CANDIDATE_START_STEP_M) < 15.0 for gk in gaps), gaps


def test_no_candidate_is_shorter_than_the_floor(graph):
    """연장이 막혀도 run 이 바닥만큼은 달려야 한다.

    바닥을 `drive_m` 으로 고를 수 있는 최솟값(60 m)에 맞춘 까닭이다. 링크 끝에
    20 m 짜리 후보가 생기면 그 run 은 20 m 만 달린다.
    """
    for side in ('right', 'left'):
        for c in shapes.lane_pair_candidates(graph, side):
            assert c['length'] >= shapes.LANE_MIN_LENGTH_M - 1.0, c
    for c in shapes.straight_candidates(graph):
        assert c['length'] >= shapes.STRAIGHT_MIN_M - 1.0, c
