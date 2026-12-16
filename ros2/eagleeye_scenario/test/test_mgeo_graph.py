# -*- coding: utf-8 -*-
"""MGeo 그래프 회귀 테스트 — 시뮬레이터도 ROS 도 필요 없다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_mgeo_graph.py -v

기대값의 출처는 둘이다. 추측한 숫자는 하나도 없다.
  · reference/morai_standard/README.md      KIAPI 경로 실측표
  · tools/morai-grpc-tester/scenarios/       collect_suspect 가 쓰는 좌표와 링크
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo.graph import (  # noqa: E402
    KNOWN_ROUTES, REACHABLE_CACHE, LinkGraph, MGeoError, heading_at,
    polyline_length, resample, resample_labeled,
)

SPAWN_XY = (666.38, -1021.31)      # collect_suspect 스폰 (S15P21A205-47)
STOP_XY = (413.97, -814.47)        # collect_suspect 정차점


@pytest.fixture(scope='module')
def graph():
    try:
        return LinkGraph('R_KR_PG_KIAPI')
    except MGeoError as exc:
        pytest.skip('MGeo 데이터를 찾을 수 없다: %s' % exc)


def test_map_size(graph):
    """2026-09-14 실측. 맵을 갱신하면 이 숫자가 바뀌고 경로 파일도 다시 만들어야 한다."""
    assert len(graph.links) == 274
    assert len(graph.nodes) == 270
    assert sum(len(l['points']) for l in graph.links.values()) == 12332


@pytest.mark.parametrize('label,start,end,n_link,length,n_point,gap', KNOWN_ROUTES)
def test_known_routes(graph, label, start, end, n_link, length, n_point, gap):
    """morai_standard README 의 실측 경로를 그대로 재현하는지."""
    route = graph.shortest_path(start, end, close_loop=True, point_spacing=0.5)
    assert len(route['link_path']) == n_link
    assert route['length'] == pytest.approx(length, abs=1.0)
    assert len(route['raw_points']) == n_point
    assert route['gap'] == pytest.approx(gap, abs=0.1)


def test_resample_spacing(graph):
    """재샘플링이 실제로 0.5 m 등간격을 만드는지. pure pursuit 가 이걸 전제한다."""
    route = graph.shortest_path('A119AR140249', 'A119AR140241',
                                close_loop=True, point_spacing=0.5)
    pts = route['points']
    steps = [math.dist(pts[i - 1], pts[i]) for i in range(1, len(pts))]
    assert max(steps) <= 0.51
    assert sum(steps) / len(steps) == pytest.approx(0.5, abs=0.01)


def test_same_node_rejected(graph):
    """start == end 는 빈 경로가 된다. 조용히 넘기지 말고 끊어야 한다."""
    with pytest.raises(MGeoError, match='같은 노드'):
        graph.shortest_path('A119AR140249', 'A119AR140249')


def test_unreachable_is_reported_not_guessed(graph):
    """도달 불가를 엉뚱한 경로로 메우지 않는지.

    A219AR140196(검증된 스폰 링크) 끝에서 A219AR140014(정차 링크) 로는 갈 수
    없다. scenarios/README.md 가 같은 사실을 기록하고 있다 — 그래서 그 시나리오는
    마지막 링크를 역방향으로 탄다.
    """
    src = graph.links['A219AR140196']
    dst = graph.links['A219AR140014']
    assert dst['from'] not in graph.reachable_from(src['to'])
    with pytest.raises(MGeoError, match='가는 길이 없다'):
        graph.shortest_path(src['to'], dst['from'])


def test_kiapi_is_fragmented(graph):
    """스폰 링크는 짧은 막다른 가지다. 화면이 이걸 알려줘야 한다."""
    reach = graph.reachable_from(graph.links['A219AR140196']['to'])
    assert len(reach) == 13
    wide = graph.reachable_from(graph.links['A219AR140192']['to'])
    assert len(wide) == 104


def test_route_between_starts_at_the_click(graph):
    """경로가 클릭 지점에서 시작하는지. 노드로만 스냅하면 링크 시작점까지 밀린다."""
    route = graph.route_between(SPAWN_XY, STOP_XY)
    start = route['points'][0]
    goal = route['points'][-1]
    assert math.dist(start, SPAWN_XY) < 5.0
    assert math.dist(goal, STOP_XY) < 1.5
    assert route['length'] > 0


def test_route_between_picks_a_connected_lane(graph):
    """가장 가까운 링크가 막다른 가지면 옆 차로를 고르는지.

    (666.38, -1021.31) 최근접은 1.08 m 의 A219AR140197 인데 그 끝에서는
    정차점으로 갈 수 없다. 후보를 하나만 보면 여기서 실패한다.
    """
    nearest = graph.nearest_links(*SPAWN_XY, k=1)[0]
    assert nearest[0] == 'A219AR140197'
    route = graph.route_between(SPAWN_XY, STOP_XY)
    assert route['start']['link'] != 'A219AR140197'
    assert route['link_path'][-1] == 'A219AR140014'


def test_route_between_same_link_forward(graph):
    """같은 링크 위에서 앞으로 가는 경우는 탐색 없이 잘라 쓴다.

    점이 가장 많은 링크를 고른다. 링크마다 점 수가 크게 달라(KIAPI 는 몇 점짜리
    짧은 링크가 많다) 번호를 박아 두면 맵이 바뀔 때 IndexError 로 깨진다.
    """
    link = max(graph.links.values(), key=lambda l: len(l['points']))
    n = len(link['points'])
    i, j = n // 4, n * 3 // 4
    route = graph.route_between(link['points'][i], link['points'][j])
    assert route['link_path'] == [link['idx']]
    assert route['length'] == pytest.approx(
        polyline_length(link['points'][i:j + 1]), abs=0.01)


def test_route_between_off_road(graph):
    with pytest.raises(MGeoError, match='링크가 없다'):
        graph.route_between((50000.0, 50000.0), STOP_XY)


def test_heading_matches_spawn_yaw(graph):
    """링크 진행 방향이 검증된 스폰 yaw 와 맞는지.

    S15P21A205-47 의 스폰 자세는 yaw 131.932 도이고, scenarios/README.md 는
    그 지점 링크 heading 140.62 도와 8.7 도 안에서 일치한다고 기록한다.
    차량 배치에 이 값을 그대로 쓰므로 규약이 어긋나면 여기서 잡힌다.
    """
    snapped = graph.snap(*SPAWN_XY)
    assert snapped['link'] == 'A219AR140197'
    link = graph.links['A219AR140196']
    i = min(range(len(link['points'])),
            key=lambda j: math.dist(link['points'][j], SPAWN_XY))
    assert abs(heading_at(link['points'], i) - 140.62) < 9.0


def test_resample_keeps_endpoints():
    pts = [[0.0, 0.0], [10.0, 0.0], [10.0, 7.3]]
    out = resample(pts, 0.5)
    assert out[0] == [0.0, 0.0]
    assert math.dist(out[-1], [10.0, 7.3]) < 0.5


# ── 경로점별 링크 꼬리표 ────────────────────────────────────
#
# 회피(lattice)가 차선 변경 허가와 차선 폭을 읽는 유일한 통로다. 한 칸만 밀려도
# 엉뚱한 링크의 허가를 보고 갈 수 없는 방향으로 나가는데, 증상이 조용하다.
def test_label_count_matches_point_count(graph):
    route = graph.shortest_path('A119AR140249', 'A119AR140241',
                                close_loop=True, point_spacing=0.5)
    assert len(route['link_of_point']) == len(route['points'])


def test_labels_survive_resampling(graph):
    """재샘플링 전후 모두 길이가 맞아야 한다. 새 점도 꼬리표를 물려받는다."""
    raw = graph.shortest_path('A119AR140249', 'A119AR140241', close_loop=True)
    fine = graph.shortest_path('A119AR140249', 'A119AR140241',
                               close_loop=True, point_spacing=0.5)
    assert len(raw['link_of_point']) == len(raw['points'])
    assert len(fine['link_of_point']) == len(fine['points'])
    assert len(fine['points']) > len(raw['points'])


def test_labels_are_links_on_the_path(graph):
    """꼬리표는 전부 그 경로가 지나는 링크여야 한다."""
    route = graph.shortest_path('A119AR140249', 'A119AR140241',
                                close_loop=True, point_spacing=0.5)
    allowed = set(route['link_path'])
    allowed.add(graph.link_between('A119AR140241', 'A119AR140249')['idx'])
    assert set(route['link_of_point']) <= allowed


def _distance_to_link(graph, pt, link_idx):
    """점에서 링크 폴리라인까지의 최단 거리.

    **꼭짓점까지 재면 안 된다.** MGeo 원본은 2.36 m/점이라 0.5 m 로 재샘플링한
    점은 꼭짓점에서 1.18 m 까지 떨어질 수 있다. 선분까지의 수직 거리를 재야
    꼬리표가 맞는지 판정할 수 있다.
    """
    pts = graph.links[link_idx]['points']
    best = float('inf')
    for a, b in zip(pts, pts[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        seg = dx * dx + dy * dy
        if seg <= 0.0:
            best = min(best, math.dist(pt, a[:2]))
            continue
        t = ((pt[0] - a[0]) * dx + (pt[1] - a[1]) * dy) / seg
        t = max(0.0, min(1.0, t))
        best = min(best, math.dist(pt, (a[0] + dx * t, a[1] + dy * t)))
    return best


def test_label_points_lie_on_their_own_link(graph):
    """각 점이 제 꼬리표 링크 위에 있는지 좌표로 확인한다.

    길이만 맞고 순서가 밀리는 경우를 잡는다. 나란한 차로가 3.5 m 간격이라
    그 절반을 넘으면 옆 차선을 가리키는 것이다.

    실측 (2026-09-15, 7384점) — 평균 0.0019 m · 최대 1.520 m · 0.5 m 초과 12점.
    초과분은 전부 링크 이음매다. 재샘플링한 점이 두 링크 사이에 떨어지면 가까운
    쪽 꼬리표를 물려받는데, 꺾이는 모서리에서는 그 링크의 폴리라인에서 벗어난다.
    `LaneMap.window` 가 국소 경로 전체에 AND 를 내므로 한 점의 오차는 흡수된다.
    """
    route = graph.shortest_path('A119AR140249', 'A119AR140241',
                                close_loop=True, point_spacing=0.5)
    worst = 0.0
    for pt, link_idx in zip(route['points'], route['link_of_point']):
        worst = max(worst, _distance_to_link(graph, pt, link_idx))
    assert worst < 1.75, '점이 제 링크에서 %.2f m 떨어져 있다' % worst


def test_route_between_carries_labels(graph):
    """클릭 두 점으로 만든 경로에도 꼬리표가 붙는다. 링크를 잘라 쓰는 경로다."""
    link = graph.links['A219AR140001']
    start = link['points'][10][:2]
    goal = link['points'][-10][:2]
    route = graph.route_between(start, goal, point_spacing=0.5)
    assert len(route['link_of_point']) == len(route['points'])
    for pt, link_idx in zip(route['points'], route['link_of_point']):
        assert _distance_to_link(graph, pt, link_idx) < 1.75


def test_mismatched_labels_are_rejected():
    """길이가 어긋나면 조용히 넘기지 않고 죽는다."""
    with pytest.raises(MGeoError):
        resample_labeled([[0, 0], [1, 0], [2, 0]], 0.5, ['a', 'b'])


# ── 좌표 색인 (S15P21A205-206) ─────────────────────────────
#
# 격자로 훑을 점을 줄였다. **답이 달라지면 안 된다** — 이 함수가 고르는 링크가
# 곧 run 이 달리는 길이다. 그래서 전수로 훑는 옛 계산을 여기 그대로 두고 대조한다.
def _brute_nearest_links(graph, x, y, k=6, max_distance=30.0):
    """격자를 넣기 전의 계산. 기대값이 아니라 **기준**이다."""
    best = {}
    for link in graph.links.values():
        for i, p in enumerate(link['points']):
            d = math.hypot(p[0] - x, p[1] - y)
            cur = best.get(link['idx'])
            if cur is None or d < cur[1]:
                best[link['idx']] = (i, d)
    found = [(idx, i, d) for idx, (i, d) in best.items() if d <= max_distance]
    found.sort(key=lambda t: t[2])
    return found[:k]


def _brute_nearest_link(graph, x, y):
    best = (None, 0, float('inf'))
    for link in graph.links.values():
        for i, p in enumerate(link['points']):
            d = math.hypot(p[0] - x, p[1] - y)
            if d < best[2]:
                best = (link['idx'], i, d)
    return best


def _probe_points(graph, seed=7, n=120):
    """링크 위와 그 언저리 — 실제로 스냅이 불리는 자리들."""
    import random
    rng = random.Random(seed)
    links = list(graph.links.values())
    out = []
    for _ in range(n):
        p = rng.choice(rng.choice(links)['points'])
        out.append((p[0] + rng.uniform(-6, 6), p[1] + rng.uniform(-6, 6)))
    return out


def test_grid_index_matches_the_full_scan(graph):
    """격자와 전수 스캔이 같은 답을 내는지 — 같은 거리에서의 순서까지."""
    for x, y in _probe_points(graph):
        assert graph.nearest_links(x, y) == _brute_nearest_links(graph, x, y)
        assert graph.nearest_link(x, y) == _brute_nearest_link(graph, x, y)


def test_grid_index_matches_far_from_any_road(graph):
    """도로에서 멀리 떨어진 곳 — `nearest_link` 는 거리 제한이 없다.

    격자를 넓혀 가다 멈추는 조건이 틀리면 여기서 드러난다. 사각형 모서리 너머에
    더 가까운 점이 남아 있는데도 멈추면 답이 달라진다.
    """
    x0, y0, x1, y1 = graph.bounds()
    far = [(x0 - 500.0, y0 - 500.0), (x1 + 900.0, y1 + 400.0),
           ((x0 + x1) / 2, y1 + 2000.0), (x0 - 50.0, (y0 + y1) / 2)]
    for x, y in far:
        assert graph.nearest_link(x, y) == _brute_nearest_link(graph, x, y)
        # 30 m 안에는 아무것도 없다 — 빈 목록이어야 한다
        assert graph.nearest_links(x, y) == _brute_nearest_links(graph, x, y)


def test_reachable_cache_returns_the_same_answer(graph):
    """기억해 둔 답이 다시 계산한 것과 같은지, 그리고 상한을 지키는지."""
    nodes = [n for n in graph.nodes if graph.out_links.get(n)]
    first = {n: set(graph.reachable_from(n)) for n in nodes[:40]}
    for n, want in first.items():
        assert graph.reachable_from(n) == want

    # 상한을 넘겨도 답이 맞아야 한다 — 밀려난 것은 다시 계산될 뿐이다
    for n in nodes:
        graph.reachable_from(n)
    assert len(graph._reachable) <= REACHABLE_CACHE
    for n, want in first.items():
        assert graph.reachable_from(n) == want


def test_grid_index_matches_the_full_scan_on_a_big_map():
    """큰 맵에서도 같은 답인지 — 이 색인이 존재하는 까닭이 큰 맵이다.

    KIAPI 는 점이 12,332개라 격자를 안 써도 빨랐다. 색인이 실제로 일하는 것은
    Sangam(268,538점)이고, 칸당 점 수도 거기서 달라진다.
    """
    try:
        big = LinkGraph('R_KR_PR_Sangam_NoBuildings')
    except MGeoError as exc:
        pytest.skip('Sangam 맵을 찾을 수 없다: %s' % exc)
    for x, y in _probe_points(big, seed=11, n=20):
        assert big.nearest_links(x, y) == _brute_nearest_links(big, x, y)
        assert big.nearest_link(x, y) == _brute_nearest_link(big, x, y)
