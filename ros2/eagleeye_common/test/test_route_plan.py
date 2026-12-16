"""route.plan_route — 제어·판단·기록기가 같은 경로를 얻는 한 곳.

맵 데이터(192MB)는 리포에 없어서, 한 변 100 m 정사각형 순환 링크 4개짜리 가짜
MGeo 맵을 임시 디렉터리에 만들어 본다.
"""

import json
import math
import os

import pytest

from eagleeye_common.route import (LinkMap, RouteError, describe_route, nearest_offset, plan_route,
                                   seam_problem)

MAP = 'SQUARE'
CORNERS = [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0), (0.0, 100.0)]


def _link(idx, a, b):
    (ax, ay), (bx, by) = CORNERS[a], CORNERS[b]
    points = [[ax + (bx - ax) * k / 100, ay + (by - ay) * k / 100, 0.0] for k in range(101)]
    return {'idx': idx, 'points': points, 'from_node_idx': f'N{a}', 'to_node_idx': f'N{b}'}


@pytest.fixture
def mgeo_dir(tmp_path):
    folder = tmp_path / MAP
    folder.mkdir()
    links = [_link(f'L{i}', i, (i + 1) % 4) for i in range(4)]
    (folder / 'link_set.json').write_text(json.dumps(links), encoding='utf-8')
    return str(tmp_path)


def test_start_link_parameter_wins_over_pose(mgeo_dir):
    points, info = plan_route(MAP, mgeo_dir, start_link='L2', pose=(50.0, 0.5, 0.0))
    assert info['start_link'] == 'L2'
    assert info['link_source'] == 'start_link'
    assert info['closed'] and info['links'] == 4
    assert math.isclose(info['meters'], 400.0)
    assert points[0] == pytest.approx((100.0, 100.0))


def test_pose_picks_link_matching_heading(mgeo_dir):
    _, info = plan_route(MAP, mgeo_dir, pose=(50.0, 0.5, 0.0))
    assert (info['start_link'], info['link_source']) == ('L0', 'pose')


def test_same_link_gives_same_points_for_every_caller(mgeo_dir):
    by_param, _ = plan_route(MAP, mgeo_dir, start_link='L0')
    by_pose, _ = plan_route(MAP, mgeo_dir, pose=(50.0, 0.5, 0.0))
    assert by_param == by_pose


def test_no_matching_link_returns_none(mgeo_dir):
    # 반대 방향(180°)이면 L0 는 방향이 안 맞고, 다른 변은 반경 25 m 밖이다
    assert plan_route(MAP, mgeo_dir, pose=(50.0, 0.5, 180.0)) is None


def test_nothing_to_start_from_returns_none(mgeo_dir):
    assert plan_route(MAP, mgeo_dir) is None


def test_loop_search_stops_after_bounded_branching():
    # A layered graph has exponentially many paths but no route back to start.
    graph = {'start': ['0-0', '0-1', '0-2']}
    for layer in range(12):
        for branch in range(3):
            graph[f'{layer}-{branch}'] = [f'{layer + 1}-{next_branch}'
                                          for next_branch in range(3)]
    lm = LinkMap.__new__(LinkMap)
    lm.L = {'start': {}}
    visits = []

    def successors(link_id, _limit):
        visits.append(link_id)
        return graph.get(link_id, [])

    lm.successors = successors
    assert lm.find_loop('start', max_steps=30) is None
    # Current develop shares one budget across both searches.
    assert len(visits) <= 30
    assert lm.last_capped


def test_unknown_link_and_missing_map_raise_route_error(mgeo_dir, tmp_path):
    with pytest.raises(RouteError):
        plan_route(MAP, mgeo_dir, start_link='NOPE')
    with pytest.raises(RouteError):
        plan_route(MAP, str(tmp_path / 'no_such_dir'), start_link='L0')


def test_describe_and_seam_problem(mgeo_dir):
    points, info = plan_route(MAP, mgeo_dir, start_link='L0')
    text = describe_route(points, info)
    assert '순환' in text and 'L0(파라미터)' in text and '400 m' in text
    assert seam_problem(info) is None                       # 모서리 90° 는 허용
    assert '175°' in seam_problem(dict(info, max_turn_deg=175.0, max_turn_at=('A', 'B')))


def test_route_carries_signal_spans(mgeo_dir):
    # 정사각형 맵은 related_signal 이 없고 네 변이 곧아 방향지시 구간이 없다 — 모서리 90° 는 차선 변경이 아니다
    _, info = plan_route(MAP, mgeo_dir, start_link='L0')
    assert info['signal_spans'] == []


def test_route_carries_stop_lines_where_signalled_links_start(mgeo_dir):
    _, info = plan_route(MAP, mgeo_dir, start_link='L0')
    assert info['stop_lines'] == []                          # 신호 파일이 없으면 정지선도 없다
    with open(os.path.join(mgeo_dir, MAP, 'traffic_light_set.json'), 'w', encoding='utf-8') as f:
        json.dump([{'idx': 'C1', 'type': 'car', 'link_id_list': ['L2']}], f)
    _, info = plan_route(MAP, mgeo_dir, start_link='L0')
    assert [(s.light_id, s.link_id, s.turn) for s in info['stop_lines']] == [('C1', 'L2', '')]
    assert info['stop_lines'][0].s == pytest.approx(200.0)


def test_nearest_offset_wraps_on_closed_loop(mgeo_dir):
    points, _ = plan_route(MAP, mgeo_dir, start_link='L0')
    last = len(points) - 1
    # 끝 인덱스 근처 hint 에서 시작점 너머 2 m 로 가도 거짓 이탈 없이 앞쪽 인덱스를 잡는다
    idx, dist = nearest_offset(points, 2.0, 0.3, hint=last, closed=True)
    assert idx < 10 and dist == pytest.approx(0.3)


def test_nearest_offset_relocates_after_jump():
    # 오가는 두 구간이 16 m 떨어진 순환 코스 — 윗 구간 hint 에서 아랫 구간 가운데로 순간이동하면
    # 창 안의 윗 구간(16 m)에 붙지 않고 아랫 구간(0 m)을 잡는다(2026-09-25 K-City 재배치 뒤 이탈 ABORT).
    out = [(i * 0.5, 0.0) for i in range(401)]
    up = [(200.0, j * 0.5) for j in range(1, 32)]
    back = [(200.0 - i * 0.5, 16.0) for i in range(401)]
    down = [(0.0, 16.0 - j * 0.5) for j in range(1, 32)]
    points = out + up + back + down
    hint = len(out) + len(up)                   # (200, 16)
    idx, dist = nearest_offset(points, 100.0, 0.0, hint=hint, closed=True)
    assert idx == 200 and dist == pytest.approx(0.0)
    # 주행 중(hint 옆 1 m)에는 그대로 창 안에서 찾는다
    idx, dist = nearest_offset(points, 199.0, 16.3, hint=hint, closed=True)
    assert abs(idx - (hint + 2)) <= 1 and dist == pytest.approx(0.3)
