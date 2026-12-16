"""lane_index — 위치 → 같은 방향 차로 후보 · 옆 거리 · 반폭 · 흰 점선 · 제한속도 · 링크 이어짐.

가짜 MGeo 맵(동쪽 2차로 + 서쪽 1차로 + 차선 없는 링크)을 임시 디렉터리에 만들어 본다.

    y 9.0  ───── BW 흰 실선
    y 7.2  ◀──── W (서쪽, 제한속도 없음)
    y 5.4  ───── BY 황색 실선
    y 3.6  ────▶ L
    y 1.8  - - - BM 흰 점선
    y 0.0  ────▶ A (0~100) ──▶ B (100~150, 50 km/h)
    y -1.8 ───── BR 흰 실선
"""

import json
import math

import pytest

from eagleeye_common.lane_index import LaneIndex, lane_crossable

LIMIT_60 = 60.0 / 3.6


def _pts(x0, y0, x1, y1, n):
    return [[x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n, 0.0] for k in range(n + 1)]


def _link(idx, pts, a, b, left=None, right=None, speed='60'):
    return {'idx': idx, 'points': pts, 'from_node_idx': a, 'to_node_idx': b,
            'lane_mark_left': left or [], 'lane_mark_right': right or [], 'max_speed': speed}


def _bound(idx, pts, shape, color):
    return {'idx': idx, 'points': pts, 'lane_shape': [shape], 'lane_color': [color]}


@pytest.fixture
def index(tmp_path):
    links = [
        _link('A', _pts(0, 0, 100, 0, 100), 'N0', 'N1', ['BM'], ['BR']),
        _link('B', _pts(100, 0, 150, 0, 50), 'N1', 'N2', ['BM2'], ['BR2'], speed='50'),
        _link('L', _pts(0, 3.6, 100, 3.6, 100), 'N3', 'N4', ['BY'], ['BM']),
        _link('W', _pts(100, 7.2, 0, 7.2, 100), 'N5', 'N6', ['BY'], ['BW'], speed=None),
        _link('J', _pts(0, 20, 30, 20, 30), 'N7', 'N8'),
        _link('F', _pts(0, 40, 50, 40, 50), 'N9', 'N10', ['BF'], []),
        _link('G', _pts(0, 60, 50, 60, 50), 'N11', 'N12'),                 # 차선 목록이 비었다
    ]
    bounds = [
        _bound('BM', _pts(0, 1.8, 100, 1.8, 100), 'Broken', 'white'),
        _bound('BR', _pts(0, -1.8, 100, -1.8, 100), 'Solid', 'white'),
        _bound('BM2', _pts(100, 1.8, 150, 1.8, 50), 'Broken', 'white'),
        _bound('BR2', _pts(100, -1.8, 150, -1.8, 50), 'Solid', 'white'),
        _bound('BY', _pts(0, 5.4, 100, 5.4, 100), 'Solid', 'yellow'),
        _bound('BW', _pts(100, 9.0, 0, 9.0, 100), 'Solid', 'white'),
        _bound('BF', _pts(0, 45, 50, 45, 50), 'Solid', 'white'),
        _bound('BX', _pts(0, 1.2, 40, 1.2, 40), 'Solid', 'white'),          # A 에 적히지 않은 더 가까운 선 — x 0~40
        _bound('BS', _pts(60, -1.8, 60, 1.8, 4), 'Solid', 'white'),         # A 를 가로지르는 정지선
        _bound('BG1', _pts(0, 61.7, 50, 61.7, 50), 'Broken', 'undefined'),   # G 에 적히지 않은 좌우 차선
        _bound('BG2', _pts(0, 58.3, 50, 58.3, 50), 'Solid', 'white'),
    ]
    (tmp_path / 'link_set.json').write_text(json.dumps(links), encoding='utf-8')
    (tmp_path / 'lane_boundary_set.json').write_text(json.dumps(bounds), encoding='utf-8')
    return LaneIndex(str(tmp_path))


def test_nearest_same_direction_lane_comes_first(index):
    own, other = index.candidates(50.0, 0.5, 0.0)
    assert own.link == 'A' and math.isclose(own.lateral, 0.5) and math.isclose(own.s, 50.0)
    assert math.isclose(own.heading, 0.0, abs_tol=1e-9) and math.isclose(own.limit, LIMIT_60)
    assert math.isclose(own.left_half, 1.8) and math.isclose(own.right_half, 1.8) and own.marked
    assert own.left_crossable and not own.right_crossable
    assert other.link == 'L' and math.isclose(other.lateral, -3.1)
    assert other.right_crossable and not other.left_crossable      # 황색 실선은 넘는 선이 아니다
    assert own.half(1) == own.left_half and own.crossable(-1) is False


def test_heading_filter_keeps_only_matching_direction(index):
    assert [p.link for p in index.candidates(50.0, 5.9, 0.0)] == ['L']
    (west,) = index.candidates(50.0, 5.9, math.pi)
    assert west.link == 'W' and math.isclose(west.lateral, 1.3)     # 서쪽으로 가면 y 가 작은 쪽이 왼쪽
    assert math.isclose(west.left_half, 1.8) and not west.left_crossable
    assert west.limit is None
    assert [p.link for p in index.candidates(50.0, 5.9)] == ['W', 'L']


def test_half_is_unknown_without_marks_or_when_too_far(index):
    (j,) = index.candidates(10.0, 20.3, 0.0)
    assert j.link == 'J' and j.left_half is None and j.right_half is None and not j.marked
    (f,) = index.candidates(10.0, 40.0, 0.0)
    assert f.left_half is None and not f.marked                     # 5 m 떨어진 차선은 이 차로 차선이 아니다


def test_listed_line_wins_then_nearest_parallel_line(index):
    (a,) = [p for p in index.candidates(20.0, 0.0, 0.0) if p.link == 'A']
    assert math.isclose(a.left_half, 1.8)                             # 적힌 BM — 더 가까운 BX(1.2 m) 보다 먼저
    (g,) = index.candidates(25.0, 60.0, 0.0)
    assert math.isclose(g.left_half, 1.7) and math.isclose(g.right_half, 1.7)
    assert g.left_crossable and not g.right_crossable                 # 색 미정 점선은 넘어도 되는 선
    (a60,) = [p for p in index.candidates(60.0, 0.0, 0.0) if p.link == 'A']
    assert math.isclose(a60.left_half, 1.8) and math.isclose(a60.right_half, 1.8)   # 가로지르는 정지선은 보지 않는다


def test_link_end_hands_over_to_next_link(index):
    assert {p.link for p in index.candidates(100.6, 0.2, 0.0)} >= {'A', 'B'}
    near = index.candidates(103.0, 0.2, 0.0)
    assert 'A' not in [p.link for p in near]
    b = next(p for p in near if p.link == 'B')
    assert math.isclose(b.s, 3.0) and math.isclose(b.limit, 50.0 / 3.6) and b.marked


def test_connected_follows_links_both_ways(index):
    assert index.connected('A', 'A') and index.connected('A', 'B') and index.connected('B', 'A')
    assert not index.connected('A', 'L') and not index.connected('L', 'W')


def test_crossable_is_single_white_or_undefined_broken_line():
    assert lane_crossable({'lane_shape': ['Broken'], 'lane_color': ['white']})
    assert lane_crossable({'lane_shape': ['Broken'], 'lane_color': ['undefined']})
    assert not lane_crossable({'lane_shape': ['Broken'], 'lane_color': ['yellow']})
    assert not lane_crossable({'lane_shape': ['Solid Broken'], 'lane_color': ['white']})
    assert not lane_crossable({'lane_shape': ['Broken', 'Broken'], 'lane_color': ['white', 'white']})


def test_no_boundary_file_means_unmarked(tmp_path):
    links = [_link('A', _pts(0, 0, 100, 0, 100), 'N0', 'N1', ['BM'], ['BR'])]
    (tmp_path / 'link_set.json').write_text(json.dumps(links), encoding='utf-8')
    (a,) = LaneIndex(str(tmp_path)).candidates(50.0, 0.0, 0.0)
    assert not a.marked and not a.left_crossable
