"""lane_spans — MGeo 옆 차로 · 흰색 점선 · 웨이포인트별 옆 거리 → 차선 변경 가능 구간. ROS 없이 본다(S15P21A205-129)."""

import json
import math

import pytest

from eagleeye_common.lane_spans import crossable, lane_spans, signed_offsets, summarize

SPACING = 0.5


class _Links:
    """route.LinkMap 에서 lane_spans 가 쓰는 것(L · length)만. 길이는 링크에 적어 둔다."""

    def __init__(self, links):
        self.L = {link['idx']: link for link in links}

    def length(self, lid):
        return self.L[lid]['length']


def _line(x0, x1, y, step=0.25):
    count = int(round((x1 - x0) / step))
    return [[x0 + (x1 - x0) * k / count, y, 0.0] for k in range(count + 1)]


def _straight_route(length):
    return [(i * SPACING, 0.0) for i in range(int(round(length / SPACING)) + 1)]


def _map(tmp_path, bounds):
    (tmp_path / 'lane_boundary_set.json').write_text(json.dumps(bounds), encoding='utf-8')
    return str(tmp_path)


WHITE_DASH = {'idx': 'B1', 'lane_shape': ['Broken'], 'lane_color': ['white']}
WHITE_SOLID = {'idx': 'B2', 'lane_shape': ['Solid'], 'lane_color': ['white']}
BLUE_DASH = {'idx': 'B3', 'lane_shape': ['Broken'], 'lane_color': ['blue']}
DOUBLE = {'idx': 'B4', 'lane_shape': ['Solid Broken'], 'lane_color': ['white']}


def _left(idx, length, dst, mark='B1'):
    return {'idx': idx, 'length': length, 'can_move_left_lane': True,
            'left_lane_change_dst_link_idx': dst, 'lane_mark_left': [mark]}


def test_only_white_broken_lines_are_crossable():
    bounds = {b['idx']: b for b in (WHITE_DASH, WHITE_SOLID, BLUE_DASH, DOUBLE)}
    assert crossable(bounds, ['B1']) and crossable(bounds, 'B1')
    for ids in (['B2'], ['B3'], ['B4'], ['B1', 'B2'], [], None, ['NOPE']):
        assert not crossable(bounds, ids), ids


def test_signed_offset_is_left_positive_and_none_past_the_lane_end():
    route = _straight_route(100.0)
    left = signed_offsets(route, range(len(route)), _line(0.0, 60.0, 3.2), closed=False)
    assert left[0] == pytest.approx(3.2) and left[120] == pytest.approx(3.2)     # x 0 · 60 m
    assert left[123] is None                                                     # 링크 끝 1.5 m 너머
    right = signed_offsets(route, [10], _line(0.0, 60.0, -2.9), closed=False)
    assert right[0] == pytest.approx(-2.9)


def test_spans_need_can_move_dst_link_and_white_broken_line(tmp_path):
    folder = _map(tmp_path, [WHITE_DASH, WHITE_SOLID])
    links = _Links([
        _left('A', 100.0, 'AL'), _left('B', 50.0, 'BL'),
        _left('C', 100.0, 'CL', mark='B2'),                                    # 실선이라 못 넘는다
        {'idx': 'D', 'length': 50.0, 'can_move_right_lane': True,
         'right_lane_change_dst_link_idx': 'DR', 'lane_mark_right': ['B1']},
        {'idx': 'AL', 'points': _line(0, 100, 3.0)}, {'idx': 'BL', 'points': _line(100, 150, 3.6)},
        {'idx': 'CL', 'points': _line(150, 250, 3.5)}, {'idx': 'DR', 'points': _line(250, 300, -2.8)},
    ])
    spans = lane_spans(links, ['A', 'B', 'C', 'D'], _straight_route(300.0), SPACING, False, folder)
    assert [(sp.start, sp.end, sp.side, sp.links) for sp in spans] == [
        (0.0, 149.5, 'left', ('A', 'B')), (250.0, 300.0, 'right', ('D',))]
    left, right = spans
    assert left.offset_at(10.0) == pytest.approx(3.0) and left.offset_at(120.0) == pytest.approx(3.6)
    assert left.offset_at(150.5) is None
    assert right.offset_at(275.0) == pytest.approx(-2.8)
    assert summarize(spans) == '왼쪽 1곳 150 m · 오른쪽 1곳 50 m'


def test_forking_lane_counts_only_where_it_is_wide_enough(tmp_path):
    folder = _map(tmp_path, [WHITE_DASH])
    fork = [[0.0, 0.0, 0.0], [40.0, 3.2, 0.0]] + _line(40.25, 100.0, 3.2)      # 옆 차로가 0 → 3.2 m 로 벌어진다
    links = _Links([_left('E', 100.0, 'EL'), {'idx': 'EL', 'points': fork}])
    (span,) = lane_spans(links, ['E'], _straight_route(100.0), SPACING, False, folder)
    assert span.start == pytest.approx(31.5, abs=0.6)
    assert span.offset_at(span.start) >= 2.5 and span.offset_at(90.0) == pytest.approx(3.2)


def test_offsets_outside_the_allowed_range_are_dropped(tmp_path):
    folder = _map(tmp_path, [WHITE_DASH])
    for y in (2.0, 5.0, -3.0):                                                  # 좁다 · 넓다 · 반대쪽
        links = _Links([_left('A', 100.0, 'AL'), {'idx': 'AL', 'points': _line(0, 100, y)}])
        assert lane_spans(links, ['A'], _straight_route(100.0), SPACING, False, folder) == [], y


def test_short_pieces_are_dropped(tmp_path):
    folder = _map(tmp_path, [WHITE_DASH])
    links = _Links([_left('A', 100.0, 'AL'), {'idx': 'AL', 'points': _line(0, 4, 3.0)}])     # 옆 차로가 4 m 만 붙어 있다
    assert lane_spans(links, ['A'], _straight_route(100.0), SPACING, False, folder) == []


def test_closed_loop_joins_the_span_across_the_seam(tmp_path):
    folder = _map(tmp_path, [WHITE_DASH])
    radius = 200.0 / (2.0 * math.pi)                                            # 한 바퀴 200 m · 반시계

    def arc(r, s0, s1, step=0.25):
        count = int(round((s1 - s0) / step))
        return [[r * math.cos((s0 + (s1 - s0) * k / count) / radius),
                 r * math.sin((s0 + (s1 - s0) * k / count) / radius), 0.0] for k in range(count + 1)]

    route = [(radius * math.cos(i * SPACING / radius), radius * math.sin(i * SPACING / radius)) for i in range(400)]
    links = _Links([
        _left('A', 50.0, 'AL'), {'idx': 'B', 'length': 100.0}, _left('C', 50.0, 'CL'),
        {'idx': 'AL', 'points': arc(radius - 3.0, 0.0, 50.0)},                   # 반시계로 돌면 왼쪽이 안쪽
        {'idx': 'CL', 'points': arc(radius - 3.0, 150.0, 200.0)},
    ])
    (span,) = lane_spans(links, ['A', 'B', 'C'], route, SPACING, True, folder)
    assert (span.start, span.end, span.side, span.links) == (-50.0, 49.5, 'left', ('C', 'A'))
    assert min(span.offsets) == pytest.approx(3.0, abs=0.01) and max(span.offsets) == pytest.approx(3.0, abs=0.01)


def test_without_boundary_file_nothing_is_crossable(tmp_path):
    links = _Links([_left('A', 100.0, 'AL'), {'idx': 'AL', 'points': _line(0, 100, 3.0)}])
    assert lane_spans(links, ['A'], _straight_route(100.0), SPACING, False, str(tmp_path)) == []


def test_empty_marks_trust_the_move_flag(tmp_path):
    """상암 MGeo 는 옆 차로 이동 링크의 72 % 가 경계 참조가 비었다 — 비었으면 can_move_*_lane 을 믿는다(S15P21A205-238)."""
    folder = _map(tmp_path, [WHITE_DASH, WHITE_SOLID])
    unmarked = {'idx': 'A', 'length': 100.0, 'can_move_right_lane': True,
                'right_lane_change_dst_link_idx': 'AR', 'lane_mark_right': []}
    links = _Links([unmarked, {'idx': 'AR', 'points': _line(0, 100, -3.2)}])
    (span,) = lane_spans(links, ['A'], _straight_route(100.0), SPACING, False, folder)
    assert span.side == 'right' and span.offset_at(50.0) == pytest.approx(-3.2)
    assert lane_spans(links, ['A'], _straight_route(100.0), SPACING, False, folder, trust_move_flag=False) == []


def test_marked_solid_or_unknown_lines_still_block(tmp_path):
    folder = _map(tmp_path, [WHITE_DASH, WHITE_SOLID])
    for mark in (['B2'], ['NOPE']):                                            # 실선 · 경계 파일에 없는 경계
        links = _Links([{'idx': 'A', 'length': 100.0, 'can_move_right_lane': True,
                         'right_lane_change_dst_link_idx': 'AR', 'lane_mark_right': mark},
                        {'idx': 'AR', 'points': _line(0, 100, -3.2)}])
        assert lane_spans(links, ['A'], _straight_route(100.0), SPACING, False, folder) == [], mark
    no_flag = _Links([{'idx': 'A', 'length': 100.0, 'can_move_right_lane': False,
                       'right_lane_change_dst_link_idx': 'AR', 'lane_mark_right': []},
                      {'idx': 'AR', 'points': _line(0, 100, -3.2)}])
    assert lane_spans(no_flag, ['A'], _straight_route(100.0), SPACING, False, folder) == []
