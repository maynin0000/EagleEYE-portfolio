# -*- coding: utf-8 -*-
"""차선 변경 — 경로 합성 · 후보 · 유형. 시뮬레이터도 ROS 도 필요 없다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_lane_change.py -v

여기 박아 둔 숫자는 R_KR_PG_KIAPI 실측이다 (2026-09-19). **거동을 재는 시험이
본체다** — 차선 변경은 "옮겨 가는 순간" 이 데이터의 전부라, 경로가 한 칸을
제대로 옮겨 가는지와 그 사이 조향이 꺾이지 않는지를 여기서 고정한다.
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo import shapes  # noqa: E402
from eagleeye_scenario.mgeo.graph import (LinkGraph, MGeoError,  # noqa: E402
                                          cumulative_length, lane_offset_median,
                                          lateral_offset, project_on_path)
from eagleeye_scenario.runtime import batch as batchmod  # noqa: E402
from eagleeye_scenario.runtime import factors as fac  # noqa: E402
from eagleeye_scenario.runtime import kinds as kindsmod  # noqa: E402

# 시험이 쓰는 기준 링크. 우측 인접 차선이 있고 곧다 (`test_shapes.py` 와 같다).
LINK = 'A219AR140003'
# 카탈로그 길이 기준 — 기본 설정이 만드는 **가장 긴 run** 과 같은 값이다
# (간격 35 + 진입 60 + 전이 56 + 이탈 49). 후보는 이만큼 곧아야 한다.
LONGEST_M = 199.0


@pytest.fixture(scope='module')
def graph():
    return LinkGraph()


@pytest.fixture(scope='module')
def lanes(graph):
    """기준 차선 경로와 그 우측 차선 경로."""
    link = graph.links[LINK]
    base = graph.route_between(link['points'][1], link['points'][-2])
    return base, graph.parallel_route(base, 'right')


def _offset_at(base, points, s):
    """`points` 의 호길이 s 지점이 기준 경로에서 얼마나 옆인가 [m]. 좌측 양수."""
    cum = cumulative_length(points)
    i = min(range(len(cum)), key=lambda k: abs(cum[k] - s))
    pr = project_on_path(base['points'], points[i])
    return lateral_offset(base['points'], pr['index'], points[i])


# ── 경로 합성 ──────────────────────────────────────────────
def test_lane_change_route_ends_one_lane_over(graph, lanes):
    """시작은 기준 차선, 끝은 한 칸 옆이다. **그 사이에서만 옮겨 간다.**"""
    base, right = lanes
    route = graph.lane_change_route(base, right, 40.0, 30.0)
    assert abs(_offset_at(base, route['points'], 10.0)) < 0.3
    assert abs(_offset_at(base, route['points'], 39.0)) < 0.3
    # 끝은 우측 차선 — 우측이 음수다
    assert _offset_at(base, route['points'], route['length'] - 5.0) < -3.0
    # 실제로 옮겨 간 거리가 한 칸이어야 한다 (KIAPI 는 차선 폭 3.5 m)
    assert -4.5 < lane_offset_median(base['points'], right['points']) < -3.0


def test_lane_change_happens_inside_the_window(graph, lanes):
    """전이 구간 **밖에서는 움직이지 않는다.** 시작 지점과 길이가 곧 라벨이다."""
    base, right = lanes
    route = graph.lane_change_route(base, right, 40.0, 30.0)
    # 시작 직전 — 아직 기준 차선
    assert abs(_offset_at(base, route['points'], 38.0)) < 0.3
    # 한가운데 — 절반쯤 와 있다 (smoothstep 이라 55 m 에서 정확히 절반)
    assert -2.6 < _offset_at(base, route['points'], 55.0) < -1.0
    # 끝난 직후 — 다 옮겨 갔다
    assert _offset_at(base, route['points'], 72.0) < -3.0


def test_lane_change_route_does_not_kink(graph, lanes):
    """조향이 꺾이지 않는다. **선형으로 옮기면 양 끝에서 꺾인다.**

    실측 — 2 m 창으로 재 최대 0.7도다. 선형 이동으로 바꾸면 전이 시작·끝에서
    계단이 생기고, 그 꺾임이 그대로 학습 데이터의 거동이 된다.
    """
    points = graph.lane_change_route(lanes[0], lanes[1], 40.0, 30.0)['points']
    worst = 0.0
    for i in range(2, len(points) - 2):
        a = math.atan2(points[i][1] - points[i - 2][1],
                       points[i][0] - points[i - 2][0])
        b = math.atan2(points[i + 2][1] - points[i][1],
                       points[i + 2][0] - points[i][0])
        worst = max(worst, abs((math.degrees(b - a) + 180.0) % 360.0 - 180.0))
    assert worst < 2.0, worst


def test_lane_change_route_carries_link_labels(graph, lanes):
    """받는 쪽이 기준 경로와 구분 없이 쓴다 — 꼬리표가 없으면 회피가 꺼진다."""
    base, right = lanes
    route = graph.lane_change_route(base, right, 40.0, 30.0)
    assert len(route['points']) == len(route['link_of_point'])
    # 앞은 기준 차선 링크, 뒤는 옆 차선 링크다
    assert route['link_of_point'][0] == base['link_path'][0]
    assert route['link_of_point'][-1] == right['link_path'][-1]
    assert route['link_path'][0] != route['link_path'][-1]
    assert route['lane_change']['side'] == 'right'
    assert route['lane_change']['start_s'] == 40.0
    assert route['lane_change']['length_m'] == 30.0


def test_lane_change_outside_the_route_is_refused(graph, lanes):
    """경로 밖에서 바꾸라고 하면 **조용히 줄이지 않고** 알린다."""
    base, right = lanes
    with pytest.raises(MGeoError):
        graph.lane_change_route(base, right, base['length'] + 10.0, 30.0)
    with pytest.raises(MGeoError):
        graph.lane_change_route(base, right, 10.0, base['length'])
    with pytest.raises(MGeoError):
        graph.lane_change_route(base, right, 40.0, 0.0)


# ── 후보 ───────────────────────────────────────────────────
def test_candidates_need_every_wanted_chain(graph):
    """**뽑을 수 있는 조합이 다 되는 곳만** 남는다.

    한쪽만 되는 곳에서 반대쪽이 뽑히면 그 run 이 통째로 날아간다. 실측
    (199 m 기준) — 한 조합이면 44곳(16링크)이고, 여섯 조합이면 9곳(3링크)이다.
    """
    one = shapes.lane_change_candidates(graph, [('right',)], LONGEST_M)
    assert {c['link'] for c in one}
    every = shapes.lane_change_candidates(
        graph, [('right',), ('left',), ('right', 'right'), ('right', 'left'),
                ('left', 'left'), ('left', 'right')], LONGEST_M)
    assert 0 < len(every) < len(one)
    assert {c['link'] for c in every} <= {c['link'] for c in one}


def test_candidates_are_straight(graph):
    """**곧은 구간만 모은다.** 달릴 만큼(기준 길이)이 곧으면 된다."""
    for candidate in shapes.lane_change_candidates(graph, [('right',)], LONGEST_M):
        base = graph.route_between(candidate['start'], candidate['goal'])
        start, goal = shapes.trim_route(base['points'], LONGEST_M)
        driven = graph.route_between(start, goal)
        assert shapes.straight_ok(driven['points']), candidate['id']
        assert candidate['bend_max_deg'] <= shapes.STRAIGHT_TOL_DEG


def test_chain_walks_back_to_the_base_lane(graph, lanes):
    """되돌아오는 이동도 표현된다 — 그때 도착 차선이 기준 차선이다."""
    base, _ = lanes
    out = shapes.lane_chain(graph, base, ('right', 'left'), graph.links[LINK])
    assert out is not None and len(out) == 2
    back = out[-1]['route']
    assert abs(lane_offset_median(base['points'], back['points'])) < 1.0


# ── 유형 ───────────────────────────────────────────────────
def settings(**over):
    kind = kindsmod.get('LANE_CHANGE')
    raw = {key: {'mode': 'fixed', 'value': value} for key, value in over.items()}
    return fac.normalize_settings(kind.FACTOR_KEYS, raw, kind.FACTOR_DEFAULTS)


def build(graph, **over):
    kind = kindsmod.get('LANE_CHANGE')
    conf = settings(**over)
    catalog = kind.catalog(graph, conf)
    assert catalog, '이 설정의 후보가 없다'
    rng = fac.run_random(20260930, 0)
    picked = fac.resolve(kind.FACTOR_KEYS, conf, rng, catalog=catalog)
    return picked, kind.build(graph, picked, catalog=catalog, rng=rng)


def test_run_is_gap_plus_approach_plus_change_plus_exit(graph):
    """경로 길이는 네 조각의 합이다 — 주행 거리 요소를 쓰지 않는다."""
    kind = kindsmod.get('LANE_CHANGE')
    assert 'drive_m' not in kind.FACTOR_KEYS
    picked, built = build(graph, gap_m=20.0, change_at_m=40.0, suspect_kmh=36.0)
    want = 20.0 + 40.0 + kind.change_m(36.0) + kind.exit_m(36.0)
    assert abs(built['route']['length'] - want) < 5.0, built['route']['length']
    # 36 km/h 로 4초 = 40 m
    assert abs(built['intent']['change_length_m'] - 40.0) < 0.5


def test_suspect_starts_ahead_of_the_change(graph):
    """SUSPECT 는 추적 간격만큼 앞에서 출발해 **진입 직선을 달린 뒤** 바꾼다.

    실행기가 `min(간격, 경로 길이 / 2)` 지점에 놓으므로(`runtime/runner.py`),
    경로가 간격의 두 배는 돼야 계획한 시점에서 바꾼다.
    """
    _, built = build(graph, gap_m=20.0, change_at_m=40.0, suspect_kmh=36.0)
    sus = built['suspect_route']
    assert sus['length'] >= 2.0 * 20.0
    assert built['intent']['change_start_s'] == 60.0
    # 바꾸고 나서 이탈 구간이 남아 있어야 한다 — 옮겨 가는 도중에 끝나면
    # 차선 변경이 끝나는 장면이 없는 run 이 된다
    change = sus['lane_change']
    assert sus['length'] - (change['start_s'] + change['length_m']) >= 20.0


def test_start_lane_and_change_side_decide_the_target_lane(graph):
    """1칸 우측에서 좌측으로 바꾸면 **PATROL 차선으로 끼어든다.**"""
    _, built = build(graph, lane_side='RIGHT_1', lane_change_side='LEFT',
                     gap_m=20.0, change_at_m=40.0, suspect_kmh=36.0)
    intent = built['intent']
    assert intent['target_lane_rel'] == 0
    assert intent['into_patrol_lane'] is True
    # 시작은 PATROL 우측(음수), 끝은 PATROL 차선(0 근처)
    base = built['route']
    sus = built['suspect_route']['points']
    assert _offset_at(base, sus, 5.0) < -3.0
    assert abs(_offset_at(base, sus, built['suspect_route']['length'] - 5.0)) < 1.0


def test_two_lanes_over_is_two_lanes_over(graph):
    """1칸 좌측에서 좌측으로 바꾸면 PATROL 기준 두 칸 옆에서 끝난다."""
    _, built = build(graph, lane_side='LEFT_1', lane_change_side='LEFT',
                     gap_m=20.0, change_at_m=40.0, suspect_kmh=36.0)
    assert built['intent']['target_lane_rel'] == 2
    sus = built['suspect_route']
    assert _offset_at(built['route'], sus['points'], sus['length'] - 5.0) > 6.0


def test_intent_records_what_was_measured(graph):
    """의도 기록에 **라벨과 실측이 나란히** 남는다."""
    _, built = build(graph, lane_side='SAME', lane_change_side='RIGHT')
    intent = built['intent']
    assert intent['kind'] == 'LANE_CHANGE'
    assert intent['lane_side'] == 'SAME'
    assert intent['lane_change_side'] == 'RIGHT'
    # 우측으로 바꿨으면 횡편차가 음수여야 한다 (라벨이 아니라 잰 값이다)
    assert intent['lane_offset_m'] < 0
    assert 3.0 <= intent['lane_gap_m'][0] <= 4.5
    assert intent['base_link'] and intent['place_id']


def test_change_side_decides_the_sign(graph):
    """좌측으로 바꾸면 부호가 뒤집힌다."""
    _, built = build(graph, lane_side='SAME', lane_change_side='LEFT')
    assert built['intent']['lane_offset_m'] > 0


# ── 설정 ───────────────────────────────────────────────────
def test_kind_overrides_the_start_lane_default():
    """차선 변경에서는 시작 차선이 정체성이 아니라 `같은 차선` 이 기본이다."""
    lane_change = batchmod.normalize_spec({'kind': 'LANE_CHANGE'})['factors']
    lane_relative = batchmod.normalize_spec({'kind': 'LANE_RELATIVE'})['factors']
    assert lane_change['lane_side'] == {'mode': 'fixed', 'value': 'SAME'}
    # 옆 차선 주행의 기본은 그대로다
    assert lane_relative['lane_side'] == {'mode': 'fixed', 'value': 'RIGHT_1'}


def test_spec_fills_the_new_factors():
    spec = batchmod.normalize_spec({'kind': 'LANE_CHANGE'})
    assert set(spec['factors']) == set(kindsmod.get('LANE_CHANGE').FACTOR_KEYS)
    assert spec['factors']['lane_change_side']['mode'] == 'fixed'
    assert spec['factors']['change_at_m']['mode'] == 'vary'


def test_suspect_does_not_brake_while_changing_lanes(graph):
    """경로 끝의 정지 램프가 **전이 구간까지 뻗치지 않는다.**

    참값 AD 는 경로 끝에 서려고 목표 속도를 미리 낮춘다. 이탈 구간이 정지 거리보다
    짧으면 SUSPECT 가 차선을 바꾸면서 감속하고, 그러면 기록에서 감속과 차선 변경이
    겹쳐 무엇이 거동인지 가릴 수 없다 — 이탈 25 m 고정이던 판에서 40 km/h 는
    전이 끝 목표가 35.5 km/h, 50 km/h 는 36.4 km/h 로 떨어졌다 (실측 2026-09-19).
    """
    from eagleeye_scenario.ad.driver import SuspectDriver

    for kmh in (30.0, 40.0, 50.0):
        _, built = build(graph, lane_side='SAME', lane_change_side='RIGHT',
                         suspect_kmh=kmh, gap_m=20.0, change_at_m=40.0)
        sus = built['suspect_route']
        driver = SuspectDriver(None, {
            'sampling_rate': 30.0, 'max_velocity': kmh, 'is_closed_path': False,
            'avoid': False, 'local_path_size': 100})
        driver.set_path(sus['points'], is_closed_path=False)
        profile = driver.path_manager.velocity_profile
        cum = cumulative_length(sus['points'])
        change = sus['lane_change']
        end = change['start_s'] + change['length_m']
        window = [v * 3.6 for v, s in zip(profile, cum)
                  if change['start_s'] <= s <= end]
        assert min(window) >= kmh - 0.5, (kmh, min(window))


def test_change_distance_follows_the_speed():
    """전이 거리는 **시간**으로 정해진다 — 속도를 흔들어도 거동이 일정하다."""
    kind = kindsmod.get('LANE_CHANGE')
    assert kind.change_m(36.0) == pytest.approx(40.0, abs=0.1)
    assert kind.change_m(54.0) == pytest.approx(60.0, abs=0.1)
    # 위아래로는 한계가 있다
    assert kind.change_m(10.0) == kind.CHANGE_MIN_M
    assert kind.change_m(100.0) == kind.CHANGE_MAX_M
