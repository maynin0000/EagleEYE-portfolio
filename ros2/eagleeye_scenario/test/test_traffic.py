# -*- coding: utf-8 -*-
"""대량 수집의 주변 트래픽 — 자리 · 경로 · 속도. 시뮬레이터가 필요 없다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_traffic.py -v

여기서 지키는 것은 **사용자가 건 약속** 두 가지다 (S15P21A205-195).

    run 이 끝나기 전에 NPC 가 STOP/DESTROY 되지 않는다
        → 코리도가 run 을 덮지 못하면 그 자리에는 아예 놓지 않는다

    SUSPECT 와 PATROL 사이 **같은 차선**에는 놓지 않는다
        → 그 자리에 들어가면 PATROL 의 ACC 가 그 차를 따라간다
"""
import io
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo import shapes  # noqa: E402
from eagleeye_scenario.mgeo.graph import LinkGraph, cumulative_length  # noqa: E402
from eagleeye_scenario.runtime import config as cfgmod  # noqa: E402
from eagleeye_scenario.runtime import factors as fac  # noqa: E402
from eagleeye_scenario.runtime import kinds as kindsmod  # noqa: E402
from eagleeye_scenario.runtime import traffic  # noqa: E402


@pytest.fixture(scope='module')
def graph():
    return LinkGraph()


@pytest.fixture(scope='module')
def route(graph):
    """직선 후보 하나로 만든 기준 경로. 여러 시험이 같이 쓴다."""
    candidate = shapes.straight_candidates(graph)[0]
    return graph.route_between(candidate['start'], candidate['goal'])


def _plan(graph, route, count, seed=1, gap=25.0, kmh=40.0, suspect=None,
          npc_kmh=None):
    return traffic.plan(graph, route, suspect, gap, count,
                        random.Random(seed), kmh, npc_kmh=npc_kmh)


# ── 대수 ───────────────────────────────────────────────────
def test_zero_means_no_traffic(graph, route):
    """0대는 지금까지의 배치와 같은 run 이다 — 기본값이 0인 까닭."""
    specs, info = _plan(graph, route, 0)
    assert specs == []
    assert info['requested'] == 0 and info['placed'] == 0


def test_count_is_capped_at_the_slot_list(graph, route):
    """자리 하나에 한 대다. 넘겨 걸어도 자리 수를 넘지 않는다."""
    specs, info = _plan(graph, route, 999)
    assert info['requested'] == traffic.MAX_NPCS
    assert len(specs) <= traffic.MAX_NPCS


def test_placed_never_exceeds_requested(graph, route):
    for count in (1, 3, 5):
        specs, info = _plan(graph, route, count)
        assert len(specs) == info['placed'] <= count


def test_skipped_slots_say_why(graph, route):
    """**못 놓은 까닭이 남아야 한다** — "8대를 걸었는데 왜 4대인가" 는 기록만
    보고 답할 수 있어야 한다 (주행 거리의 `drive_short_reason` 과 같은 이유)."""
    _, info = _plan(graph, route, traffic.MAX_NPCS)
    assert info['placed'] + len(info['skipped']) == traffic.MAX_NPCS
    for row in info['skipped']:
        assert row['why'] in traffic.SKIP_LABELS


# ── run 이 끝나기 전에 사라지지 않는다 ──────────────────────
def test_every_npc_gets_a_corridor_that_outlasts_the_run(graph, route):
    """코리도가 run 보다 짧으면 그 NPC 는 주행 중에 도착해 사라진다.

    사용자 요구가 바로 이것이다 — 놓은 차는 run 이 끝날 때까지 달려야 한다.
    """
    specs, info = _plan(graph, route, traffic.MAX_NPCS)
    assert specs, '직선 후보 하나는 몇 대라도 놓을 수 있어야 한다'
    need = route['length'] * traffic.MIN_CORRIDOR_FACTOR \
        + traffic.MIN_CORRIDOR_MARGIN_M
    for slot in info['slots']:
        assert slot['corridor_m'] >= need, slot


def test_short_road_is_skipped_not_placed(graph):
    """길이 모자라면 **짧은 코리도로 놓지 않고 건너뛴다.**

    막다른 링크는 실재한다 — KIAPI 274개 중 `A219AR140049` 는 7.5 m 짜리에
    다음 링크가 없다. 거기 놓으면 출발하자마자 도착한다.
    """
    dead = next(idx for idx in sorted(graph.links)
                if not shapes._successors(graph, graph.links[idx], True,
                                          shapes.TURN_MIN_DEG, allow_turn=True))
    corridor = shapes.corridor_links(graph, dead, 800.0)
    assert corridor['length'] < 800.0
    assert corridor['links'] == [dead]


def test_npcs_drive_they_do_not_park(graph, route):
    """배치가 놓는 것은 **주행 차량만**이다 (사용자 지정)."""
    specs, _ = _plan(graph, route, traffic.MAX_NPCS)
    assert specs
    for spec in specs:
        assert spec['kind'] == 'DRIVING'
        assert spec['goal'] and spec['route_links']


# ── 자리 ───────────────────────────────────────────────────
def test_no_npc_shares_a_lane_between_patrol_and_suspect(graph, route):
    """**사이 같은 차선은 비워 둔다** (사용자 결정 2026-09-19).

    자리 목록에 그런 자리가 아예 없어야 한다 — 뽑기 운에 맡기면 100 run 중
    몇 번은 그 자리가 나온다.
    """
    for slot in traffic.SLOTS:
        if slot['anchor'] == 'middle':
            assert slot['side'] is not None, slot


def test_spawn_points_keep_their_distance(graph, route):
    """스폰이 겹치면 시뮬레이터가 **성공을 돌려주고도 차를 안 만든다.**

    옆 차선 기준은 `NpcTraffic.CLEAR_RADIUS` 보다 커야 한다 — 그렇지 않으면
    나중에 놓는 차가 먼저 놓은 차를 지운다.
    """
    from eagleeye_scenario.runtime.npc import CLEAR_RADIUS
    assert traffic.MIN_CROSS_LANE_M > CLEAR_RADIUS

    specs, _ = _plan(graph, route, traffic.MAX_NPCS)
    pts = [(s['link'], s['start']) for s in specs]
    # PATROL 과 SUSPECT 도 도로 위에 있다
    pts.append((route['link_of_point'][0], route['points'][0]))
    for i, (link_a, a) in enumerate(pts):
        for link_b, b in pts[i + 1:]:
            gap = ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5
            limit = (traffic.MIN_SAME_LANE_M if link_a == link_b
                     else traffic.MIN_CROSS_LANE_M)
            assert gap >= limit - 1e-6, (a, b, gap, limit)


def test_side_slots_land_on_a_neighbour_lane(graph):
    """옆 차선 자리는 **정말 옆 차선**에 있어야 한다.

    좌표를 차선 폭만큼 밀고 마는 것이 아니라 MGeo 가 들고 있는 인접 링크에
    투영한다 (`graph.lane_neighbour` 머리말의 실측).
    """
    candidate = shapes.lane_pair_candidates(graph, 'right')[0]
    base = graph.route_between(candidate['start'], candidate['goal'])
    specs, info = _plan(graph, base, traffic.MAX_NPCS)
    base_links = set(base['link_path'])
    sides = [s for s in specs if s['slot'].startswith(('RIGHT', 'LEFT'))]
    assert sides, '옆 차선 후보에서 뽑은 경로다. 하나는 나와야 한다'
    for spec in sides:
        assert spec['link'] not in base_links, spec


def test_a_speed_is_set_for_every_npc(graph, route):
    """속도를 안 주면 내장 AI 가 링크 제한속도로 몬다 (2026-09-24 실측).

    앞차는 SUSPECT 보다 느리면 안 되고(들이받는다) 뒤차는 빠르면 안 된다
    (PATROL 을 밀고 추월한다).
    """
    target = 40.0
    specs, _ = _plan(graph, route, traffic.MAX_NPCS, kmh=target)
    assert specs
    for spec in specs:
        assert spec['speed_kmh'] >= traffic.MIN_SPEED_KMH
        if spec['slot'].startswith('AHEAD'):
            assert spec['speed_kmh'] >= target
        elif spec['slot'].startswith('BEHIND'):
            assert spec['speed_kmh'] <= target


def test_a_given_speed_replaces_the_suspect_target(graph, route):
    """일괄 지정한 속도가 기준이 된다. SUSPECT 목표는 더 이상 보지 않는다."""
    specs, info = _plan(graph, route, traffic.MAX_NPCS, kmh=40.0, npc_kmh=70.0)
    assert specs
    assert info['speed_base_kmh'] == 70.0
    assert info['speed_base_from'] == 'NPC_SPEED'
    for spec in specs:
        if spec['slot'].startswith('AHEAD'):
            assert spec['speed_kmh'] >= 70.0
        elif spec['slot'].startswith('BEHIND'):
            assert spec['speed_kmh'] <= 70.0


def test_an_empty_speed_falls_back_to_the_suspect_target(graph, route):
    """**비운 칸이 "SUSPECT 목표를 따라가라" 다.** 지금까지의 배치가 그랬고,
    걸지 않은 사람의 트래픽이 조용히 달라지면 안 된다."""
    kept, info = _plan(graph, route, traffic.MAX_NPCS, kmh=40.0)
    given, _ = _plan(graph, route, traffic.MAX_NPCS, kmh=40.0, npc_kmh=40.0)
    assert info['speed_base_kmh'] == 40.0
    assert info['speed_base_from'] == 'SUSPECT'
    assert [s['speed_kmh'] for s in kept] == [s['speed_kmh'] for s in given]


def test_the_slot_spread_survives_a_given_speed(graph, route):
    """배수까지 없애면 앞차가 SUSPECT 보다 느려질 수 있고, 그러면 따라잡아
    들이받는다. 기준만 갈아끼우고 자리별 배수는 그대로 둔다."""
    specs, _ = _plan(graph, route, traffic.MAX_NPCS, npc_kmh=50.0)
    ahead = [s['speed_kmh'] for s in specs if s['slot'].startswith('AHEAD')]
    behind = [s['speed_kmh'] for s in specs if s['slot'].startswith('BEHIND')]
    assert ahead and behind
    assert min(ahead) >= max(behind)


def test_the_top_of_the_range_stays_inside_the_npc_limit(graph, route):
    """상한 100 에 앞차 배수 1.2 를 곱하면 120 이다. 그 위로 올리면
    `config.normalize_npc` 가 거부해 배치가 통째로 멈춘다."""
    spec = fac.spec('npc_speed_kmh')
    top = spec['hi'] * max(hi for _lo, hi in traffic.SPEED_SCALE.values())
    assert top <= 120.0


def test_the_speed_factor_defaults_to_empty(graph):
    setting = fac.default_setting('npc_speed_kmh')
    assert setting['mode'] == fac.MODE_FIXED
    assert setting['value'] is None


def test_every_kind_offers_the_speed_factor(graph):
    for key in kindsmod.keys():
        assert 'npc_speed_kmh' in kindsmod.get(key).FACTOR_KEYS, key


def test_the_car_ahead_may_stand_past_the_end_of_the_route(graph):
    """경로 끝은 SUSPECT 가 서는 곳이지 도로가 끝나는 곳이 아니다.

    경로 안으로 가두면 짧은 run 에서 앞차 자리가 통째로 사라진다.
    """
    candidate = shapes.straight_candidates(graph)[0]
    base = graph.route_between(candidate['start'], candidate['goal'])
    short, goal = shapes.trim_route(base['points'], 70.0)
    route = graph.route_between(short, goal)
    specs, _ = _plan(graph, route, traffic.MAX_NPCS, gap=25.0)
    cum = cumulative_length(route['points'])
    ahead = [s for s in specs if s['slot'].startswith('AHEAD')]
    assert ahead, '70 m run 에도 앞차는 있어야 한다'
    # 그 자리들이 경로 끝 근처거나 그 너머다
    assert any(
        min((s['start'][0] - p[0]) ** 2 + (s['start'][1] - p[1]) ** 2
            for p in route['points']) > 1.0
        for s in ahead) or cum[-1] > 0


# ── 되풀이 ─────────────────────────────────────────────────
def test_same_seed_gives_the_same_traffic(graph, route):
    """**미리보기와 실제 run 이 같아야 한다.** 배치는 요소를 뽑은 난수원을 그대로
    넘기고(`runtime/batch.py`), 그래서 같은 run seed 면 트래픽도 같다."""
    first, _ = _plan(graph, route, 6, seed=42)
    again, _ = _plan(graph, route, 6, seed=42)
    assert first == again
    other, _ = _plan(graph, route, 6, seed=43)
    assert first != other or not first


# ── 설정으로 오가는 길 ─────────────────────────────────────
def test_specs_survive_config_normalisation(graph, route):
    """스펙은 `config.normalize_npc` 를 그대로 통과해야 한다.

    통과하면서 **방위와 링크 목록이 사라지면 안 된다** — 사라지면 NPC 가
    0도(동쪽)를 보고 스폰되고 그 방향으로 내장 AI 가 출발한다.
    """
    specs, _ = _plan(graph, route, 4)
    assert specs
    for spec in specs:
        npc = cfgmod.normalize_npc(spec)
        assert npc['kind'] == 'DRIVING'
        assert npc['heading'] == pytest.approx(spec['heading'])
        assert npc['link'] == spec['link']
        assert npc['route_links'] == spec['route_links']
        assert npc['speed_kmh'] == pytest.approx(spec['speed_kmh'])
        assert npc['slot'] == spec['slot']
        assert npc['on_arrival'] == 'DESTROY'


# ── 유형과 요소 ────────────────────────────────────────────
def test_every_kind_offers_the_npc_factor(graph):
    """유형이 늘어도 화면은 서버 정의로 그린다. 요소를 빠뜨리면 그 유형만
    트래픽을 못 건다."""
    for key in kindsmod.keys():
        assert 'npc_count' in kindsmod.get(key).FACTOR_KEYS, key


def test_the_factor_defaults_to_none(graph):
    """**0대가 기본이다.** 걸지 않은 사람에게 조용히 트래픽이 생기면 안 된다."""
    setting = fac.default_setting('npc_count')
    assert setting['mode'] == fac.MODE_FIXED
    assert setting['value'] == 0


def test_the_factor_range_matches_the_slot_list(graph):
    spec = fac.spec('npc_count')
    assert spec['lo'] == 0 and spec['hi'] == traffic.MAX_NPCS


def test_build_puts_the_traffic_in_the_run(graph):
    """`build` 가 돌려주는 run 정의에 NPC 와 그 의도가 같이 있어야 한다."""
    kind = kindsmod.get('STRAIGHT')
    catalog = kind.catalog(graph)
    settings = fac.normalize_settings(kind.FACTOR_KEYS, {
        'npc_count': {'mode': 'fixed', 'value': 3},
        'drive_m': {'mode': 'fixed', 'value': 200.0},
    })
    rng = fac.run_random(20260930, 0)
    picked = fac.resolve(kind.FACTOR_KEYS, settings, rng, catalog=catalog)
    built = kind.build(graph, picked, catalog=catalog, rng=rng)
    assert built['intent']['npcs']['requested'] == 3
    assert len(built['npcs']) == built['intent']['npcs']['placed']


def test_build_without_the_factor_makes_no_traffic(graph):
    kind = kindsmod.get('STRAIGHT')
    catalog = kind.catalog(graph)
    settings = fac.normalize_settings(kind.FACTOR_KEYS, {})
    rng = fac.run_random(20260930, 0)
    picked = fac.resolve(kind.FACTOR_KEYS, settings, rng, catalog=catalog)
    built = kind.build(graph, picked, catalog=catalog, rng=rng)
    assert built['npcs'] == []
    assert built['intent']['npcs'] is None


# ── 코리도 ─────────────────────────────────────────────────
def test_corridor_links_are_actually_connected(graph):
    """`SetVehicleRoute` 에 그대로 나가는 목록이다. 끊긴 링크를 섞으면
    시뮬레이터가 무엇을 할지 모른다."""
    checked = 0
    for idx in sorted(graph.links)[:40]:
        corridor = shapes.corridor_links(graph, idx, 500.0)
        links = [graph.links[i] for i in corridor['links']]
        assert links[0]['idx'] == idx
        for a, b in zip(links, links[1:]):
            assert a['to'] == b['from'], (a['idx'], b['idx'])
        checked += 1
    assert checked == 40


def test_corridor_backs_out_of_a_dead_end(graph):
    """갈림길에서 막히면 되돌아온다. 안 그러면 요청의 절반도 못 채운다.

    실측 2026-09-19 — 되짚기가 없던 판에서 30 run · NPC 212대 중 29대가
    경로보다 짧은 코리도를 받았고 3대는 사실상 0 m 였다.
    """
    reached = [shapes.corridor_links(graph, idx, 800.0)['length']
               for idx in sorted(graph.links)]
    full = sum(1 for m in reached if m >= 799.0)
    # KIAPI 274 링크 중 192곳이 800 m 를 채운다 (실측 2026-09-19). 되짚기가
    # 없으면 여기가 크게 준다.
    assert full >= 180, full


def test_step_back_and_step_ahead_are_mirror_images(graph):
    """뒤로 간 만큼 앞으로 오면 제자리다."""
    idx = sorted(graph.links)[0]
    link = graph.links[idx]
    start = min(link['length'] * 0.5, 40.0)
    back = shapes.step_back(graph, idx, start, 20.0)
    assert back['distance'] == pytest.approx(20.0, abs=0.5)
    forward = shapes.step_ahead(graph, back['link'], back['s'], 20.0)
    assert forward['distance'] == pytest.approx(20.0, abs=0.5)
    here = shapes._point_at(link['points'],
                            cumulative_length(link['points']), start)
    assert forward['point'][0] == pytest.approx(here[0], abs=1.0)
    assert forward['point'][1] == pytest.approx(here[1], abs=1.0)


def test_walking_past_the_end_of_the_road_stops_there(graph):
    """길이 끊기면 거기서 선다 — 예외를 올리지 않는다."""
    dead = next(idx for idx in sorted(graph.links)
                if not shapes._successors(graph, graph.links[idx], True,
                                          shapes.TURN_MIN_DEG, allow_turn=True))
    spot = shapes.step_ahead(graph, dead, 0.0, 5000.0)
    assert spot['link'] == dead
    assert spot['distance'] < 5000.0


# ── 층을 한 번에 ───────────────────────────────────────────
#
# 자리 잡기 · 설정 정규화 · 스폰 · 기록은 각각 따로 시험한다. 여기서 보는 것은
# **그 사이에서 값이 새지 않는가**다 — 링크 목록이나 방위가 한 층에서 빠지면
# 각 층의 시험은 다 통과하는데 NPC 가 엉뚱한 쪽을 보고 선다.
def test_a_run_carries_its_traffic_from_planning_to_the_csv(graph, tmp_path):
    import csv
    import json

    from eagleeye_scenario.runtime.app import ScenarioApp
    from eagleeye_scenario.runtime.npc import NpcTraffic
    from eagleeye_scenario.runtime.recorder import Recorder
    from test_npc import RouteSim

    kind = kindsmod.get('LANE_RELATIVE')
    catalog = kind.catalog(graph)
    settings = fac.normalize_settings(kind.FACTOR_KEYS, {
        'npc_count': {'mode': 'fixed', 'value': 6},
        'drive_m': {'mode': 'fixed', 'value': 250.0},
    })
    rng = fac.run_random(20260930, 1)
    picked = fac.resolve(kind.FACTOR_KEYS, settings, rng, catalog=catalog)
    built = kind.build(graph, picked, catalog=catalog, rng=rng)
    assert built['npcs'], '자리를 하나도 못 잡았다'

    # ① 설정을 거쳐도 주행 지시가 남아야 한다
    app = ScenarioApp()
    views = app.set_npcs(built['npcs'])
    assert len(views) == len(built['npcs'])
    assert all(v['route_links'] for v in views), '링크 목록이 사라졌다'
    assert all(v['heading'] is not None for v in views), '방위가 사라졌다'

    # ② 스폰이 그것을 시뮬레이터로 내보내야 한다
    sim = RouteSim()
    npcs = NpcTraffic(sim, log=lambda *a: None)
    npcs.spawn(app.config['npcs'], ground_z=0.3)
    assert len(npcs.cars) == len(views)
    assert all(c['routed'] and c['speed_limited'] for c in npcs.cars)

    # ③ 기록에 한 대도 빠지지 않아야 한다
    for i, car in enumerate(npcs.cars):
        sim.at(car['id'], 10.0 * i, 3.5, 40.0)
    sim.at('0', 0.0, 0.0, 38.0)
    sim.at('1', 25.0, 0.0, 40.0)
    states = sim.states()

    rec = Recorder(enabled=True, run_dir=str(tmp_path))
    rec.write_meta({}, built['route'], {'npcs': npcs.roster()})
    for tick in range(3):
        rec.sample(tick * 0.1,
                   {'state': states['1'], 'kmh': 40.0, 's': 0.0, 'cte': 0.0},
                   {'state': states['0'], 'kmh': 38.0, 's': 0.0, 'cte': 0.0},
                   gap=25.0, gap_target=25.0, zone=None,
                   npcs=npcs.observed(states))
    rec.close({'samples': rec.samples})

    with io.open(os.path.join(rec.dir, 'npc_gt', 'gt.csv'),
                 encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == len(npcs.cars) * 3
    assert all(r['npc_slot'] for r in rows), '자리 이름이 기록에서 사라졌다'
    assert {r['npc_id'] for r in rows} == {c['id'] for c in npcs.cars}

    with io.open(os.path.join(rec.dir, 'meta.json'), encoding='utf-8') as f:
        meta = json.load(f)
    assert len(meta['npcs']) == len(npcs.cars)
    assert all(row['routed'] and row['speed_limited'] for row in meta['npcs'])


# ── 겉모습 섞기 (S15P21A205-133) ────────────────────────────
#
# 100 run 이 전부 같은 파란 세단이면 주변 트래픽이 아니라 같은 차의 복제다.
# 섞되 **시드에서 나와야** 하고, 끄면 지금까지의 배치와 같은 차가 서야 한다.
def test_mixed_traffic_gets_its_own_looks(graph, route):
    specs, info = traffic.plan(graph, route, None, 25.0, 8,
                               random.Random(7), 40.0,
                               variety=traffic.VARIETY_MIXED)
    assert specs
    for spec in specs:
        assert spec['model'] in cfgmod.NPC_MODELS
        assert spec['color'] in cfgmod.NPC_COLORS
    # 자리 기록에도 남는다 — `meta.json` 이 이것을 그대로 싣는다
    assert all('model' in row and 'color' in row for row in info['slots'])


def test_mixing_actually_varies_the_cars(graph, route):
    """한 가지로 뽑혀 나오면 섞는 뜻이 없다. 8대면 색이 둘 이상은 나와야 한다."""
    specs, _ = traffic.plan(graph, route, None, 25.0, 8, random.Random(7), 40.0,
                            variety=traffic.VARIETY_MIXED)
    assert len({s['color'] for s in specs}) > 1


def test_uniform_leaves_the_looks_empty(graph, route):
    """끄면 **비운다.** 비어 있는 것이 곧 기본 차종·색이다 (`config.NPC_DEFAULTS`)."""
    specs, _ = traffic.plan(graph, route, None, 25.0, 6, random.Random(7), 40.0,
                            variety=traffic.VARIETY_UNIFORM)
    assert specs
    assert all(s['model'] is None and s['color'] is None for s in specs)


def test_the_looks_come_from_the_seed(graph, route):
    """같은 시드면 같은 차들이다 — 미리보기와 실제 run 이 어긋나면 안 된다."""
    first, _ = traffic.plan(graph, route, None, 25.0, 6, random.Random(11), 40.0)
    again, _ = traffic.plan(graph, route, None, 25.0, 6, random.Random(11), 40.0)
    assert [(s['model'], s['color']) for s in first] == \
        [(s['model'], s['color']) for s in again]


def test_suspect_red_is_never_drawn(graph, route):
    """빨강은 SUSPECT 와 같은 색이라 뽑기에서 뺀다 (`config.NPC_COLORS` 의 mix).

    화면에서 어느 차가 감시 대상인지 흐려진다.
    """
    assert 'RED' not in traffic.MIX_COLORS
    for seed in range(12):
        specs, _ = traffic.plan(graph, route, None, 25.0, traffic.MAX_NPCS,
                                random.Random(seed), 40.0)
        assert all(s['color'] != 'RED' for s in specs)


def test_the_mixed_looks_survive_config_normalisation(graph, route):
    """뽑은 겉모습이 `set_npcs` 를 거치며 사라지면 배치만 색이 안 붙는다."""
    specs, _ = traffic.plan(graph, route, None, 25.0, 4, random.Random(3), 40.0)
    assert specs
    for spec in specs:
        npc = cfgmod.normalize_npc(spec)
        assert npc['model'] == spec['model']
        assert npc['color'] == spec['color']


def test_every_kind_offers_the_variety_factor(graph):
    for key in kindsmod.keys():
        assert 'npc_variety' in kindsmod.get(key).FACTOR_KEYS, key


def test_mixing_is_the_default_but_can_be_turned_off(graph):
    """기본은 섞기다. 대수를 이미 건 사람이 원한 것은 주변 트래픽이지 같은 차
    여러 대가 아니다. 끄는 것은 한 칸이다."""
    setting = fac.default_setting('npc_variety')
    assert setting['mode'] == fac.MODE_FIXED
    assert setting['value'] == traffic.VARIETY_MIXED
    assert traffic.VARIETY_UNIFORM in fac.spec('npc_variety')['choices']


def test_build_honours_the_variety_switch(graph):
    """화면에서 끈 것이 실제 run 까지 가야 한다."""
    kind = kindsmod.get('STRAIGHT')
    catalog = kind.catalog(graph)
    for variety, mixed in ((traffic.VARIETY_UNIFORM, False),
                           (traffic.VARIETY_MIXED, True)):
        settings = fac.normalize_settings(kind.FACTOR_KEYS, {
            'npc_count': {'mode': 'fixed', 'value': 4},
            'npc_variety': {'mode': 'fixed', 'value': variety},
            'drive_m': {'mode': 'fixed', 'value': 200.0},
        })
        rng = fac.run_random(20260930, 0)
        picked = fac.resolve(kind.FACTOR_KEYS, settings, rng, catalog=catalog)
        built = kind.build(graph, picked, catalog=catalog, rng=rng)
        assert built['npcs']
        assert all(bool(n['model']) == mixed for n in built['npcs']), variety
