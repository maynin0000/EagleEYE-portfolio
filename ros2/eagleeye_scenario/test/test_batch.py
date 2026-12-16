# -*- coding: utf-8 -*-
"""대량 수집 테스트 — 시뮬레이터도 ROS 도 필요 없다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_batch.py -v

배치는 **사람 없이** 도는 것이 목적이라 실패 처리가 본체다. 그래서 가짜 실행기로
성공·실패·시간 초과·중단을 전부 여기서 확인한다. 실제 시뮬레이터로는 100회 중
3회쯤 나는 실패 경로를 재현할 수 없다.
"""
import copy
import io
import json
import os
import sys
import threading
import time

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo import shapes  # noqa: E402
from eagleeye_scenario.mgeo.graph import LinkGraph  # noqa: E402
from eagleeye_scenario.runtime import batch as batchmod  # noqa: E402
from eagleeye_scenario.runtime import config as cfgmod  # noqa: E402
from eagleeye_scenario.runtime import factors as fac  # noqa: E402
from eagleeye_scenario.runtime import kinds as kindsmod  # noqa: E402
from eagleeye_scenario.runtime.app import ScenarioApp  # noqa: E402


# ── 가짜 실행기 ────────────────────────────────────────────
class FakeRunner:
    """주행을 흉내낸다. `outcome` 목록을 순서대로 돌려준다.

    실제 `ScenarioRunner` 와 같은 계약만 지킨다 — start/stop/snapshot 과
    finished·outcome 속성이다. 배치가 보는 것이 그것뿐이어야 하고, 그것이
    이 테스트로 고정된다.
    """

    def __init__(self, outcomes=('END',), delay=0.05, fail_start=()):
        self.outcomes = list(outcomes)
        self.delay = delay
        self.fail_start = set(fail_start)
        self.calls = []
        self.finished = False
        self.outcome = None
        self.stopped = 0
        self._timer = None

    def start(self, config, route, graph=None, suspect_route=None,
              run_dir=None, extra_meta=None, patrol_start=None):
        index = len(self.calls) + 1
        self.calls.append({
            'config': config, 'route': route, 'suspect_route': suspect_route,
            'run_dir': run_dir, 'extra_meta': extra_meta, 'patrol_start': patrol_start,
        })
        if index in self.fail_start:
            raise RuntimeError('스폰 실패 (가짜)')
        self.finished = False
        self.outcome = None
        want = self.outcomes[min(index - 1, len(self.outcomes) - 1)]
        if want == 'HANG':
            return run_dir            # 아무 일도 일어나지 않는다 (시간 초과)

        def done():
            self.outcome = want
            self.finished = True

        self._timer = threading.Timer(self.delay, done)
        self._timer.daemon = True
        self._timer.start()
        return os.path.join(run_dir or '', 'fake-run')

    def stop(self):
        self.stopped += 1
        if self._timer is not None:
            self._timer.cancel()
        if not self.finished:
            self.outcome = self.outcome or 'STOPPED'
            self.finished = True

    def snapshot(self):
        # `npcs_live` 는 마지막 틱에 살아 있던 주변 NPC 수다. 배치가 run 기록에
        # 남기므로 계약의 일부다 — 이름이 `npcs` 면 `app.state()` 에서 설정의
        # NPC 목록과 겹친다.
        return {'samples': 100 if self.finished else 10, 'outcome': self.outcome,
                'npcs_live': 2 if self.finished else 0}


@pytest.fixture(scope='module')
def graph():
    return LinkGraph()


def app_with(runner, tmp_path):
    app = ScenarioApp(runner=runner)
    os.environ['EAGLEEYE_RUN_DIR'] = str(tmp_path)
    app.batch.settle_s = 0.0
    return app


def spec(**over):
    out = {'kind': 'STRAIGHT', 'count': 2, 'capture': False, 'record': False}
    out.update(over)
    return out


def wait_done(app, timeout=20.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if not app.batch.busy:
            return app.batch.state()
        time.sleep(0.05)
    raise AssertionError('배치가 %.0f초 안에 끝나지 않았다' % timeout)


# ── 설정 검증 ──────────────────────────────────────────────
def test_unknown_kind_is_refused():
    with pytest.raises(cfgmod.ConfigError):
        batchmod.normalize_spec({'kind': 'NOPE'})


def test_count_has_bounds():
    with pytest.raises(cfgmod.ConfigError):
        batchmod.normalize_spec({'kind': 'STRAIGHT', 'count': 0})
    with pytest.raises(cfgmod.ConfigError):
        batchmod.normalize_spec({'kind': 'STRAIGHT', 'count': 1001})


def test_factors_are_filled_from_defaults():
    out = batchmod.normalize_spec({'kind': 'STRAIGHT'})
    assert set(out['factors']) == set(kindsmod.get('STRAIGHT').FACTOR_KEYS)
    assert out['factors']['weather']['mode'] == 'fixed'


def test_road_shape_keeps_the_old_behaviour_by_default():
    """걸지 않은 사람의 배치는 예전 그대로 직선·곡선을 다 모은다.

    `직선 도로만` 은 옆 차선 주행에만 있다 — 직선 주행은 이미 곧은 길만 달리고,
    회전은 교차로 연결로가 정체성이다.
    """
    out = batchmod.normalize_spec({'kind': 'LANE_RELATIVE'})
    assert out['factors']['road_shape'] == {'mode': 'fixed', 'value': 'ANY'}
    assert 'road_shape' not in batchmod.normalize_spec({'kind': 'STRAIGHT'})['factors']


def test_reversed_range_is_refused():
    with pytest.raises(cfgmod.ConfigError):
        batchmod.normalize_spec({'kind': 'STRAIGHT', 'factors': {
            'suspect_kmh': {'mode': 'vary', 'range': [60, 30]}}})


def test_out_of_range_fixed_value_is_refused():
    with pytest.raises(cfgmod.ConfigError):
        batchmod.normalize_spec({'kind': 'STRAIGHT', 'factors': {
            'hour': {'mode': 'fixed', 'value': 99}}})


def test_unknown_choice_is_refused():
    with pytest.raises(cfgmod.ConfigError):
        batchmod.normalize_spec({'kind': 'STRAIGHT', 'factors': {
            'weather': {'mode': 'fixed', 'value': 'WEATHER_TYPE_HAIL'}}})


# ── 뽑기 재현성 ────────────────────────────────────────────
def test_same_seed_same_samples():
    """같은 seed 는 같은 run 을 만든다. **seed 가 실효화됐다는 근거다.**"""
    keys = kindsmod.get('STRAIGHT').FACTOR_KEYS
    settings = batchmod.normalize_spec(spec())['factors']
    catalog = [{'link': 'A', 'start': [0, 0], 'goal': [1, 1], 'length': 200.0},
               {'link': 'B', 'start': [2, 2], 'goal': [3, 3], 'length': 300.0}]
    first = [fac.resolve(keys, settings, fac.run_random(7, i), catalog)
             for i in range(5)]
    again = [fac.resolve(keys, settings, fac.run_random(7, i), catalog)
             for i in range(5)]
    assert first == again


def test_different_seed_different_samples():
    keys = kindsmod.get('STRAIGHT').FACTOR_KEYS
    settings = batchmod.normalize_spec(spec())['factors']
    catalog = [{'link': 'A', 'start': [0, 0], 'goal': [1, 1], 'length': 200.0}]
    a = [fac.resolve(keys, settings, fac.run_random(7, i), catalog)
         for i in range(5)]
    b = [fac.resolve(keys, settings, fac.run_random(8, i), catalog)
         for i in range(5)]
    assert a != b


def test_one_run_is_reproducible_on_its_own():
    """3번째 run 을 앞의 둘 없이 다시 뽑을 수 있어야 한다."""
    keys = kindsmod.get('STRAIGHT').FACTOR_KEYS
    settings = batchmod.normalize_spec(spec())['factors']
    catalog = [{'link': 'A', 'start': [0, 0], 'goal': [1, 1], 'length': 200.0}]
    whole = [fac.resolve(keys, settings, fac.run_random(7, i), catalog)
             for i in range(5)]
    alone = fac.resolve(keys, settings, fac.run_random(7, 2), catalog)
    assert alone == whole[2]


def test_fixed_factor_never_moves():
    keys = kindsmod.get('STRAIGHT').FACTOR_KEYS
    settings = batchmod.normalize_spec(spec(factors={
        'weather': {'mode': 'fixed', 'value': 'WEATHER_TYPE_RAINY'},
        'suspect_kmh': {'mode': 'fixed', 'value': 42.0},
    }))['factors']
    catalog = [{'link': 'A', 'start': [0, 0], 'goal': [1, 1], 'length': 200.0}]
    picked = [fac.resolve(keys, settings, fac.run_random(3, i), catalog)
              for i in range(20)]
    assert {p['weather'] for p in picked} == {'WEATHER_TYPE_RAINY'}
    assert {p['suspect_kmh'] for p in picked} == {42.0}


def test_varied_factor_actually_moves():
    keys = kindsmod.get('STRAIGHT').FACTOR_KEYS
    settings = batchmod.normalize_spec(spec(factors={
        'suspect_kmh': {'mode': 'vary', 'range': [30.0, 50.0]}}))['factors']
    catalog = [{'link': 'A', 'start': [0, 0], 'goal': [1, 1], 'length': 200.0}]
    speeds = {fac.resolve(keys, settings, fac.run_random(3, i), catalog)['suspect_kmh']
              for i in range(20)}
    assert len(speeds) > 10
    assert all(30.0 <= s <= 50.0 for s in speeds)


def test_vary_can_be_narrowed_to_a_few_choices():
    keys = ('weather',)
    settings = fac.normalize_settings(keys, {
        'weather': {'mode': 'vary',
                    'choices': ['WEATHER_TYPE_SUNNY', 'WEATHER_TYPE_RAINY']}})
    got = {fac.resolve(keys, settings, fac.run_random(1, i))['weather']
           for i in range(30)}
    assert got == {'WEATHER_TYPE_SUNNY', 'WEATHER_TYPE_RAINY'}


# ── 카탈로그 ───────────────────────────────────────────────
def test_kiapi_has_candidates_for_each_kind(graph):
    """KIAPI 실측값. 카탈로그 기준을 건드리면 여기서 드러난다.

    후보는 "주행 구간" 이 아니라 "출발점" 이다 — 링크 하나에서 100 m 마다
    여러 개를 뽑는다 (`shapes.CANDIDATE_START_STEP_M`).
    """
    assert len(kindsmod.get('STRAIGHT').catalog(graph)) == 191
    lane = kindsmod.get('LANE_RELATIVE')
    assert len(lane.catalog(graph, {'lane_side': {'mode': 'fixed',
                                                  'value': 'RIGHT_1'}})) == 98
    assert len(lane.catalog(graph, {'lane_side': {'mode': 'fixed',
                                                  'value': 'LEFT_1'}})) == 98
    # 좌우를 섞으면 양쪽이 다 되는 **링크**만 남는다
    assert len(lane.catalog(graph, {'lane_side': {'mode': 'vary'}})) == 49
    # `직선 도로만` 은 곧은 부분 구간에서만 뽑는다 (S15P21A205-218)
    assert len(lane.catalog(graph, {
        'lane_side': {'mode': 'fixed', 'value': 'RIGHT_1'},
        'road_shape': {'mode': 'fixed', 'value': 'STRAIGHT_ONLY'}})) == 85


def test_turn_catalog_splits_by_direction(graph):
    """KIAPI 는 교차로 좌회전 9 · 우회전 6 이다 (실측 2026-09-17).

    전에는 회전을 링크 안의 커브로 찾아 "좌회전 0 · 우회전 3(전부 본선 커브)"
    이었다 — 사용자가 회전을 골라 돌린 run 들이 그래서 휘어진 차선을 달렸다.
    """
    turn = kindsmod.get('TURN')
    left = turn.catalog(graph, {'turn_side': {'mode': 'fixed', 'value': 'LEFT'}})
    right = turn.catalog(graph, {'turn_side': {'mode': 'fixed', 'value': 'RIGHT'}})
    assert len(left) == 9 and len(right) == 6
    assert all(graph.links[c['link']]['intersection'] for c in left + right)


def test_plan_refuses_to_start_without_candidates(tmp_path, monkeypatch):
    """후보가 0 이면 배치를 시작하지 않고 그 사실을 알려야 한다.

    100회를 걸어 놓고 전부 실패하는 것이 최악이다. 맵에 그 방향 교차로가 없는
    경우가 실제로 있다 (V_RHT_Suburb_04 는 교차로 링크 자체가 0개다).
    """
    monkeypatch.setattr(shapes, 'turn_candidates', lambda *a, **k: [])
    app = app_with(FakeRunner(), tmp_path)
    with pytest.raises(cfgmod.ConfigError) as exc:
        app.batch.start(spec(kind='TURN', count=5, factors={
            'turn_side': {'mode': 'fixed', 'value': 'LEFT'}}))
    assert '찾지 못했다' in str(exc.value)


def test_plan_shows_candidates_and_estimates(tmp_path):
    app = app_with(FakeRunner(), tmp_path)
    plan = app.batch.plan(spec(count=100, capture=True))
    # 기본값은 '요청 거리를 채우는 곳만' 이 켜진 것이고, 주행 거리의 기본
    # 설정은 변동(180~400 m)이다. 그래서 기본 미리보기도 **걸러진** 수를 낸다 —
    # 191곳 중 400 m 를 채우는 67곳이다 (KIAPI 실측 2026-09-19).
    assert plan['catalog']['total'] == 191
    assert plan['catalog']['at_m'] == 400.0
    assert plan['candidates'] == 67
    assert len(plan['preview']) == batchmod.PREVIEW_ROWS
    assert plan['estimate']['total_s'] > 0
    assert plan['estimate']['disk_mb'] > 0      # 캡처를 켜면 디스크를 경고한다
    off = app.batch.plan(spec(count=100, capture=False))
    assert off['estimate']['disk_mb'] == 0


# ── 시작 전 확인 — 요청한 주행 거리를 몇 번이나 채우는가 ──
#
# 관리 페이지에서 1000 m 를 고정해 놓고 20회를 돌렸더니 132·276·168 m 로
# 제각각이었다 (사용자 보고 2026-09-18 · S15P21A205-201). 원인은 두 가지고
# 둘 다 여기서 고정한다 — 거리를 채우도록 경로를 늘리는 것과, 못 채우는
# 경우를 **시작 전에** 알리는 것이다.
def test_plan_counts_runs_that_reach_the_requested_distance(tmp_path):
    app = app_with(FakeRunner(), tmp_path)
    plan = app.batch.plan(spec(kind='LANE_RELATIVE', count=20,
                               require_full_distance=False, factors={
        'drive_m': {'mode': 'fixed', 'value': 1000.0},
        'lane_side': {'mode': 'fixed', 'value': 'RIGHT_1'},
    }))
    drive = plan['drive']
    assert drive['checked'] == 20
    assert drive['estimated'] is False
    assert drive['requested_m'] == 1000.0
    # KIAPI 에서는 다 채우지 못한다. **그 사실이 숫자로 나와야 한다** —
    # 못 채운다는 것보다 모른 채 시작하는 것이 문제였다.
    assert 0 < drive['full'] < 20
    assert drive['full'] + drive['short'] == 20
    assert sum(r['count'] for r in drive['reasons']) == drive['short']
    assert all(r['label'] for r in drive['reasons'])


def test_plan_previews_a_straight_only_lane_batch(tmp_path):
    """`직선 도로만` 도 미리보기가 그대로 돈다 — 후보만 좁아진다.

    걸어 둔 run 이 실제로 곧은 길을 달리는지는 시작 전에 보여야 한다
    (S15P21A205-218).
    """
    app = app_with(FakeRunner(), tmp_path)
    plan = app.batch.plan(spec(kind='LANE_RELATIVE', count=10, factors={
        'drive_m': {'mode': 'fixed', 'value': 200.0},
        'lane_side': {'mode': 'fixed', 'value': 'RIGHT_1'},
        'road_shape': {'mode': 'fixed', 'value': 'STRAIGHT_ONLY'},
    }))
    wide = app.batch.plan(spec(kind='LANE_RELATIVE', count=10, factors={
        'drive_m': {'mode': 'fixed', 'value': 200.0},
        'lane_side': {'mode': 'fixed', 'value': 'RIGHT_1'},
    }))
    assert 0 < plan['catalog']['total'] < wide['catalog']['total']
    assert plan['candidates'] > 0
    assert plan['error'] is None
    assert len(plan['preview']) == 10
    for row in plan['preview']:
        assert row['intent']['road_shape'] == 'STRAIGHT_ONLY'
        assert row['intent']['bend_max_deg'] <= shapes.STRAIGHT_TOL_DEG


def test_probe_budget_counts_new_routes_not_the_warm_cache(tmp_path):
    """한도는 **새로 뽑아 보는 횟수**다 — 캐시 크기가 아니다.

    거르기가 후보 수만큼(KIAPI 98개) 캐시를 데워 놓으므로, 캐시 크기를 세면
    한도(60)가 시작부터 넘어 첫 run 에서 끊긴다. 그러면 미리보기의 "몇 회가
    채우는가" 가 통째로 사라진다 (실측 2026-09-19 — `drive` 가 None 이었다).
    """
    app = app_with(FakeRunner(), tmp_path)
    plan = app.batch.plan(spec(kind='LANE_RELATIVE', count=5, factors={
        # 거르기를 켠 채 거리를 흔든다 — 캐시는 데워지고 run 열쇠는 안 맞는다
        'drive_m': {'mode': 'vary', 'range': [200.0, 900.0]},
        'lane_side': {'mode': 'fixed', 'value': 'RIGHT_1'},
    }))
    assert plan['catalog']['kept'] > batchmod.PLAN_PROBE_MAX / 2, (
        '캐시가 한도보다 넉넉히 데워져야 이 시험이 뜻이 있다')
    assert plan['drive'] is not None
    assert plan['drive']['checked'] == 5
    assert plan['drive']['estimated'] is False


def test_short_run_range_excludes_runs_that_reached(tmp_path):
    """"미달 run 의 거리" 에 요청을 채운 run 이 섞이면 안 된다.

    전체에서 최소·최대를 냈더니 400 m 요청에 "미달 run 의 실제 거리
    202 ~ 402 m" 가 찍혔다 — 402 m 는 채운 run 이다 (2026-09-18).
    """
    app = app_with(FakeRunner(), tmp_path)
    plan = app.batch.plan(spec(kind='LANE_RELATIVE', count=20,
                               require_full_distance=False, factors={
        'drive_m': {'mode': 'fixed', 'value': 400.0},
        'lane_side': {'mode': 'fixed', 'value': 'RIGHT_1'},
    }))
    drive = plan['drive']
    assert drive['short'] > 0, '미달이 하나도 없으면 이 테스트가 뜻이 없다'
    # 미달 run 의 최대 거리는 요청보다 짧아야 한다
    assert drive['short_max_m'] < drive['requested_m']
    assert drive['short_min_m'] <= drive['short_avg_m'] <= drive['short_max_m']
    # 전체 범위는 채운 run 을 품으므로 요청 언저리까지 간다
    assert drive['reached_max_m'] >= drive['requested_m']


def test_plan_reports_how_many_places_can_reach_the_distance(tmp_path):
    """run 별 집계만으로는 뽑기 탓인지 맵 한계인지 가릴 수 없다.

    5세트에서 3회만 400 m 를 채운 것을 보고 "맵에 그렇게 조건이 적나" 를
    물었는데, 실제로는 그 5번의 뽑기가 그랬을 뿐이었다 (사용자 물음 2026-09-18).

    후보가 한계보다 많으면 **고르게 뽑은 표본**으로 낸다 — 앞쪽만 보면 긴 후보에
    치우쳐 실제보다 후하게 나온다.
    """
    app = app_with(FakeRunner(), tmp_path)
    plan = app.batch.plan(spec(kind='LANE_RELATIVE', count=5,
                               require_full_distance=False, factors={
        'drive_m': {'mode': 'fixed', 'value': 400.0},
        'lane_side': {'mode': 'fixed', 'value': 'RIGHT_1'},
    }))
    places = plan['drive']['places']
    assert places['total'] == plan['candidates']
    assert places['sampled'] is (places['total'] > batchmod.CATALOG_PROBE_MAX)
    assert places['checked'] == min(places['total'], batchmod.CATALOG_PROBE_MAX)
    assert 0 < places['full'] <= places['checked']
    assert 0.0 < places['ratio'] <= 1.0
    # 규모(5)보다 훨씬 많은 곳을 확인한다 — 그것이 이 줄의 존재 이유다
    assert places['checked'] > plan['drive']['checked']


def test_every_run_reaches_the_distance_when_required(tmp_path):
    """기본값은 **미달 run 을 아예 만들지 않는 것**이다.

    "5회 중 4회" 를 보고 "무조건 지정한 횟수를 채우게 할 수 없나" 를 물었다
    (사용자 요구 2026-09-18). 뽑기를 건드리는 대신 후보 목록에서 거른다.
    """
    app = app_with(FakeRunner(), tmp_path)
    raw = spec(kind='LANE_RELATIVE', count=20, factors={
        'drive_m': {'mode': 'fixed', 'value': 400.0},
        'lane_side': {'mode': 'fixed', 'value': 'RIGHT_1'},
    })
    assert batchmod.normalize_spec(raw)['require_full_distance'] is True
    plan = app.batch.plan(raw)

    assert plan['drive']['short'] == 0
    assert plan['drive']['full'] == plan['drive']['checked'] == 20
    assert all(not r['intent']['drive_short_reason'] for r in plan['preview'])

    # 대가는 장소가 준다는 것이다 — 그 수를 화면이 보여 줘야 한다
    info = plan['catalog']
    assert info['filtered'] is True
    assert 0 < info['kept'] < info['total']
    assert plan['candidates'] == info['kept']
    # 이미 걸러 냈으므로 맵 달성률은 물어볼 것이 없다
    assert plan['drive']['places'] is None


def test_filtering_works_when_only_the_distance_varies(tmp_path):
    """주행 거리가 변동이어도 거른다 — **가장 먼 거리**를 기준으로 본다.

    예전에는 여기서 손을 뗐다. 그런데 주행 거리의 기본 설정이 변동이라, 사람이
    '채우는 곳만' 을 골라도 보통은 아무 일도 일어나지 않았다 (사용자 보고
    2026-09-19 — Sangam 380~400 m 5세트에서 1회가 240 m 만 달렸다).

    짧은 거리는 먼 거리를 채우는 자리에서 언제나 된다. 그래서 최댓값 하나만
    확인하면 범위 안 어느 값에도 걸리지 않는다.
    """
    app = app_with(FakeRunner(), tmp_path)
    plan = app.batch.plan(spec(kind='LANE_RELATIVE', count=5, factors={
        'drive_m': {'mode': 'vary', 'range': [200.0, 900.0]},
        'lane_side': {'mode': 'fixed', 'value': 'RIGHT_1'},
    }))
    info = plan['catalog']
    assert info['filtered'] is True
    assert info['why'] is None
    # **표본의 최댓값이 아니라 설정의 최댓값**이다. 규모를 늘렸을 뿐인데
    # 걸러진 후보가 달라지면 안 된다.
    assert info['at_m'] == 900.0
    assert info['varied'] is True
    assert 0 < info['kept'] < info['total']
    assert plan['candidates'] == info['kept']
    # 걸렀으니 미달이 없다 — 이것이 이 손잡이의 존재 이유다
    assert plan['drive']['short'] == 0


def test_filtering_is_skipped_when_another_factor_varies(tmp_path):
    """거리 말고 다른 요소가 경로를 좌우하면 "이 후보가 되는가" 가 안 정해진다.

    차선 방향을 흔들면 후보마다 되는 쪽이 다르다. 조용히 거르지 않고 까닭을
    남긴다 — 화면이 그것을 말한다.
    """
    app = app_with(FakeRunner(), tmp_path)
    plan = app.batch.plan(spec(kind='LANE_RELATIVE', count=5, factors={
        'drive_m': {'mode': 'fixed', 'value': 400.0},
        'lane_side': {'mode': 'vary', 'choices': ['RIGHT_1', 'LEFT_1']},
    }))
    info = plan['catalog']
    assert info['filtered'] is False
    assert info['why'] == 'varies'
    assert plan['candidates'] == info['total']


def test_start_says_why_when_no_place_reaches_the_distance(tmp_path, monkeypatch):
    """후보는 있는데 요청 거리를 채우는 곳이 없을 때.

    "맵을 바꾸라" 는 엉뚱한 안내가 나가면 안 된다 — 고칠 것은 거리다.
    """
    app = app_with(FakeRunner(), tmp_path)
    kind = kindsmod.get('LANE_RELATIVE')
    monkeypatch.setattr(kind, 'drive_plan',
                        lambda *a, **k: {'drive_requested_m': 400.0,
                                         'drive_reached_m': 100.0,
                                         'drive_short_reason': 'kind_breaks'})
    with pytest.raises(cfgmod.ConfigError) as exc:
        app.batch.start(spec(kind='LANE_RELATIVE', count=3, factors={
            'drive_m': {'mode': 'fixed', 'value': 400.0},
            'lane_side': {'mode': 'fixed', 'value': 'RIGHT_1'},
        }))
    assert '주행 거리를 채우는 곳이 없다' in str(exc.value)


def test_place_count_uses_the_longest_distance_when_it_varies(tmp_path):
    """거리가 변동이어도 맵 달성률은 낼 수 있다 — 가장 먼 거리로 보면 된다.

    이 수가 없으면 "5회 중 4회" 가 뽑기 탓인지 맵 한계인지 가릴 수 없다. 어느
    거리로 본 수인지를 같이 내보내야 화면이 그것을 밝힐 수 있다.
    """
    app = app_with(FakeRunner(), tmp_path)
    plan = app.batch.plan(spec(kind='LANE_RELATIVE', count=5,
                               require_full_distance=False, factors={
        'drive_m': {'mode': 'vary', 'range': [200.0, 900.0]},
        'lane_side': {'mode': 'fixed', 'value': 'RIGHT_1'},
    }))
    places = plan['drive']['places']
    assert places is not None
    assert places['at_m'] == 900.0
    assert 0 < places['full'] <= places['checked']


def test_place_count_is_skipped_when_another_factor_varies(tmp_path):
    """차선 방향이 흔들리면 "몇 곳" 이 무엇에 대한 수인지 정해지지 않는다."""
    app = app_with(FakeRunner(), tmp_path)
    plan = app.batch.plan(spec(kind='LANE_RELATIVE', count=5,
                               require_full_distance=False, factors={
        'drive_m': {'mode': 'fixed', 'value': 400.0},
        'lane_side': {'mode': 'vary', 'choices': ['RIGHT_1', 'LEFT_1']},
    }))
    assert plan['drive']['places'] is None


def test_plan_skips_the_check_for_kinds_without_drive_distance(tmp_path):
    app = app_with(FakeRunner(), tmp_path)
    plan = app.batch.plan(spec(kind='TURN', count=5, factors={
        'turn_side': {'mode': 'fixed', 'value': 'RIGHT'}}))
    # 회전은 주행 거리를 흔들지 않는다 — 물음 자체가 성립하지 않는다
    assert plan['drive'] is None


def test_start_does_not_redo_the_check(tmp_path, monkeypatch):
    """시작 버튼이 확인을 다시 돌리면 몇십 초가 그냥 늦어진다.

    사람은 이미 미리보기를 보고 누른 것이다. 여기서 도는 것은 설정 검사뿐이다.
    """
    app = app_with(FakeRunner(), tmp_path)
    calls = []
    real = app.batch._probe_drive
    monkeypatch.setattr(app.batch, '_probe_drive',
                        lambda *a, **k: calls.append(1) or real(*a, **k))
    app.batch.start(spec(count=1))
    wait_done(app)
    assert calls == []


# ── 유형이 만든 run ────────────────────────────────────────
def test_lane_kind_builds_a_separate_suspect_route(graph):
    kind = kindsmod.get('LANE_RELATIVE')
    settings = batchmod.normalize_spec(spec(kind='LANE_RELATIVE'))['factors']
    catalog = kind.catalog(graph, settings)
    picked = fac.resolve(kind.FACTOR_KEYS, settings, fac.run_random(11, 0), catalog)
    built = kind.build(graph, picked, catalog)

    assert built['suspect_route'] is not None
    assert built['suspect_route']['link_path'] != built['route']['link_path']
    median, lo, hi = built['suspect_route'] and __import__(
        'eagleeye_scenario.mgeo.shapes', fromlist=['x']).lane_separation(
            built['route']['points'], built['suspect_route']['points'])
    # 한 칸 옆이다 — 차선 폭 근처이고, 붙어 있지도 두 칸 떨어져 있지도 않다
    assert 3.0 <= median <= 5.5, median
    assert lo >= 3.0
    assert built['intent']['lane_side'] == 'RIGHT_1'


def test_same_lane_has_no_separate_route(graph):
    kind = kindsmod.get('LANE_RELATIVE')
    settings = batchmod.normalize_spec(spec(kind='LANE_RELATIVE', factors={
        'lane_side': {'mode': 'fixed', 'value': 'SAME'}}))['factors']
    catalog = kind.catalog(graph, settings)
    picked = fac.resolve(kind.FACTOR_KEYS, settings, fac.run_random(11, 0), catalog)
    built = kind.build(graph, picked, catalog)
    assert built['suspect_route'] is None
    assert built['intent']['lane_side'] == 'SAME'


def test_turn_route_turns_the_requested_way_at_an_intersection(graph):
    """회전 run 은 **교차로를 지나야** 한다. 휘어진 차선 주행이 아니다."""
    kind = kindsmod.get('TURN')
    settings = batchmod.normalize_spec(spec(kind='TURN'))['factors']
    catalog = kind.catalog(graph, settings)
    assert catalog
    for i in range(5):
        picked = fac.resolve(kind.FACTOR_KEYS, settings, fac.run_random(5, i), catalog)
        built = kind.build(graph, picked, catalog)
        intent = built['intent']
        assert intent['turn_side'] == 'RIGHT'
        assert intent['turn_deg'] < -shapes.TURN_MIN_DEG
        # 회전 앞에 직선 진입이 있어야 한다 — 커브에서 스폰하면 주행이 깨진다
        assert intent['turn_s'][0] >= shapes.TURN_APPROACH_MIN_M
        # 경로가 교차로 연결로를 밟는다
        assert intent['base_link'] in built['route']['link_path']
        assert graph.links[intent['base_link']]['intersection']


def test_turn_keeps_the_suspect_in_front_of_the_intersection(graph):
    """SUSPECT 는 추적 간격만큼 앞에서 출발한다 — 진입 직선 안이어야 한다.

    간격이 진입보다 길면 SUSPECT 가 **교차로 안에서** 스폰돼 회전이 반쪽이 된다.
    그래서 간격을 진입 직선 안으로 줄이고, 줄였다는 사실을 기록에 남긴다.
    """
    kind = kindsmod.get('TURN')
    settings = batchmod.normalize_spec(spec(kind='TURN', factors={
        'gap_m': {'mode': 'fixed', 'value': 90.0}}))['factors']
    catalog = kind.catalog(graph, settings)
    for i in range(len(catalog)):
        picked = fac.resolve(kind.FACTOR_KEYS, settings, fac.run_random(7, i),
                             catalog)
        built = kind.build(graph, picked, catalog)
        gap = built['config']['patrol']['gap_m']
        approach = built['intent']['approach_m']
        assert gap <= approach - kind.GAP_MARGIN_M + 1e-6, (approach, gap)
        assert built['intent']['gap_requested_m'] == 90.0, '줄인 사실이 남아야 한다'
        assert built['intent']['gap_m'] == gap


def test_turn_keeps_a_gap_that_already_fits(graph):
    kind = kindsmod.get('TURN')
    settings = batchmod.normalize_spec(spec(kind='TURN', factors={
        'gap_m': {'mode': 'fixed', 'value': 18.0},
        'location': {'mode': 'fixed', 'value': 0}}))['factors']
    catalog = kind.catalog(graph, settings)
    picked = fac.resolve(kind.FACTOR_KEYS, settings, fac.run_random(7, 0), catalog)
    built = kind.build(graph, picked, catalog)
    assert built['config']['patrol']['gap_m'] == 18.0
    assert built['intent']['gap_requested_m'] is None


def test_drive_length_is_varied_but_capped_by_the_candidate(graph):
    kind = kindsmod.get('STRAIGHT')
    settings = batchmod.normalize_spec(spec(factors={
        'drive_m': {'mode': 'vary', 'range': [100.0, 200.0]},
        'location': {'mode': 'fixed', 'value': 0}}))['factors']
    catalog = kind.catalog(graph, settings)
    lengths = []
    for i in range(6):
        picked = fac.resolve(kind.FACTOR_KEYS, settings, fac.run_random(9, i), catalog)
        built = kind.build(graph, picked, catalog)
        lengths.append(built['route']['length'])
    assert len(set(round(v) for v in lengths)) > 1
    assert max(lengths) <= catalog[0]['length'] + 5.0


def test_disturbance_off_means_no_zone(graph):
    kind = kindsmod.get('STRAIGHT')
    settings = batchmod.normalize_spec(spec())['factors']
    catalog = kind.catalog(graph, settings)
    picked = fac.resolve(kind.FACTOR_KEYS, settings, fac.run_random(2, 0), catalog)
    assert kind.build(graph, picked, catalog)['zones'] == []


def test_disturbance_on_covers_the_route(graph):
    kind = kindsmod.get('STRAIGHT')
    settings = batchmod.normalize_spec(spec(factors={
        'disturbance': {'mode': 'fixed', 'value': 'SWERVE'}}))['factors']
    catalog = kind.catalog(graph, settings)
    picked = fac.resolve(kind.FACTOR_KEYS, settings, fac.run_random(2, 0), catalog)
    zones = kind.build(graph, picked, catalog)['zones']
    assert len(zones) == 1 and zones[0]['type'] == 'SWERVE'


def _zone_of(graph, factors, kind_key='STRAIGHT', index=0):
    """요소 설정 하나로 만들어지는 주입 구간. 없으면 None."""
    kind = kindsmod.get(kind_key)
    settings = batchmod.normalize_spec(spec(factors=factors))['factors']
    catalog = kind.catalog(graph, settings)
    picked = fac.resolve(kind.FACTOR_KEYS, settings,
                         fac.run_random(2, index), catalog)
    zones = kind.build(graph, picked, catalog)['zones']
    return zones[0] if zones else None


def test_disturbance_params_default_to_weak_and_frequent(graph):
    """건드리지 않으면 **약하게 자주** 쏜다 — 주입 유형과 무관하게 같은 값이다.

    유형 표의 값(사행 0.5 · 0.8초 · 3초)은 한 발이 크고 뜸해서 주입 순간만
    튀고 그 사이는 정상 주행과 같다. 대량 수집은 구간을 통째로 모은다.
    """
    for name in ('SWERVE', 'HARD_BRAKE', 'HAND_BRAKE'):
        zone = _zone_of(graph, {'disturbance': {'mode': 'fixed', 'value': name}})
        got = (zone['magnitude'], zone['duration'], zone['interval'])
        assert got == (0.1, 0.6, 1.5), name


def test_disturbance_params_fall_back_to_the_type_when_emptied(graph):
    """칸을 비우면 유형이 정한 세기를 쓴다 — 유형마다 다른 그 값이다.

    화면의 빈 칸은 `null` 로 온다 (`app.js` 의 numOrNull).
    """
    for name in ('SWERVE', 'HARD_BRAKE', 'HAND_BRAKE'):
        zone = _zone_of(graph, {
            'disturbance': {'mode': 'fixed', 'value': name},
            'disturbance_magnitude': {'mode': 'fixed', 'value': None},
            'disturbance_duration': {'mode': 'fixed', 'value': None},
            'disturbance_interval': {'mode': 'fixed', 'value': None}})
        type_spec = cfgmod.DISTURBANCE_TYPES[name]
        assert zone['magnitude'] == type_spec['magnitude'], name
        assert zone['duration'] == type_spec['duration'], name
        assert zone['interval'] == cfgmod.ZONE_DEFAULTS['interval'], name


def test_disturbance_params_can_be_fixed(graph):
    """적어 둔 값이 그대로 구간에 실린다 — 유형 기본값을 덮는다."""
    zone = _zone_of(graph, {
        'disturbance': {'mode': 'fixed', 'value': 'SWERVE'},
        'disturbance_magnitude': {'mode': 'fixed', 'value': 1.2},
        'disturbance_duration': {'mode': 'fixed', 'value': 2.0},
        'disturbance_interval': {'mode': 'fixed', 'value': 0.5}})
    assert (zone['magnitude'], zone['duration'], zone['interval']) == (1.2, 2.0, 0.5)
    # 설정 검증을 지나서도 남아야 실제 주행에 나간다
    assert cfgmod.normalize_zone(zone)['magnitude'] == 1.2


def test_disturbance_magnitude_zero_is_not_empty(graph):
    """0 은 "비운 것" 이 아니다 — 구간은 걸되 흔들지 않는 대조군을 만들 수 있다."""
    zone = _zone_of(graph, {
        'disturbance': {'mode': 'fixed', 'value': 'SWERVE'},
        'disturbance_magnitude': {'mode': 'fixed', 'value': 0.0}})
    assert zone['magnitude'] == 0.0


def test_disturbance_params_vary_run_to_run(graph):
    """변동으로 두면 run 마다 다른 세기로 쏜다 — 범위 안에서."""
    factors = {
        'disturbance': {'mode': 'fixed', 'value': 'SWERVE'},
        'disturbance_magnitude': {'mode': 'vary', 'range': [0.2, 0.9]},
        'disturbance_interval': {'mode': 'vary', 'range': [1.0, 4.0]}}
    mags, intervals = set(), set()
    for i in range(6):
        zone = _zone_of(graph, factors, index=i)
        mags.add(zone['magnitude'])
        intervals.add(zone['interval'])
        assert 0.2 <= zone['magnitude'] <= 0.9
        assert 1.0 <= zone['interval'] <= 4.0
        # 흔들지 않은 것은 기본값 그대로다
        assert zone['duration'] == fac.DEFAULT_SETTINGS[
            'disturbance_duration']['value']
    assert len(mags) > 1 and len(intervals) > 1


def test_disturbance_params_are_refused_outside_the_range(graph):
    with pytest.raises(cfgmod.ConfigError):
        batchmod.normalize_spec(spec(factors={
            'disturbance_interval': {'mode': 'fixed', 'value': 0.0}}))
    with pytest.raises(cfgmod.ConfigError):
        batchmod.normalize_spec(spec(factors={
            'disturbance_duration': {'mode': 'vary', 'range': [1.0, 99.0]}}))


def test_every_kind_can_set_the_disturbance_params():
    """주입을 쓰는 유형은 크기·지속·간격도 같이 쓴다.

    한 유형만 빠지면 같은 사행이 유형에 따라 조절되기도 안 되기도 한다.
    """
    for key, described in kindsmod.describe().items():
        if 'disturbance' not in described['factors']:
            continue
        for name in kindsmod.DISTURBANCE_KEYS:
            assert name in described['factors'], (key, name)
        for name in kindsmod.DISTURBANCE_KEYS[1:]:
            # 유형이 달라도 기본값은 하나다. 유형별로 갈리면 "같은 설정으로
            # 모았다" 가 유형 사이에서 성립하지 않는다.
            assert (described['factor_specs'][name]['default_setting']
                    == fac.DEFAULT_SETTINGS[name]), (key, name)
            # 비울 수 있어야 유형 기본값으로 되돌릴 길이 남는다
            assert described['factor_specs'][name]['nullable'] is True


# ── 배치 실행 ──────────────────────────────────────────────
def test_runs_the_whole_queue(tmp_path):
    runner = FakeRunner(outcomes=['END'])
    app = app_with(runner, tmp_path)
    app.batch.start(spec(count=4))
    state = wait_done(app)
    assert state['status'] == 'DONE'
    assert state['ok'] == 4 and state['failed'] == 0
    assert len(runner.calls) == 4
    # run 마다 정지까지 부른다 — 차를 세우지 않으면 다음 run 이 굴러가는 차 위에서 시작한다
    assert runner.stopped >= 4


def test_each_run_gets_its_own_seed_and_intent(tmp_path):
    runner = FakeRunner(outcomes=['END'])
    app = app_with(runner, tmp_path)
    app.batch.start(spec(count=3))
    wait_done(app)
    seeds = [c['extra_meta']['batch']['run_seed'] for c in runner.calls]
    assert seeds == ['20260930:0', '20260930:1', '20260930:2']
    for call in runner.calls:
        assert call['extra_meta']['intent']['kind'] == 'STRAIGHT'
        assert call['extra_meta']['batch']['count'] == 3


def test_runs_land_under_the_batch_directory(tmp_path):
    runner = FakeRunner(outcomes=['END'])
    app = app_with(runner, tmp_path)
    app.batch.start(spec(count=2))
    state = wait_done(app)
    assert os.path.basename(state['dir']).endswith('-batch-straight')
    for call in runner.calls:
        assert call['run_dir'] == state['dir']


def test_failure_does_not_stop_the_batch(tmp_path):
    """3번째가 죽어도 나머지가 돌아야 한다 (스펙 §7.3 의 존재 이유)."""
    runner = FakeRunner(outcomes=['END', 'END', 'ABORT_OFFSET', 'END', 'END'])
    app = app_with(runner, tmp_path)
    app.batch.start(spec(count=5, retries=0))
    state = wait_done(app)
    assert state['status'] == 'DONE'
    assert state['ok'] == 4 and state['failed'] == 1
    assert len(runner.calls) == 5


def test_start_failure_is_recorded_and_skipped(tmp_path):
    runner = FakeRunner(outcomes=['END'], fail_start={2})
    app = app_with(runner, tmp_path)
    app.batch.start(spec(count=3, retries=0))
    state = wait_done(app)
    assert state['ok'] == 2 and state['failed'] == 1
    reasons = [r['reason'] for r in state['runs'] if r['result'] == 'fail']
    assert '기동 실패' in reasons[0]


def test_retry_uses_a_different_sample(tmp_path):
    runner = FakeRunner(outcomes=['ABORT_OFFSET', 'END'])
    app = app_with(runner, tmp_path)
    app.batch.start(spec(count=1, retries=1))
    state = wait_done(app)
    assert state['ok'] == 1
    seeds = [c['extra_meta']['batch']['run_seed'] for c in runner.calls]
    assert seeds[0] != seeds[1]


def test_consecutive_failures_stop_the_batch(tmp_path):
    """시뮬레이터가 죽은 채로 297번을 헛돌지 않는다."""
    runner = FakeRunner(outcomes=['ABORT_OFFSET'])
    app = app_with(runner, tmp_path)
    app.batch.start(spec(count=50, retries=0, stop_after_fails=3))
    state = wait_done(app)
    assert state['status'] == 'FAILED'
    assert state['failed'] == 3
    assert len(runner.calls) == 3
    assert '연속' in state['message']


def test_timeout_is_a_failure(tmp_path):
    runner = FakeRunner(outcomes=['HANG'])
    app = app_with(runner, tmp_path)
    app.batch.settle_s = 0.0
    # 한도를 직접 낮춘다 — 실제 한도(경로 길이 기준)는 100초쯤이라 테스트가 못 기다린다
    original = batchmod.run_timeout
    batchmod.run_timeout = lambda *a, **k: 0.2
    batchmod.START_TIMEOUT_S, keep = 0.2, batchmod.START_TIMEOUT_S
    try:
        app.batch.start(spec(count=1, retries=0))
        state = wait_done(app, timeout=30.0)
    finally:
        batchmod.run_timeout = original
        batchmod.START_TIMEOUT_S = keep
    assert state['failed'] == 1
    assert '시간 초과' in state['runs'][0]['reason']


def test_stop_ends_the_batch_early(tmp_path):
    runner = FakeRunner(outcomes=['END'], delay=0.4)
    app = app_with(runner, tmp_path)
    app.batch.settle_s = 0.2
    app.batch.start(spec(count=20))
    time.sleep(0.6)
    state = app.batch.stop()
    assert state['status'] in ('DONE', 'STOPPING')
    done = wait_done(app)
    assert done['index'] < 20


def test_batch_index_is_written(tmp_path):
    runner = FakeRunner(outcomes=['END', 'ABORT_OFFSET', 'END'])
    app = app_with(runner, tmp_path)
    app.batch.start(spec(count=3, retries=0))
    state = wait_done(app)
    path = os.path.join(state['dir'], 'batch.json')
    assert os.path.exists(path), 'batch.json 이 없으면 100개 run 을 사람이 분류해야 한다'
    with io.open(path, encoding='utf-8') as f:
        index = json.load(f)
    assert index['kind'] == 'STRAIGHT'
    assert index['count'] == 3
    assert index['ok'] == 2 and index['failed'] == 1
    assert len(index['runs']) == 3
    assert index['runs'][0]['intent']['kind'] == 'STRAIGHT'
    assert index['factors']['weather']['mode'] == 'fixed'


def test_manual_start_is_blocked_while_batching(tmp_path):
    runner = FakeRunner(outcomes=['END'], delay=0.5)
    app = app_with(runner, tmp_path)
    app.batch.settle_s = 0.2
    app.batch.start(spec(count=5))
    time.sleep(0.2)
    with pytest.raises(cfgmod.ConfigError) as exc:
        app.start()
    assert '대량 수집' in str(exc.value)
    app.batch.stop()


def test_lane_batch_passes_the_suspect_route_to_the_runner(tmp_path):
    runner = FakeRunner(outcomes=['END'])
    app = app_with(runner, tmp_path)
    app.batch.start(spec(kind='LANE_RELATIVE', count=2))
    wait_done(app)
    for call in runner.calls:
        assert call['suspect_route'] is not None
        assert call['suspect_route']['lane_side'] == 'right'
        # 기준 경로와 다른 링크를 탄다
        assert (call['suspect_route']['link_path']
                != call['route']['link_path'])


def test_capture_flag_reaches_the_runner(tmp_path):
    runner = FakeRunner(outcomes=['END'])
    app = app_with(runner, tmp_path)
    app.batch.start(spec(count=1, capture=False))
    wait_done(app)
    assert runner.calls[0]['config']['capture'] is False


def test_manual_settings_are_restored_after_the_batch(tmp_path):
    """배치는 run 마다 설정을 덮는다. 끝나면 사람이 만져 둔 값으로 돌아와야 한다."""
    runner = FakeRunner(outcomes=['END'])
    app = app_with(runner, tmp_path)
    app.update_config({'environment': {'weather': 'WEATHER_TYPE_SNOWY', 'hour': 3},
                       'patrol': {'gap_m': 44.0}})
    before = dict(app.config['environment']), app.config['patrol']['gap_m']

    app.batch.start(spec(count=2, factors={
        'weather': {'mode': 'fixed', 'value': 'WEATHER_TYPE_RAINY'},
        'gap_m': {'mode': 'fixed', 'value': 12.0}}))
    wait_done(app)

    assert runner.calls[0]['config']['environment']['weather'] == 'WEATHER_TYPE_RAINY'
    assert (dict(app.config['environment']), app.config['patrol']['gap_m']) == before


# ── 화면에 보이는 경로 ─────────────────────────────────────
#
# 배치는 run 마다 `app` 의 경로와 주입 구간을 갈아끼운다. 브라우저는 그 사실을
# 세대 번호(`route_rev`)로만 알 수 있고, 그것이 없으면 대량 수집 중에는 차량만
# 움직이고 경로는 배치 전 상태로 남는다.
def _watch_route(app, runner):
    """run 이 기동되는 순간의 경로 화면을 모은다."""
    seen = []
    original = runner.start

    def start(config, route, **kw):
        seen.append({'rev': app.route_rev, 'view': app.route_view()})
        return original(config, route, **kw)

    runner.start = start
    return seen


def test_route_rev_rises_with_every_run(tmp_path):
    """run 이 바뀌면 세대가 오른다. **화면이 경로를 다시 받는 유일한 신호다.**"""
    runner = FakeRunner(outcomes=['END'])
    app = app_with(runner, tmp_path)
    seen = _watch_route(app, runner)
    app.batch.start(spec(count=3))
    wait_done(app)

    revs = [s['rev'] for s in seen]
    assert len(revs) == 3
    assert revs == sorted(revs)
    assert len(set(revs)) == 3, revs


def test_running_run_route_is_visible(tmp_path):
    """도는 run 의 경로가 화면용 응답에 그대로 나온다."""
    runner = FakeRunner(outcomes=['END'])
    app = app_with(runner, tmp_path)
    seen = _watch_route(app, runner)
    app.batch.start(spec(count=2))
    wait_done(app)

    assert len(seen) == 2
    for got, call in zip(seen, runner.calls):
        view = got['view']
        assert view is not None
        assert view['links'] == call['route']['link_path']
        assert len(view['points']) > 1
        # 솎아 보내도 **끝점은 남는다** — 경로가 도착점 못 미쳐 끊기면 안 된다
        last = call['route']['points'][-1]
        assert view['points'][-1] == [round(last[0], 2), round(last[1], 2)]


def test_running_run_zones_are_visible(tmp_path):
    """주입 구간이 있는 run 이면 구간도 같이 보인다."""
    runner = FakeRunner(outcomes=['END'])
    app = app_with(runner, tmp_path)
    seen = _watch_route(app, runner)
    app.batch.start(spec(count=2, factors={
        'disturbance': {'mode': 'fixed', 'value': 'SWERVE'}}))
    wait_done(app)

    for got in seen:
        zones = got['view']['zones']
        assert len(zones) == 1 and zones[0]['type'] == 'SWERVE'
        # 경로 위 호길이가 채워져 있어야 화면이 구간을 덧칠할 수 있다
        assert zones[0]['s_start'] is not None
        assert not zones[0]['off_route']


def test_suspect_route_is_visible_when_it_differs(tmp_path):
    """옆 차선 주행은 SUSPECT 가 다른 길을 탄다. 그 길도 화면에 실린다."""
    runner = FakeRunner(outcomes=['END'])
    app = app_with(runner, tmp_path)
    seen = _watch_route(app, runner)
    app.batch.start(spec(kind='LANE_RELATIVE', count=1))
    wait_done(app)

    view = seen[0]['view']
    assert view['suspect_points'], '옆 차선 run 인데 SUSPECT 경로가 비었다'
    assert view['suspect_points'] != view['points']


def test_no_suspect_route_means_no_extra_line(tmp_path):
    """같은 길을 타는 유형이면 `null` 이다 — 겹친 선을 두 번 그리지 않는다."""
    runner = FakeRunner(outcomes=['END'])
    app = app_with(runner, tmp_path)
    seen = _watch_route(app, runner)
    app.batch.start(spec(count=1))
    wait_done(app)

    assert seen[0]['view']['suspect_points'] is None


def test_route_rev_rises_when_the_batch_restores(tmp_path):
    """배치가 끝나며 경로를 되돌린다. 알리지 않으면 마지막 run 이 화면에 남는다."""
    runner = FakeRunner(outcomes=['END'])
    app = app_with(runner, tmp_path)
    seen = _watch_route(app, runner)
    app.batch.start(spec(count=2))
    wait_done(app)

    assert app.route_rev > seen[-1]['rev']
    # 배치 전에 경로가 없었으므로 되돌린 뒤에도 없다
    assert app.route_view() is None


def test_route_view_rev_matches_the_state(tmp_path):
    """상태와 경로가 같은 세대를 말한다. 어긋나면 화면이 한 세대를 건너뛴다."""
    runner = FakeRunner(outcomes=['END'])
    app = app_with(runner, tmp_path)
    seen = _watch_route(app, runner)
    app.batch.start(spec(count=1))
    wait_done(app)

    assert seen[0]['view']['rev'] == seen[0]['rev']
    assert app.state()['route_rev'] == app.route_rev


def test_zone_edits_raise_the_rev(tmp_path):
    """수동 편집도 같은 길을 탄다 — 구간만 바꿔도 화면은 경로를 다시 받는다."""
    app = app_with(FakeRunner(), tmp_path)
    graph = app.graph()
    link = next(iter(graph.links.values()))
    app.set_route(link['points'][0], link['points'][-1])
    after_route = app.route_rev

    app.add_zone({'type': 'SWERVE', 'start': link['points'][0],
                  'end': link['points'][-1]})
    after_add = app.route_rev
    assert after_add > after_route

    app.clear_zones()
    assert app.route_rev > after_add


# ── 시작 전 미리보기 ───────────────────────────────────────
#
# 요소 표와 의도 문구만으로는 "이 400 m 가 맵 어디를 어떻게 도는가" 를 알 수 없다.
# 미리보기는 run 을 규모만큼 나열하고, 경로 기하는 **행을 누를 때 한 건씩** 만든다.
# 규모만큼 미리 실어 보내면 100회에 1.5 MB 가 오간다.
def test_preview_lists_every_run(tmp_path):
    app = app_with(FakeRunner(), tmp_path)
    plan = app.batch.plan(spec(count=20))

    assert [r['index'] for r in plan['preview']] == list(range(1, 21))
    assert plan['preview_capped'] is False


def test_preview_is_capped_and_says_so(tmp_path):
    """규모가 상한을 넘으면 앞부분만 나열하고 그 사실을 밝힌다."""
    app = app_with(FakeRunner(), tmp_path)
    plan = app.batch.plan(spec(count=batchmod.PREVIEW_ROWS + 30))

    assert len(plan['preview']) == batchmod.PREVIEW_ROWS
    assert plan['preview_capped'] is True


def test_preview_rows_carry_no_geometry(tmp_path):
    """행은 가벼워야 한다 — 기하는 누른 것만 따로 받는다."""
    app = app_with(FakeRunner(), tmp_path)
    plan = app.batch.plan(spec(count=20))
    assert all('route' not in row for row in plan['preview'])


def test_preview_route_is_drawable(tmp_path):
    app = app_with(FakeRunner(), tmp_path)
    plan = app.batch.plan(spec(count=5))
    got = app.batch.preview_route(plan['spec'], 3)

    assert got['index'] == 3
    route = got['route']
    assert len(route['points']) > 1
    assert route['length'] > 0
    assert route['points'][0] != route['points'][-1]


def test_preview_route_matches_the_row_it_came_from(tmp_path):
    """목록에 적힌 것과 지도에 뜨는 것이 같은 run 이어야 한다."""
    app = app_with(FakeRunner(), tmp_path)
    plan = app.batch.plan(spec(count=10))

    for row in plan['preview'][:4]:
        got = app.batch.preview_route(plan['spec'], row['index'])
        assert got['intent'] == row['intent']
        assert got['seed'] == row['seed']


def test_preview_route_matches_what_the_run_would_drive(tmp_path):
    """미리보기와 실제 run 이 같은 경로여야 한다 — 같은 seed 로 같은 것을 만든다."""
    runner = FakeRunner(outcomes=['END'])
    app = app_with(runner, tmp_path)
    shown = app.batch.preview_route(batchmod.normalize_spec(spec(count=1)), 1)

    app.batch.start(spec(count=1))
    wait_done(app)
    drove = runner.calls[0]['route']['points']

    assert shown['route']['points'][0] == [round(drove[0][0], 2),
                                           round(drove[0][1], 2)]
    assert shown['route']['points'][-1] == [round(drove[-1][0], 2),
                                            round(drove[-1][1], 2)]
    assert shown['route']['length'] == round(runner.calls[0]['route']['length'], 1)


def test_preview_route_shows_the_suspect_lane(tmp_path):
    app = app_with(FakeRunner(), tmp_path)
    sp = batchmod.normalize_spec(spec(kind='LANE_RELATIVE', count=3))
    for run in (1, 2, 3):
        route = app.batch.preview_route(sp, run)['route']
        assert route['suspect_points'], '옆 차선인데 SUSPECT 경로가 비었다'
        assert route['suspect_points'] != route['points']


def test_preview_route_has_no_suspect_lane_for_the_same_lane(tmp_path):
    app = app_with(FakeRunner(), tmp_path)
    got = app.batch.preview_route(batchmod.normalize_spec(spec(count=1)), 1)
    assert got['route']['suspect_points'] is None


def test_preview_route_shows_the_injection_zone(tmp_path):
    app = app_with(FakeRunner(), tmp_path)
    sp = batchmod.normalize_spec(spec(count=1, factors={
        'disturbance': {'mode': 'fixed', 'value': 'SWERVE'}}))

    zones = app.batch.preview_route(sp, 1)['route']['zones']
    assert len(zones) == 1
    assert zones[0]['type'] == 'SWERVE'
    # 화면이 그대로 적는다. 유형 키를 그냥 내보내면 사람이 읽을 수 없다
    assert zones[0]['label'] and zones[0]['label'] != 'SWERVE'
    assert zones[0]['start'] and zones[0]['end']


def test_running_run_zones_carry_the_picked_params(tmp_path):
    """요소로 정한 세기·간격이 **실제로 도는 run 의 구간까지** 간다.

    구간을 만드는 곳과 주행에 거는 곳이 갈려 있어(`kinds._zones` ->
    `app.set_zones`) 중간에서 유형 기본값으로 되돌아가도 build 만 보는 시험은
    통과한다.
    """
    runner = FakeRunner(outcomes=['END'])
    app = app_with(runner, tmp_path)
    seen = _watch_route(app, runner)
    app.batch.start(spec(count=2, factors={
        'disturbance': {'mode': 'fixed', 'value': 'SWERVE'},
        'disturbance_magnitude': {'mode': 'fixed', 'value': 1.4},
        'disturbance_interval': {'mode': 'fixed', 'value': 0.8}}))
    wait_done(app)

    for got in seen:
        zone = got['view']['zones'][0]
        assert zone['magnitude'] == 1.4
        assert zone['interval'] == 0.8


def test_preview_route_refuses_a_run_outside_the_batch(tmp_path):
    app = app_with(FakeRunner(), tmp_path)
    sp = batchmod.normalize_spec(spec(count=5))
    for run in (0, 6, -1):
        with pytest.raises(cfgmod.ConfigError):
            app.batch.preview_route(sp, run)


def test_preview_leaves_the_server_alone(tmp_path):
    """미리보기는 **그림일 뿐이다.** 눌렀다고 설정이나 경로가 바뀌면 안 된다."""
    app = app_with(FakeRunner(), tmp_path)
    before = (app.route, app.suspect_route, app.route_rev,
              copy.deepcopy(app.config))

    plan = app.batch.plan(spec(count=5, kind='LANE_RELATIVE'))
    for row in plan['preview']:
        app.batch.preview_route(plan['spec'], row['index'])

    assert (app.route, app.suspect_route, app.route_rev,
            app.config) == before
    assert app.route_view() is None


# ── 주변 트래픽 (S15P21A205-195) ───────────────────────────
def npc_spec(npcs, **over):
    out = spec(count=1, factors={
        'npc_count': {'mode': 'fixed', 'value': npcs},
        'drive_m': {'mode': 'fixed', 'value': 200.0},
    })
    out.update(over)
    return out


def test_the_batch_hands_each_run_its_traffic(tmp_path, graph):
    """run 마다 `app.set_npcs` 로 들어가야 실행기가 그것을 띄운다."""
    runner = FakeRunner(outcomes=('END',))
    app = app_with(runner, tmp_path)
    app.batch.start(npc_spec(3))
    wait_done(app)
    config = runner.calls[0]['config']
    assert config['npcs'], '이 run 에 NPC 가 하나도 안 들어갔다'
    for npc in config['npcs']:
        assert npc['kind'] == 'DRIVING'
        assert npc['route_links'] and npc['speed_kmh']


def test_zero_keeps_the_old_behaviour(tmp_path, graph):
    """**0대가 기본이다.** 걸지 않으면 지금까지와 같은 run 이어야 한다."""
    runner = FakeRunner(outcomes=('END',))
    app = app_with(runner, tmp_path)
    app.batch.start(npc_spec(0))
    wait_done(app)
    assert runner.calls[0]['config']['npcs'] == []


def test_traffic_does_not_leak_into_the_next_run(tmp_path, graph):
    """앞 run 의 NPC 가 남으면 이번 run 의 스폰 지점을 막는다."""
    runner = FakeRunner(outcomes=('END',))
    app = app_with(runner, tmp_path)
    app.batch.start(npc_spec(3, count=3))
    wait_done(app)
    ids = [tuple(tuple(n['start']) for n in call['config']['npcs'])
           for call in runner.calls]
    assert len(ids) == 3
    for places in ids:
        assert len(set(places)) == len(places), '한 run 안에서 자리가 겹쳤다'


def test_the_intent_records_asked_and_placed(tmp_path, graph):
    """"5대를 걸었는데 왜 3대인가" 를 기록만 보고 답할 수 있어야 한다."""
    runner = FakeRunner(outcomes=('END',))
    app = app_with(runner, tmp_path)
    app.batch.start(npc_spec(5))
    wait_done(app)
    intent = runner.calls[0]['extra_meta']['intent']
    assert intent['npcs']['requested'] == 5
    assert intent['npcs']['placed'] == len(runner.calls[0]['config']['npcs'])
    assert intent['npcs']['placed'] + len(intent['npcs']['skipped']) >= 5


def test_the_preview_shows_where_the_traffic_stands(tmp_path, graph):
    """대수만 적어 두면 사람이 어디에 서는지 모른다."""
    app = app_with(FakeRunner(), tmp_path)
    preview = app.batch.preview_route(npc_spec(4), 1)
    assert 'npcs' in preview['route']
    assert preview['route']['npcs'], '미리보기에 NPC 자리가 없다'
    for npc in preview['route']['npcs']:
        assert len(npc['start']) == 2 and npc['slot']


def test_the_preview_matches_the_run_it_names(tmp_path, graph):
    """미리보기와 실제 run 의 트래픽이 갈리면 보여 준 뜻이 없다.

    배치가 요소를 뽑은 난수원을 `build` 에 그대로 넘기므로 같아야 한다.
    """
    runner = FakeRunner(outcomes=('END',))
    app = app_with(runner, tmp_path)
    shown = app.batch.preview_route(npc_spec(4), 1)['route']['npcs']
    app.batch.start(npc_spec(4))
    wait_done(app)
    actual = runner.calls[0]['config']['npcs']
    assert [n['start'] for n in shown] == [n['start'] for n in actual]


def test_the_batch_restores_the_settings_it_borrowed(tmp_path, graph):
    """사람이 지도에 찍어 둔 NPC 가 배치 뒤에도 남아 있어야 한다."""
    app = app_with(FakeRunner(outcomes=('END',)), tmp_path)
    mine = [{'kind': 'STOPPED', 'start': [148.0, -234.0]}]
    app.set_npcs(mine)
    before = [n['start'] for n in app.config['npcs']]
    app.batch.start(npc_spec(3))
    wait_done(app)
    assert [n['start'] for n in app.config['npcs']] == before


def test_the_run_record_says_how_many_npcs_actually_stood(tmp_path, graph):
    """자리를 잡은 대수와 실제로 선 대수는 다를 수 있다 — 스폰 지점이 막히면
    시뮬레이터가 성공을 돌려주고도 차를 안 만든다."""
    runner = FakeRunner(outcomes=('END',))
    app = app_with(runner, tmp_path)
    app.batch.start(npc_spec(3))
    state = wait_done(app)
    assert state['runs'][0]['npcs_live'] == 2


def test_a_runner_without_the_key_reports_nothing(tmp_path):
    """모르는 것을 0 으로 적으면 "한 대도 안 섰다" 와 구분되지 않는다."""
    class Quiet:
        def snapshot(self):
            return {'samples': 5}
    assert batchmod._live_npcs(Quiet()) is None
