# -*- coding: utf-8 -*-
"""대량 수집 — 유형 하나를 규모만큼 반복해 사람 없이 모은다.

관리 페이지에서 **데이터 유형**과 **데이터 규모**를 정하면, 규모만큼 run 을
만들어 차례로 돌린다. 유형이 정한 것은 100회 동안 같고 나머지 요소는 매번
조금씩 달라진다 (`factors.py`).

## 책임은 스펙 §7.3 의 네 가지와 같다

    큐      유형·규모·요소 설정으로 run 목록을 만든다
    제어    run 하나의 수명주기를 열고 닫는다
    워치독  시간 초과·이탈·스톨을 잡아 fail 마킹하고 다음으로 간다
    봉인    run 마다 의도를 meta 에 남기고 배치 인덱스(batch.json)를 갱신한다

**다른 것은 프로세스를 새로 띄우지 않는다는 점이다.** 스펙은 run 마다 launch 를
내렸다 올려 상태 누수를 구조적으로 막으라고 하는데, 맵 로딩이 1~3분이라
(README 「시작 버튼이 하는 일」) 100회면 로딩만 하루다. 그래서 같은 프로세스에서
돌리고 누수는 지점별로 막는다 —

    · run 마다 `Recorder` · `ZoneRunner` · 참값 AD 를 새로 만든다 (기존 동작)
    · run 이 끝나면 차량 제어를 풀고(`W.release`) NPC 를 치운다 (기존 `_shutdown`)
    · SUSPECT 는 run 마다 새로 스폰된다 — 다음 run 의 `spawn_suspect` 가 같은 id 의
      액터와 스폰 지점 6 m 안의 액터를 먼저 지운다 (`sim/world.py`)
    · 맵과 PATROL 은 그대로 둔다 — 이것이 남는 상태이고, 남기는 것이 목적이다

## 실패한 run 이 배치를 멈추지 않는다

"300회 배치에서 3번째가 죽었을 때 나머지 297번이 돌아가게 하는 것" 이 존재
이유다(스펙 §7.3). 실패는 기록하고 다음으로 간다. 다만 **연속으로** 실패하면
멈춘다 — 시뮬레이터가 죽은 상태에서 297번을 헛돌면 결과가 아니라 쓰레기가
쌓인다.
"""
from __future__ import annotations

import copy
import io
import json
import os
import random
import threading
import time

from ..mgeo.graph import MGeoError, cumulative_length
from ..mgeo.render import thin_points
from . import config as cfgmod
from . import factors as fac
from . import kinds as kindsmod

# run 하나에 허용하는 시간. 경로 길이와 목표 속도에서 뽑고 여유를 준다.
#   여유가 없으면 회피로 한 번 감속한 run 이 시간 초과로 버려진다.
TIME_SLACK = 2.5
TIME_FLOOR_S = 45.0
TIME_CEIL_S = 900.0

# run 사이에 쉬는 시간. 차량 소멸과 센서 캡처 정리가 끝날 틈을 준다.
#   0 으로 두면 다음 run 의 스폰이 직전 차량과 겹쳐 NOT_CREATE_OBJECT 가 난다.
SETTLE_S = 3.0

# 기동(스폰·배치·환경)이 이만큼 안에 끝나지 않으면 실패로 본다.
START_TIMEOUT_S = 240.0     # 맵 로딩(1~3분)이 여기 들어간다

# 미리보기에 낱낱이 나열할 run 수. 그 아래 요약이 전체를 말한다.
#
# **행 자체는 싸고 경로 기하가 비싸다.** 그래서 행은 규모만큼 내고(여기까지),
# 기하는 사람이 행을 누를 때 한 건씩 만든다 (`preview_route`).
#
# 실측(KIAPI · 카탈로그 데운 뒤 · 미리보기 한 번에 드는 시간과 응답 크기) —
#     행      시간          기하 없이
#      20     0.1~0.7초       14 KB
#     100     0.5~3.3초       70 KB
#    1000     5~21초         700 KB
# 1000 행이면 시작 버튼을 누르기도 전에 20초를 기다려야 한다. 기본 규모가
# 20회라 보통은 전부 나오고, 넘으면 "앞 100회만" 이라고 화면이 밝힌다.
#
# 주변 NPC 를 걸면 행마다 자리도 잡는다 (`runtime/traffic.py`). 실측 2026-09-19
# (KIAPI · 직선 주행 · 100행) — 0대 0.22초 61 KB, 6대 1.1초 142 KB, 14대 1.5초
# 165 KB. 자리 잡기는 `route_between` 을 부르지 않아(링크만 밟는다) 행 비용이
# 크게 늘지 않는다.
PREVIEW_ROWS = 100
# 미리보기 경로 하나를 그릴 때 쓸 점 수의 한계.
#
# 본 경로(`app.route_view` 의 1500)보다 낮다. 미리보기는 "어디를 어떻게
# 도는가" 만 보면 되므로 이 해상도로 충분하다. 실측(KIAPI) — 옆 차선 주행은
# 경로가 둘이라 가장 무겁고, 300 이면 한 건이 14 KB 다.
PREVIEW_POINTS = 300
# 미리보기가 **경로를 새로 뽑아 볼** 횟수의 한계.
#
# 규모만큼 다 확인하는 것이 원칙이다 — "20회 중 몇 회가 1000 m 를 채우는가" 를
# 시작 전에 알려주는 것이 이 확인의 존재 이유다. 겹치는 조합은 캐시가 받아내므로
# (`kinds.drive_key`) 위치 후보가 수십 개인 보통의 배치는 한계에 닿지 않는다.
#
# 닿는 것은 **주행 거리까지 변동으로 둔 경우**다. 그때는 run 마다 조합이 달라
# 1000회면 `route_between` 을 1000번 부른다 (실측 run 당 226 ms — 3분 47초).
# 그래서 여기서 끊고 "표본으로 추정했다" 고 밝힌다.
PLAN_PROBE_MAX = 60
# 맵 전체 달성률을 낼 때 훑어볼 위치 후보 수의 한계.
#
# 후보 하나를 확인하는 데 1000 m 요청이면 150 ms 쯤 든다. KIAPI 는 후보가
# 98~191곳이라 전수면 15~30초고, 그것을 시작 버튼 한 번에 기다리게 할 수 없다.
#
# **앞쪽만 보지 않고 고르게 뽑는다.** 후보는 긴 것부터 정렬돼 있어서
# (`shapes.lane_pair_candidates`) 앞쪽 40곳만 보면 달성률이 실제보다 후하게
# 나온다. 배치 시드로 섞어 뽑으면 치우치지 않고, 같은 설정에 같은 수가 나온다.
CATALOG_PROBE_MAX = 40

# 요청한 주행 거리를 못 채운 이유. `mgeo/shapes.py` 가 정하고 화면이 그대로 쓴다.
SHORT_LABELS = {
    'no_road': '이어 붙일 길이 없다',
    'kind_breaks': '유형 조건이 끊긴다',
    'no_route': '경로가 나오지 않는다',
}

BATCH_DEFAULTS = {
    'kind': 'STRAIGHT',
    'count': 20,
    'seed': 20260930,
    'factors': {},
    'record': True,
    # 센서 캡처. **끄는 손잡이가 필요하다** — 초당 2 MB 라 60초 run 100회면
    # 12 GB 다 (`runtime/runner.py:_start_capture`).
    'capture': True,
    'retries': 1,            # 실패한 run 을 다른 샘플로 다시 뽑아 시도할 횟수
    # **요청한 주행 거리를 채우는 위치만 뽑는다.** 끄면 못 채우는 자리도
    # 뽑히고, 그 run 은 짧게 달린 채로 수집된다 (요청·실제가 기록에 남는다).
    'require_full_distance': True,
    'stop_after_fails': 5,   # 연속 실패 한도. 넘으면 배치를 멈춘다
}

# 상태
IDLE = 'IDLE'
RUNNING = 'RUNNING'
STOPPING = 'STOPPING'
DONE = 'DONE'
FAILED = 'FAILED'


def normalize_spec(raw):
    """배치 설정을 검사하고 기본값을 채운다. 잘못된 값은 ConfigError.

    유형 검사를 `config.normalize` 에 두지 않는다 — `kinds` 가 `config` 를
    import 하므로 거꾸로 부르면 순환 import 가 된다.
    """
    raw = raw or {}
    spec = copy.deepcopy(BATCH_DEFAULTS)
    kind = raw.get('kind') or spec['kind']
    kind_obj = kindsmod.get(kind)           # 모르는 유형이면 여기서 걸린다
    spec['kind'] = kind

    count = raw.get('count')
    spec['count'] = int(count) if count is not None else spec['count']
    if not (1 <= spec['count'] <= 1000):
        raise cfgmod.ConfigError('데이터 규모는 1 ~ 1000 세트여야 한다: %s'
                                 % spec['count'])

    seed = raw.get('seed')
    spec['seed'] = int(seed) if seed is not None else spec['seed']
    for key in ('record', 'capture', 'require_full_distance'):
        value = raw.get(key)
        spec[key] = spec[key] if value is None else bool(value)
    for key, lo, hi in (('retries', 0, 5), ('stop_after_fails', 1, 100)):
        value = raw.get(key)
        spec[key] = spec[key] if value is None else int(value)
        if not (lo <= spec[key] <= hi):
            raise cfgmod.ConfigError('%s 는 %d ~ %d 여야 한다: %s'
                                     % (key, lo, hi, spec[key]))

    spec['factors'] = fac.normalize_settings(kind_obj.FACTOR_KEYS,
                                             raw.get('factors'),
                                             kind_obj.FACTOR_DEFAULTS)
    return spec


def run_timeout(route_length_m, target_kmh):
    """run 하나에 허용할 시간 [s]."""
    speed = max(5.0, float(target_kmh)) / 3.6
    return max(TIME_FLOOR_S,
               min(TIME_CEIL_S, float(route_length_m) / speed * TIME_SLACK + 30.0))


class BatchSupervisor:
    """배치 하나를 끝까지 돌린다. 스레드 하나가 큐를 소비한다."""

    def __init__(self, app, log=None, settle_s=SETTLE_S):
        self.app = app
        self.log = log or app.log
        self.settle_s = float(settle_s)
        self.lock = threading.RLock()
        self.thread = None
        self.stop_flag = threading.Event()

        self.status = IDLE
        self.spec = None
        self.message = ''
        self.dir = None            # 배치 디렉터리. run 들이 이 아래 쌓인다
        self.runs = []             # run 별 결과
        self.index = 0             # 지금 몇 번째 run 인가 (1부터)
        self.started_at = None
        self._catalog = None
        self._catalog_key = None
        self._catalog_info = None
        self._drive_cache = {}
        self._saved = None         # 배치 전의 설정·경로. 끝나면 되돌린다

    # ── 상태 ────────────────────────────────────────────────
    @property
    def busy(self):
        with self.lock:
            return self.status in (RUNNING, STOPPING)

    def state(self):
        with self.lock:
            done = [r for r in self.runs if r['result'] == 'ok']
            failed = [r for r in self.runs if r['result'] not in ('ok', 'running')]
            elapsed = (time.time() - self.started_at) if self.started_at else 0.0
            count = (self.spec or {}).get('count') or 0
            per = (elapsed / len(self.runs)) if self.runs else 0.0
            remain = max(0, count - len(self.runs))
            return {
                'status': self.status,
                'message': self.message,
                'kind': (self.spec or {}).get('kind'),
                'count': count,
                'index': self.index,
                'ok': len(done),
                'failed': len(failed),
                'elapsed': round(elapsed, 1),
                # 남은 시간은 **실측 평균**으로 낸다. 계획값으로 내면 회피·정체로
                # 늘어난 시간이 반영되지 않아 계속 틀린 값을 보여 준다.
                'eta_s': round(per * remain, 0) if per else None,
                'dir': self.dir,
                'runs': list(self.runs[-12:]),
            }

    # ── 후보 카탈로그 ───────────────────────────────────────
    def catalog(self, spec, graph=None):
        """유형·설정에 맞는 위치 후보. **캐시한다** — 큰 맵은 오래 걸린다.

        실측 — KIAPI 0.7초, KATRI 12초, Sangam 19초. run 마다 다시 만들면
        100회 배치가 카탈로그 계산으로만 30분을 쓴다.
        """
        graph = graph or self.app.graph()
        kind = kindsmod.get(spec['kind'])
        key = (graph.map_name, spec['kind'],
               json.dumps(spec['factors'], sort_keys=True),
               bool(spec.get('require_full_distance')))
        with self.lock:
            if self._catalog_key == key:
                return self._catalog
        catalog = kind.catalog(graph, spec['factors'])
        info = {'total': len(catalog), 'kept': len(catalog),
                'filtered': False, 'why': None}
        cache = {}
        if spec.get('require_full_distance'):
            catalog, info = self._only_reachable(spec, kind, graph, catalog, cache)
        with self.lock:
            self._catalog_key = key
            self._catalog = catalog
            self._catalog_info = info
            # 거르면서 뽑아 본 경로를 미리보기가 다시 쓴다 — 같은 조합을
            # 두 번 계산하지 않는다.
            self._drive_cache = cache
        return catalog

    def _only_reachable(self, spec, kind, graph, catalog, cache):
        """요청한 주행 거리를 채우는 후보만 남긴다 — (후보, 무슨 일이 있었는지).

        "5회 중 4회" 가 아니라 **5회 전부**가 요청대로 달리게 하는 손잡이다
        (사용자 요구 2026-09-18). 뽑기를 건드리지 않고 후보 목록에서 거른다 —
        뽑기에서 걸러 다시 뽑으면 같은 자리가 계속 나오거나 무한히 돌 수 있고,
        무엇보다 "몇 곳 중에서 뽑았는가" 를 사람이 볼 수 없게 된다.

        **주행 거리가 run 마다 달라도 거른다 — 가장 먼 거리로 본다.** 예전에는
        여기서 손을 뗐다. 그런데 관리 페이지의 주행 거리 기본값이 변동이라
        (`factors.DEFAULT_SETTINGS`), 사람이 "채우는 곳만" 을 골라도 보통은
        아무 일도 일어나지 않았다 — 실측 2026-09-19(Sangam · 380~400 m 변동 ·
        5세트): 후보 235곳이 그대로 남아 1회가 240 m 만 달렸다.

        가장 먼 거리를 기준으로 삼는 것이 맞는 까닭은 **거리가 짧아질수록 쉬워지기
        때문**이다. 400 m 를 채우는 자리는 380 m 도 채운다 (`shapes.extend_route`
        는 모자라면 이어 붙이고 남으면 `trim_route` 로 당긴다). 그래서 최댓값
        하나만 확인하면 그 후보는 범위 안 어느 값에도 걸리지 않는다.

        **거리 말고 다른 요소가 경로를 좌우하면 그때는 거르지 않는다.** 차선
        방향을 변동으로 두면 후보마다 되는 쪽이 달라 "이 후보가 되는가" 가
        하나로 정해지지 않는다. 그 사실을 `why` 에 담아 화면이 말하게 한다.
        """
        info = {'total': len(catalog), 'kept': len(catalog),
                'filtered': False, 'why': None, 'at_m': None, 'varied': False}
        if not catalog or 'drive_m' not in kind.FACTOR_KEYS:
            return catalog, info
        template, rests = self._drive_template(spec, kind, catalog)
        if template is None:
            info['why'] = 'unresolved'
            return catalog, info
        # 열쇠의 첫 칸이 주행 거리다 (`kinds.drive_key`). 그 뒤가 갈리면
        # 위치만 갈아 끼우는 확인이 뜻을 잃는다.
        if len({rest[1:] for rest in rests}) != 1:
            info['why'] = 'varies'
            return catalog, info
        at_m = self._filter_distance(spec, rests)
        template = dict(template)
        template['drive_m'] = at_m

        kept = []
        for candidate in catalog:
            picked = dict(template)
            picked['location'] = candidate
            key = kind.drive_key(picked)
            if key not in cache:
                try:
                    cache[key] = kind.drive_plan(graph, picked)
                except (MGeoError, cfgmod.ConfigError):
                    cache[key] = {'drive_short_reason': 'no_route'}
            drive = cache[key]
            if drive and not drive.get('drive_short_reason'):
                kept.append(candidate)
        info.update(kept=len(kept), filtered=True, at_m=round(at_m, 1),
                    varied=len(rests) > 1)
        return kept, info

    @staticmethod
    def _filter_distance(spec, rests):
        """거를 때 기준으로 삼을 주행 거리 — **run 이 요청할 수 있는 가장 먼 값**.

        뽑힌 표본의 최댓값이 아니라 설정의 최댓값을 쓴다. 표본은 규모가 작으면
        범위 위쪽에 안 닿고, 그러면 규모를 5에서 100으로 늘렸을 뿐인데 걸러진
        후보가 달라진다.
        """
        setting = (spec.get('factors') or {}).get('drive_m') or {}
        if setting.get('mode') == fac.MODE_FIXED:
            return float(setting['value'])
        rng = setting.get('range')
        if rng:
            return float(max(rng))
        return max(float(rest[0]) for rest in rests)

    def _drive_template(self, spec, kind, catalog):
        """위치만 갈아 끼울 요소 조합과, 위치를 뺀 열쇠들.

        열쇠가 하나뿐이어야 "위치만 다르다" 가 성립한다 (`kinds.drive_key`).
        규모가 작으면 표본도 작으므로 최소 몇 번은 뽑아 본다.
        """
        template, rests = None, set()
        for i in range(max(8, min(spec['count'], 24))):
            rng = fac.run_random(spec['seed'], i)
            try:
                picked = fac.resolve(kind.FACTOR_KEYS, spec['factors'], rng,
                                     catalog=catalog)
            except (MGeoError, cfgmod.ConfigError):
                continue
            rests.add(kind.drive_key(picked)[1:])
            if template is None:
                template = picked
        return template, rests

    def plan(self, raw, probe=True):
        """시작 전에 보여 줄 미리보기. **후보가 없으면 여기서 드러난다.**

        100회를 걸어 놓고 30분 뒤에 "후보가 없다" 를 알게 되는 일을 막는다.
        맵에 그 방향 교차로가 없을 수 있다 — 그것을 시작 버튼을 누르기 전에 본다
        (V_RHT_Suburb_04 는 교차로 회전 후보가 0개다).

        **규모만큼 다 확인한다** (`_probe_drive`). 후보가 있다는 것과 요청한 대로
        달릴 수 있다는 것은 다르다 — 1000 m 를 걸어도 실제로는 132 m 만 달리는
        일이 있었고(S15P21A205-201), 그것을 20회 돌린 뒤가 아니라 시작 버튼을
        누르기 전에 알아야 한다.

        `probe` 를 끄면 그 확인을 건너뛴다 — `start` 가 설정만 다시 볼 때다.
        """
        spec = normalize_spec(raw)
        kind = kindsmod.get(spec['kind'])
        graph = self.app.graph()
        catalog = self.catalog(spec, graph)
        preview = []
        why = None
        # 확인을 건너뛰 때는 행도 한 줄만 만든다 — `start` 가 부르는 경우라
        # 필요한 것은 "첫 run 을 만들 수 있는가" 뿐이고, 행마다 경로를 뽑으면
        # 시작 버튼이 그만큼 늦는다.
        rows = PREVIEW_ROWS if probe else 1
        for i in range(min(rows, spec['count'])):
            rng = fac.run_random(spec['seed'], i)
            try:
                picked = fac.resolve(kind.FACTOR_KEYS, spec['factors'], rng,
                                     catalog=catalog)
                built = kind.build(graph, picked, catalog=catalog, rng=rng)
            except (MGeoError, cfgmod.ConfigError) as exc:
                why = str(exc)
                break
            preview.append({
                'index': i + 1,
                'seed': fac.run_seed(spec['seed'], i),
                'intent': built['intent'],
                'picked': _picked_view(picked),
                'timeout_s': round(run_timeout(
                    built['route']['length'],
                    built['config'].get('suspect', {}).get(
                        'max_velocity_kmh',
                        cfgmod.DEFAULTS['suspect']['max_velocity_kmh'])), 0),
            })
        seconds = sum(p['timeout_s'] for p in preview) / max(1, len(preview))
        return {
            'spec': spec,
            'map': graph.map_name,
            'candidates': len(catalog),
            'catalog': dict(self._catalog_info or {}),
            'preview': preview,
            # 규모가 상한을 넘어 일부만 나열했는가. 화면이 그 사실을 적는다 —
            # 100행만 보고 "이것이 전부" 로 읽으면 안 된다.
            'preview_capped': not why and len(preview) < spec['count'],
            'error': why,
            'drive': (self._probe_drive(spec, kind, graph, catalog)
                      if probe and not why and catalog else None),
            # 예상값이다. 실제로는 run 이 시간 초과 한도보다 빨리 끝난다.
            'estimate': {
                'per_run_s': round(seconds, 0),
                'total_s': round((seconds / TIME_SLACK + self.settle_s)
                                 * spec['count'], 0),
                # 센서 캡처 초당 2 MB (`runtime/runner.py` 머리말)
                'disk_mb': (round(seconds / TIME_SLACK * 2.0 * spec['count'])
                            if spec['capture'] else 0),
            },
        }

    def preview_route(self, raw, run):
        """미리보기 행 하나의 경로. `run` 은 화면에 적힌 번호(1부터)다.

        **행을 누를 때 한 건씩 만든다.** `plan` 이 규모만큼 기하를 실어 보내면
        100회에 1.5 MB 가 오가는데(실측 KIAPI 옆 차선 주행), 사람이 열어 보는
        것은 그중 몇 개뿐이다.

        run 은 (시드, 번호) 로 정해지므로(`factors.run_random`) 여기서 다시
        만들어도 목록에 적힌 바로 그 run 이다. 그래서 화면은 **미리보기가 쓴
        spec** 을 그대로 돌려보낸다 — 그 사이 요소 표를 만졌어도 목록과 지도가
        어긋나지 않는다.

        **서버에는 아무것도 남기지 않는다.** 미리보기를 눌렀다고 설정이나
        경로가 바뀌면 안 된다.
        """
        spec = normalize_spec(raw)
        if not (1 <= run <= spec['count']):
            raise cfgmod.ConfigError('없는 run 이다: %s' % run)
        kind = kindsmod.get(spec['kind'])
        graph = self.app.graph()
        catalog = self.catalog(spec, graph)
        rng = fac.run_random(spec['seed'], run - 1)
        picked = fac.resolve(kind.FACTOR_KEYS, spec['factors'], rng,
                             catalog=catalog)
        built = kind.build(graph, picked, catalog=catalog, rng=rng)
        return {
            'index': run,
            'seed': fac.run_seed(spec['seed'], run - 1),
            'intent': built['intent'],
            'route': _preview_route(built),
        }

    def _probe_drive(self, spec, kind, graph, catalog):
        """규모만큼 돌려 보고 **요청한 주행 거리를 몇 번이나 채우는지** 센다.

        돌려주는 dict 는 관리 페이지가 그대로 읽는다 —
            checked    실제로 확인한 run 수 (표본일 수 있다)
            full       요청을 채운 run 수
            short      못 채운 run 수
            reasons    못 채운 이유별 집계
            estimated  규모 전체가 아니라 표본으로 본 것인가
            places     맵 전체에서 요청을 채울 수 있는 위치 후보 수 (`_probe_places`)

        주행 거리를 안 쓰는 유형(회전)이면 None 이다 — 그 유형에는 물음 자체가
        성립하지 않는다.
        """
        if 'drive_m' not in kind.FACTOR_KEYS:
            return None
        cache = dict(self._drive_cache or {})
        capped = False
        # **새로 뽑아 본 횟수**다 — 캐시 크기가 아니다. 캐시는 거르기가 훑어 둔
        # 것까지 담고 있어서(후보 수만큼), 그것을 세면 한도가 시작부터 넘는다.
        # 실측 2026-09-19 — 거리가 변동일 때 거르기가 켜지자 캐시가 98개로 시작해
        # 첫 run 에서 바로 끊겼고, 미리보기의 "몇 회가 채우는가" 가 통째로
        # 사라졌다 (`plan` 의 drive 가 None).
        probed = 0
        template = None       # 위치만 바꿔 카탈로그를 훑을 때 쓸 요소 조합
        rests = set()         # 위치를 뺀 나머지 열쇠 — 하나뿐이어야 훑을 수 있다
        checked = full = 0
        reasons = {}
        reached = []
        # **미달 run 의 거리는 따로 모은다.** 전체에서 최소·최대를 내면 "미달 run 의
        # 거리 202 ~ 402 m" 처럼 요청을 채운 run 이 그 범위에 섞여 들어간다.
        short_reached = []
        requested = []
        for i in range(spec['count']):
            rng = fac.run_random(spec['seed'], i)
            try:
                picked = fac.resolve(kind.FACTOR_KEYS, spec['factors'], rng,
                                     catalog=catalog)
            except (MGeoError, cfgmod.ConfigError):
                continue
            key = kind.drive_key(picked)
            # 열쇠의 첫 칸이 위치다. 나머지가 run 마다 같아야 "위치만 바꿔 보는"
            # 카탈로그 훑기가 뜻을 갖는다 (주행 거리를 변동으로 두면 갈린다).
            rests.add(key[1:])
            if template is None:
                template = picked
            if key not in cache:
                if probed >= PLAN_PROBE_MAX:
                    capped = True
                    break
                probed += 1
                try:
                    cache[key] = kind.drive_plan(graph, picked)
                except (MGeoError, cfgmod.ConfigError):
                    # 경로를 아예 못 만드는 조합이다. 못 채운 것으로 센다 —
                    # 미리보기가 세는 것은 "요청대로 달리는 run 수" 다.
                    cache[key] = {'drive_requested_m': picked.get('drive_m'),
                                  'drive_reached_m': 0.0,
                                  'drive_short_reason': 'no_route'}
            drive = cache[key]
            if drive is None:
                return None
            checked += 1
            reached.append(drive['drive_reached_m'])
            if drive.get('drive_requested_m'):
                requested.append(drive['drive_requested_m'])
            reason = drive.get('drive_short_reason')
            if reason:
                reasons[reason] = reasons.get(reason, 0) + 1
                short_reached.append(drive['drive_reached_m'])
            else:
                full += 1
        if not checked:
            return None
        order = sorted(reached)
        short_order = sorted(short_reached)
        # **거리가 run 마다 달라도 맵 달성률은 낼 수 있다** — 가장 먼 거리로
        # 보면 된다 (`_only_reachable` 과 같은 까닭: 짧아질수록 쉬워진다).
        # 이 수가 없으면 "5회 중 4회" 가 뽑기 탓인지 맵 한계인지 가릴 수 없다.
        places_at = None
        if (template is not None and rests
                and len({rest[1:] for rest in rests}) == 1
                and not (self._catalog_info or {}).get('filtered')):
            places_at = self._filter_distance(spec, rests)
            template = dict(template)
            template['drive_m'] = places_at
        return {
            'count': spec['count'],
            'checked': checked,
            # **한계에 닿았을 때만 추정이다.** 요소를 못 뽑아 건너뛴 run 이 있어도
            # 그것은 표본이 아니라 그 run 이 원래 안 도는 것이다.
            'estimated': capped,
            'full': full,
            'short': checked - full,
            'requested_m': round(max(requested), 1) if requested else None,
            'requested_varies': len(set(requested)) > 1,
            'reached_min_m': round(order[0], 1),
            'reached_avg_m': round(sum(reached) / len(reached), 1),
            'reached_max_m': round(order[-1], 1),
            # 미달 run 만. 하나도 없으면 None — 화면이 그 줄을 아예 안 그린다.
            'short_min_m': round(short_order[0], 1) if short_order else None,
            'short_avg_m': (round(sum(short_reached) / len(short_reached), 1)
                            if short_reached else None),
            'short_max_m': round(short_order[-1], 1) if short_order else None,
            # 이미 걸러 낸 카탈로그면 여기서 세 봐야 100% 다. 그때는 화면이
            # `catalog` 의 "98곳 중 64곳" 을 대신 보여 준다.
            'places': (self._probe_places(kind, graph, catalog, template, cache,
                                          seed=spec['seed'], at_m=places_at)
                       if places_at is not None else None),
            # 이유별 집계 — 화면이 "유형 조건이 끊긴다 8 · 길 없다 5" 로 편다
            'reasons': [{'key': k, 'label': SHORT_LABELS.get(k, k), 'count': v}
                        for k, v in sorted(reasons.items(),
                                           key=lambda kv: -kv[1])],
        }

    def _probe_places(self, kind, graph, catalog, template, cache, seed=0,
                      at_m=None):
        """**맵 전체**에서 요청한 거리를 채울 수 있는 위치가 몇 곳인가.

        run 별 집계만으로는 "5회 중 3회" 가 뽑기 탓인지 맵 한계인지 가릴 수 없다
        (사용자 물음 2026-09-18 — "400 m 조건을 만족하는 경우는 훨씬 많지 않나").
        실제로 KIAPI 는 400 m 를 31곳 중 25곳에서 채울 수 있고, 5회가 3회였던 것은
        그 5번의 뽑기가 그랬을 뿐이다. **그 둘을 나란히 보여 준다.**

        `template` 은 확인한 run 중 첫 요소 조합이다 — 위치만 갈아 끼운다. 그래서
        거리를 뺀 나머지가 run 마다 같을 때만 부른다 (부르는 쪽이 판정한다).
        `at_m` 은 그 template 의 주행 거리다 — 거리가 변동이면 범위의 최댓값이고,
        **어느 거리로 본 수인지를 화면이 밝혀야** 하므로 돌려주는 값에도 담는다.

        이미 본 조합은 `cache` 가 받아내므로 run 집계와 겹치는 만큼은 공짜다.
        """
        if not template or not catalog:
            return None
        # 전수가 비싸면 **고르게** 뽑는다 (머리말 참고). 시드를 섞어 넣어
        # 같은 설정이면 같은 표본이 나오게 한다.
        look_at = catalog
        sampled = len(catalog) > CATALOG_PROBE_MAX
        if sampled:
            rng = random.Random('%s:places' % seed)
            look_at = rng.sample(list(catalog), CATALOG_PROBE_MAX)
        full = 0
        checked = 0
        for candidate in look_at:
            picked = dict(template)
            picked['location'] = candidate
            key = kind.drive_key(picked)
            if key not in cache:
                try:
                    cache[key] = kind.drive_plan(graph, picked)
                except (MGeoError, cfgmod.ConfigError):
                    cache[key] = {'drive_short_reason': 'no_route'}
            drive = cache[key]
            checked += 1
            if drive and not drive.get('drive_short_reason'):
                full += 1
        return {
            'full': full,
            'checked': checked,
            'total': len(catalog),
            # 어느 거리로 본 수인가. 거리가 변동이면 범위의 최댓값이다.
            'at_m': round(float(at_m), 1) if at_m is not None else None,
            # 표본이면 화면이 비율로 말한다 — 「98곳 중 40곳을 봤고 그중 23곳」.
            'sampled': sampled,
            'ratio': round(full / float(checked), 3) if checked else None,
        }

    # ── 실행 ────────────────────────────────────────────────
    def start(self, raw):
        with self.lock:
            if self.busy:
                raise cfgmod.ConfigError('대량 수집이 이미 돌고 있다')
            if self.app.runner is None:
                raise cfgmod.ConfigError(
                    '시뮬레이터에 붙어 있지 않다 (dry-run). 대량 수집은 돌지 않는다')
        # **여기서 확인을 다시 돌리지 않는다.** 사람이 미리보기를 보고 시작을
        # 누른 것이고, 규모만큼 경로를 다시 뽑으면 시작이 몇십 초 늦어진다.
        plan = self.plan(raw, probe=False)
        if not plan['candidates']:
            info = plan.get('catalog') or {}
            if info.get('filtered') and info.get('total'):
                # 후보는 있는데 **요청한 거리를 채우는 곳이 없다.** 앞의
                # 메시지를 그대로 쓰면 "맵을 바꾸라" 는 엉뚱한 안내가 된다.
                raise cfgmod.ConfigError(
                    '%s — 이 맵(%s)의 위치 후보 %d곳 중 요청한 주행 거리를 '
                    '채우는 곳이 없다. 거리를 줄이거나 \'요청 거리를 채우는 '
                    '위치만\' 을 끌 것'
                    % (kindsmod.get(plan['spec']['kind']).LABEL, plan['map'],
                       info['total']))
            raise cfgmod.ConfigError(
                '%s — 이 맵(%s)에서 조건을 만족하는 구간을 찾지 못했다. '
                '유형이나 맵을 바꿀 것'
                % (kindsmod.get(plan['spec']['kind']).LABEL, plan['map']))
        if plan['error']:
            raise cfgmod.ConfigError('첫 run 을 만들지 못했다 — %s' % plan['error'])

        spec = plan['spec']
        with self.lock:
            self.spec = spec
            self.runs = []
            self.index = 0
            self.message = ''
            self.status = RUNNING
            self.started_at = time.time()
            self.dir = self._make_dir(spec)
            # **사람이 만져 둔 설정을 되돌려 줘야 한다.** 배치는 run 마다
            # app.config 를 그 run 것으로 덮으므로(화면에 무엇이 도는지 보이게),
            # 끝나고 그대로 두면 사용자가 찍어 둔 경로와 설정이 마지막 run 값으로
            # 바뀌어 있다.
            self._saved = {
                'config': copy.deepcopy(self.app.config),
                'route': self.app.route,
                'suspect_route': self.app.suspect_route,
            }
            self.stop_flag.clear()
            self.thread = threading.Thread(target=self._worker, args=(spec,),
                                           name='scenario-batch', daemon=True)
            self.thread.start()
        self.log('ok', '대량 수집 시작 — %s %d세트 · 후보 %d개 · %s'
                 % (kindsmod.get(spec['kind']).LABEL, spec['count'],
                    plan['candidates'], os.path.basename(self.dir)))
        return self.state()

    def stop(self):
        """지금 run 을 세우고 배치를 멈춘다. 이미 모은 것은 남는다."""
        with self.lock:
            if not self.busy:
                return self.state()
            self.status = STOPPING
        self.stop_flag.set()
        self.log('info', '대량 수집 중단 요청')
        try:
            self.app.stop()
        except Exception as exc:                # noqa: BLE001
            self.log('warn', '중단 중 실패 — %s' % exc)
        thread = self.thread
        if thread and thread.is_alive():
            thread.join(timeout=15.0)
        return self.state()

    # ── 큐 소비 ─────────────────────────────────────────────
    def _worker(self, spec):
        kind = kindsmod.get(spec['kind'])
        graph = self.app.graph()
        catalog = self.catalog(spec, graph)
        streak = 0
        try:
            for i in range(spec['count']):
                if self.stop_flag.is_set():
                    break
                with self.lock:
                    self.index = i + 1
                record = self._run_one(spec, kind, graph, catalog, i)
                with self.lock:
                    self.runs.append(record)
                if record['result'] == 'ok':
                    streak = 0
                else:
                    streak += 1
                    if streak >= spec['stop_after_fails']:
                        self._finish(FAILED, '연속 %d회 실패해서 멈췄다 — %s'
                                     % (streak, record.get('reason') or ''))
                        return
                self._write_index(spec)
                if self.stop_flag.is_set():
                    break
                time.sleep(self.settle_s)
        except Exception as exc:                # noqa: BLE001 — 배치가 조용히 죽으면 안 된다
            self._finish(FAILED, '%s: %s' % (type(exc).__name__, exc))
            self._write_index(spec)
            return
        stopped = self.stop_flag.is_set()
        self._finish(DONE, '중단됨' if stopped else '')
        self._write_index(spec)

    def _run_one(self, spec, kind, graph, catalog, index):
        """run 하나. 실패해도 예외를 올리지 않는다 — 기록하고 다음으로 간다."""
        started = time.time()
        attempts = spec['retries'] + 1
        last = {'result': 'fail', 'reason': '시도하지 못했다'}
        seed_text = None
        for attempt in range(attempts):
            if self.stop_flag.is_set():
                last = {'result': 'stopped', 'reason': '중단됨'}
                break
            # 재시도는 **다른 샘플**로 한다. 같은 샘플이 같은 이유로 또 실패하면
            # 재시도가 시간만 먹는다.
            rng = fac.run_random(spec['seed'], index + attempt * 10000)
            seed_text = fac.run_seed(spec['seed'], index + attempt * 10000)
            try:
                picked = fac.resolve(kind.FACTOR_KEYS, spec['factors'], rng,
                                     catalog=catalog)
                built = kind.build(graph, picked, catalog=catalog, rng=rng)
            except (MGeoError, cfgmod.ConfigError) as exc:
                last = {'result': 'fail', 'reason': '경로를 만들지 못했다: %s' % exc}
                self.log('warn', '%d/%d — %s' % (index + 1, spec['count'],
                                                 last['reason']))
                continue
            last = self._drive(spec, built, picked, index, seed_text)
            if last['result'] == 'ok' or last['result'] == 'stopped':
                break
            if attempt + 1 < attempts:
                self.log('info', '%d/%d 재시도 — %s'
                         % (index + 1, spec['count'], last.get('reason')))
                time.sleep(self.settle_s)
        last.update({
            'index': index + 1,
            'seed': seed_text,
            'seconds': round(time.time() - started, 1),
        })
        return last

    def _drive(self, spec, built, picked, index, seed_text):
        """기동 -> 감시 -> 정지. 결과 dict 를 돌려준다."""
        app = self.app
        target_kmh = built['config'].get('suspect', {}).get(
            'max_velocity_kmh', cfgmod.DEFAULTS['suspect']['max_velocity_kmh'])
        limit = run_timeout(built['route']['length'], target_kmh)
        intent = dict(built['intent'])
        record = {
            'index': index + 1, 'seed': seed_text, 'result': 'running',
            'intent': intent, 'picked': _picked_view(picked),
            'run_dir': None, 'reason': None, 'samples': 0, 'npcs_live': None,
        }

        patch = dict(built['config'])
        patch['record'] = spec['record']
        patch['capture'] = spec['capture']
        patch['seed'] = spec['seed']
        try:
            app.update_config(patch)
            app.set_route_object(built['route'], built.get('suspect_route'))
            app.set_zones(built.get('zones') or [])
            # **경로를 갈아끼운 뒤에 넣는다.** NPC 자리는 그 경로 위에서 잡은
            # 것이고, 앞 run 의 트래픽이 남아 있으면 이번 run 의 스폰을 막는다.
            app.set_npcs(built.get('npcs') or [])
            app.start(run_dir=self.dir, allow_batch=True, extra_meta={
                'batch': {
                    'id': os.path.basename(self.dir or ''),
                    'kind': spec['kind'],
                    'index': index + 1,
                    'count': spec['count'],
                    'seed': spec['seed'],
                    'run_seed': seed_text,
                    'factors': spec['factors'],
                    'picked': _picked_view(picked),
                },
                # **의도는 기록하고 라벨은 실측에서 재계산한다** (명세 §3.10-(4)).
                # 여기 적히는 것은 "무엇을 모으려 했는가" 이고, 실제로 무슨 일이
                # 일어났는지는 events.jsonl 과 stage 열이 말한다.
                'intent': intent,
            })
        except Exception as exc:                # noqa: BLE001
            record.update({'result': 'fail',
                           'reason': '기동 실패: %s' % exc})
            self.log('error', '%d/%d 기동 실패 — %s'
                     % (index + 1, spec['count'], exc))
            self._safe_stop()
            return record

        record['run_dir'] = app.run_dir
        self.log('info', '%d/%d 주행 — %s · 한도 %.0f초'
                 % (index + 1, spec['count'], _intent_text(intent), limit))

        outcome, samples = self._watch(limit)
        record['samples'] = samples
        # **자리를 잡은 대수와 실제로 선 대수는 다를 수 있다.** 앞의 것이
        # `intent.npcs.placed` 이고, 스폰 지점이 막혀 안 만들어진 차는 여기서
        # 빠진다 — 시뮬레이터는 그때 성공을 돌려주고도 차를 안 만든다
        # (`sim/world.py`). 둘이 갈리는 run 을 기록만 보고 가릴 수 있어야 한다.
        record['npcs_live'] = _live_npcs(app.runner)
        self._safe_stop()

        if outcome == 'END':
            record.update({'result': 'ok', 'reason': None})
        elif outcome == 'STOPPED' and self.stop_flag.is_set():
            record.update({'result': 'stopped', 'reason': '중단됨'})
        else:
            record.update({'result': 'fail', 'reason': _outcome_text(outcome)})
            self.log('warn', '%d/%d 실패 — %s'
                     % (index + 1, spec['count'], record['reason']))
        return record

    def _watch(self, limit):
        """run 이 끝날 때까지 지킨다. (outcome, 샘플 수).

        **주행 스레드를 기다리지 않고 상태를 폴링한다.** 주행이 멈춰 버린
        경우에도 배치가 같이 멈추면 안 된다 — 워치독이 감시 대상과 같은 운명을
        지면 감시가 아니다 (스펙 §7.3 의 같은 논지다).
        """
        app = self.app
        runner = app.runner
        deadline = time.time() + limit + START_TIMEOUT_S
        started = None
        while time.time() < deadline:
            if self.stop_flag.is_set():
                return (getattr(runner, 'outcome', None) or 'STOPPED',
                        _samples(runner))
            state = app.state()
            status = state.get('status')
            if status == 'RUNNING' and started is None:
                started = time.time()
                deadline = started + limit
            if status == 'FAILED':
                return ('ERROR', _samples(runner))
            if getattr(runner, 'finished', False):
                return (runner.outcome or 'STOPPED', _samples(runner))
            if status in ('READY', 'IDLE') and started is not None:
                # 주행이 이미 끝나 화면 상태가 내려갔다
                return (getattr(runner, 'outcome', None) or 'END',
                        _samples(runner))
            time.sleep(0.5)
        return ('TIMEOUT', _samples(runner))

    def _safe_stop(self):
        """run 하나의 뒷정리. **실행기를 직접 한 번 더 세운다.**

        `app.stop()` 은 화면 상태가 이미 내려갔으면(주행이 스스로 끝난 경우)
        아무것도 하지 않는다. 배치는 그 뒤에 바로 다음 run 을 스폰하므로,
        차량 제어 해제·NPC 정리·센서 캡처 종료가 확실히 끝나 있어야 한다 —
        남아 있으면 다음 run 의 스폰 지점이 막히거나 캡처가 포트를 물고 있다.
        `_shutdown` 은 두 번 불려도 안전하다.
        """
        try:
            self.app.stop()
        except Exception as exc:                # noqa: BLE001
            self.log('warn', 'run 정지 중 실패 — %s' % exc)
        runner = self.app.runner
        if runner is not None:
            try:
                runner.stop()
            except Exception as exc:            # noqa: BLE001
                self.log('warn', 'run 정리 중 실패 — %s' % exc)

    # ── 봉인 ────────────────────────────────────────────────
    def _make_dir(self, spec):
        """배치 디렉터리. run 들이 **이 아래** 쌓인다.

        `ros2/runs/<타임스탬프>-batch-<유형>/<타임스탬프>-scenario/`

        AI 파트는 run 디렉터리를 그대로 복사해 쓰므로(RUN_ARTIFACT 의 G-a 실측)
        한 단계 깊어지는 것은 계약에 영향이 없다. 평면으로 쌓으면 100개 run 이
        수동 실행과 섞여 어느 것이 한 배치인지 알 수 없다.
        """
        from .recorder import _repo_runs_dir
        base = os.environ.get('EAGLEEYE_RUN_DIR') or _repo_runs_dir()
        path = os.path.join(base, '%s-batch-%s'
                            % (time.strftime('%Y%m%d-%H%M%S'),
                               spec['kind'].lower()))
        try:
            os.makedirs(path, exist_ok=True)
        except OSError as exc:
            raise cfgmod.ConfigError('배치 디렉터리를 만들지 못했다: %s' % exc)
        return path

    def _write_index(self, spec):
        """`batch.json` — 이 배치가 무엇을 모았는지의 색인.

        run 디렉터리 이름만으로는 유형도 샘플값도 알 수 없다. 이 파일이 없으면
        100개 run 을 사람이 meta.json 을 하나씩 열어 분류해야 한다.
        """
        if not self.dir:
            return
        with self.lock:
            payload = {
                'batch_id': os.path.basename(self.dir),
                'status': self.status,
                'message': self.message,
                'kind': spec['kind'],
                'kind_label': kindsmod.get(spec['kind']).LABEL,
                'map': self.app.config['map'],
                'count': spec['count'],
                'seed': spec['seed'],
                'factors': spec['factors'],
                'capture': spec['capture'],
                'started_at': (time.strftime('%Y-%m-%dT%H:%M:%S',
                                             time.localtime(self.started_at))
                               if self.started_at else None),
                'ok': sum(1 for r in self.runs if r['result'] == 'ok'),
                'failed': sum(1 for r in self.runs
                              if r['result'] not in ('ok', 'running')),
                'runs': [dict(r, run_dir=(os.path.basename(r['run_dir'])
                                          if r.get('run_dir') else None))
                         for r in self.runs],
            }
        try:
            with io.open(os.path.join(self.dir, 'batch.json'), 'w',
                         encoding='utf-8') as f:
                json.dump(payload, f, ensure_ascii=False, indent=2)
        except OSError:
            pass

    def _restore(self):
        """배치 전 설정으로 되돌린다. 실패해도 배치 결과에는 영향이 없다."""
        with self.lock:
            saved = self._saved
            self._saved = None
        if not saved:
            return
        try:
            with self.app.lock:
                self.app.config = saved['config']
                self.app.route = saved['route']
                self.app.suspect_route = saved['suspect_route']
                self.app.route_cum = (
                    None if not saved['route']
                    else cumulative_length(saved['route']['points']))
                # 경로를 직접 갈아끼웠다. 알리지 않으면 배치가 끝난 뒤에도
                # 화면에 마지막 run 의 경로와 주입 구간이 남는다.
                self.app.touch_route()
        except Exception as exc:                # noqa: BLE001
            self.log('warn', '설정을 되돌리지 못했다 — %s' % exc)

    def _finish(self, status, message=''):
        self._restore()
        with self.lock:
            self.status = status
            self.message = message
        kind = 'ok' if status == DONE else 'error'
        done = sum(1 for r in self.runs if r['result'] == 'ok')
        self.log(kind, '대량 수집 종료 — %d/%d 성공%s'
                 % (done, (self.spec or {}).get('count') or 0,
                    (' · ' + message) if message else ''))


def _samples(runner):
    try:
        return int((runner.snapshot() or {}).get('samples') or 0)
    except Exception:                           # noqa: BLE001
        return 0


def _live_npcs(runner):
    """마지막 틱에 살아 있던 주변 NPC 수. 모르면 None."""
    try:
        value = (runner.snapshot() or {}).get('npcs_live')
        return None if value is None else int(value)
    except Exception:                           # noqa: BLE001
        return None


def _preview_route(built):
    """미리보기 행 하나를 지도에 그리기 위한 기하.

    `app.route_view` 와 달리 **상태가 아니다.** 아직 아무것도 시작하지 않았고,
    화면은 이것을 지금 경로 위에 겹쳐 그렸다가 버린다. 그래서 서버에는 아무
    흔적도 남기지 않는다 — 미리보기를 눌렀다고 설정이 바뀌면 안 된다.
    """
    route = built['route']
    suspect = built.get('suspect_route')
    return {
        'points': thin_points(route['points'], PREVIEW_POINTS),
        # 옆 차선 주행만 채워진다. 나머지는 두 차가 같은 길을 탄다.
        'suspect_points': (thin_points(suspect['points'], PREVIEW_POINTS)
                           if suspect else None),
        'length': round(route['length'], 1),
        # 주변 트래픽 자리. 사람이 시작 전에 "앞에 한 대, 옆에 두 대" 를
        # 지도에서 볼 수 있어야 한다 — 대수만 적어 두면 어디에 서는지 모른다.
        'npcs': [{'start': npc['start'], 'slot': npc.get('slot'),
                  'speed_kmh': npc.get('speed_kmh')}
                 for npc in (built.get('npcs') or [])],
        'zones': [{
            'type': zone['type'],
            'label': (cfgmod.DISTURBANCE_TYPES.get(zone['type']) or {})
                     .get('label', zone['type']),
            'start': [round(v, 2) for v in zone['start']],
            'end': [round(v, 2) for v in zone['end']],
        } for zone in (built.get('zones') or [])],
    }


def _picked_view(picked):
    """뽑힌 값을 JSON 으로 낼 수 있게 줄인다. 위치 후보는 dict 라 요약한다."""
    out = {}
    for key, value in (picked or {}).items():
        if isinstance(value, dict):
            out[key] = {k: v for k, v in value.items()
                        if k in ('id', 'link', 'start_s', 'lane_link',
                                 'side', 'length', 'turn_deg', 'gap_median')}
        else:
            out[key] = value
    return out


def _intent_text(intent):
    bits = [intent.get('kind') or '?']
    if intent.get('lane_side'):
        bits.append(intent['lane_side'])
    if intent.get('lane_change_side'):
        # **어디서 바꾸는지까지 적는다.** 방향만 적으면 같은 줄이 100번 나온다.
        bits.append('%s %.0f m 에서 %.0f m 동안'
                    % (intent['lane_change_side'],
                       intent.get('change_start_s') or 0,
                       intent.get('change_length_m') or 0))
        if intent.get('into_patrol_lane'):
            bits.append('PATROL 차선으로')
    if intent.get('turn_side'):
        bits.append('%s %s도' % (intent['turn_side'], intent.get('turn_deg')))
        if intent.get('approach_m'):
            bits.append('진입 %.0f m' % intent['approach_m'])
    if intent.get('base_link'):
        # 회전은 그 링크가 **교차로 연결로**다. 사람이 미리보기에서 그것을
        # 구분할 수 있어야 한다 — 커브를 회전으로 모았던 일이 있었다.
        bits.append(('교차로 %s' if intent.get('turn_side') else '%s')
                    % intent['base_link'])
    if intent.get('length_m'):
        bits.append('%.0f m' % intent['length_m'])
    npcs = intent.get('npcs')
    if npcs:
        # **요청과 실제를 나란히 적는다** (주행 거리와 같은 이유). 맵에 옆
        # 차선이 없으면 건 대수만큼 서지 않는다.
        bits.append('NPC %d대' % npcs['placed']
                    if npcs['placed'] == npcs['requested']
                    else 'NPC %d/%d대' % (npcs['placed'], npcs['requested']))
    if intent.get('drive_short_reason'):
        # **요청과 실제를 나란히 적는다.** 실제 길이만 적으면 "1000 m 를 걸었는데
        # 왜 이 run 은 132 m 인가" 를 기록만 보고 알 수 없다.
        bits.append('요청 %.0f m — %s'
                    % (intent.get('drive_requested_m') or 0,
                       SHORT_LABELS.get(intent['drive_short_reason'],
                                        intent['drive_short_reason'])))
    return ' · '.join(str(b) for b in bits)


def _outcome_text(outcome):
    return {
        'TIMEOUT': '시간 초과 — 주행이 한도 안에 끝나지 않았다',
        'ABORT_OFFSET': '경로 이탈 — 차가 경로를 8 m 넘게 벗어났다',
        'SUSPECT_GONE': 'SUSPECT 가 사라졌다',
        'ERROR': '주행 루프가 실패했다',
        'STOPPED': '주행이 끝나기 전에 멈췄다',
    }.get(outcome, '알 수 없는 종료 — %s' % outcome)
