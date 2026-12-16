# -*- coding: utf-8 -*-
"""**데이터 유형** — 무엇을 100회 반복해서 모으는가.

유형은 "이 데이터의 정체성" 을 정하고, 나머지는 `factors.py` 가 흔든다.

    서로 다른 차선 주행  SUSPECT 가 PATROL 기준 같은/1칸 우측/1칸 좌측 차선
    직선 주행            둘 다 직선 구간
    좌회전 / 우회전      교차로에서 한 번 돌고 끝난다
    차선 변경            곧게 달리다 한 칸 옆으로 바꾸고 끝난다

## 유형을 늘리는 방법

`CollectionKind` 를 상속해 세 가지만 채우고 `@register` 를 붙인다.

    FACTOR_KEYS   `factors.FACTORS` 중 이 유형이 쓰는 요소
    catalog()     맵에서 조건을 만족하는 위치 후보 (`mgeo/shapes.py` 가 찾는다)
    build()       뽑힌 값으로 (설정 patch, 경로 요청) 를 만든다

관리 페이지는 `/api/bootstrap` 이 실어 보내는 이 목록으로 화면을 그리므로
**UI 를 고치지 않아도 유형이 늘어난다.** `DISTURBANCE_TYPES`·`NPC_KINDS` 와
같은 규약이다.

## 경로는 한 곳에서만 만든다

유형은 **좌표 두 개**만 정하고 경로 탐색은 `graph.route_between` 이 한다 —
사람이 지도를 두 번 누르는 것과 같은 경로다. 배치가 다른 방법으로 경로를
만들면 수동 실행과 자동 실행의 데이터 성격이 갈린다.

인접 차선 경로만 예외로 `graph.parallel_route` 를 쓴다. 좌표를 차선 폭만큼
밀어 다시 탐색하면 두 칸 옆 차로가 잡힌다 (실측 — `mgeo/graph.py` 머리말).
"""
from __future__ import annotations

import random

from ..ad import PathManager
from ..mgeo import shapes
from ..mgeo.graph import (LANE_CHANGE_MAX_M, LANE_CHANGE_MIN_M,
                         LANE_CHANGE_SEC, MGeoError, lane_change_length)
from . import config as cfgmod
from . import factors as fac
from . import traffic

_REGISTRY = {}

# 이상주행 주입 요소 묶음 — 유형은 이 넷을 따로 세지 않고 통째로 붙인다.
# 주입 유형만 붙이고 크기·지속·간격을 빠뜨린 유형이 생기면, 같은 사행이 어느
# 유형에서는 조절되고 어느 유형에서는 안 되는 채로 데이터가 쌓인다.
DISTURBANCE_KEYS = ('disturbance', 'disturbance_magnitude',
                    'disturbance_duration', 'disturbance_interval')


def register(cls):
    if not cls.KEY:
        raise ValueError('유형에 KEY 가 없다: %r' % cls)
    if cls.KEY in _REGISTRY:
        raise ValueError('유형 KEY 가 겹친다: %s' % cls.KEY)
    _REGISTRY[cls.KEY] = cls()
    return cls


def get(key):
    if key not in _REGISTRY:
        raise cfgmod.ConfigError('모르는 데이터 유형이다: %r' % (key,))
    return _REGISTRY[key]


def keys():
    return list(_REGISTRY)


def describe():
    """관리 페이지에 보낼 유형 목록. JSON 으로 그대로 나간다."""
    return {key: {
        'label': kind.LABEL,
        'doc': kind.DOC,
        'factors': list(kind.FACTOR_KEYS),
        'factor_specs': fac.describe(kind.FACTOR_KEYS, kind.FACTOR_DEFAULTS),
    } for key, kind in _REGISTRY.items()}


def _drive_info(requested_m, reached_m, reason):
    """의도에 남길 주행 거리 세 값.

    **요청과 실제를 나란히 남긴다.** 실제 길이만 남기면 "1000 m 를 걸었는데 왜
    132 m 인가" 를 기록만 보고 알 수 없다 — 그 물음이 이 변경의 출발점이었다.
    """
    return {
        'drive_requested_m': (None if requested_m is None
                              else round(float(requested_m), 1)),
        'drive_reached_m': round(float(reached_m), 1),
        'drive_short_reason': reason,
    }


def _or_default(value, fallback):
    """비워 둔 요소는 기본값이다. **0 은 비운 것이 아니다** — 크기 0 을 적어
    "주입은 걸되 흔들지 않는다" 를 만들 수 있어야 한다."""
    return float(fallback if value is None else value)


def _place_info(candidate):
    """어느 출발점이었는지. 같은 링크에서 100 m 마다 뽑으므로 링크만으로는 모자라다.

    두 run 이 같은 도로를 달렸는지는 나중에 `link_path` 로 따진다. 여기 남기는
    것은 **뽑기가 어디였는지** 다 — 같은 시드를 다시 돌려 재현할 때 쓴다.
    """
    return {
        'base_link': candidate['link'],
        'base_start_m': candidate.get('start_s'),
        'place_id': candidate.get('id'),
    }


class CollectionKind:
    """유형 하나. 상태를 갖지 않는다 — 후보 캐시는 부르는 쪽이 들고 있다."""

    KEY = ''
    LABEL = ''
    DOC = ''
    FACTOR_KEYS = ()
    # 이 유형에서만 다른 요소 기본값. 같은 요소라도 유형에 따라 예사로운 값이
    # 다르다 — `SUSPECT 차선` 은 옆 차선 주행의 정체성이라 `1칸 우측` 이지만,
    # 차선 변경에서는 시작 차선일 뿐이라 `같은 차선` 에서 시작하는 것이 예사다.
    FACTOR_DEFAULTS = {}
    # 주행 거리를 채우려고 길을 이을 때 **교차로를 돌아도 되는가**
    # (`shapes.extend_route`). 유형의 정체성이 "곧게 달린다" 면 거짓이다.
    EXTEND_ALLOW_TURN = False

    def catalog(self, graph, settings=None):
        """맵에서 찾은 위치 후보 목록. 비어 있으면 이 맵에서는 못 모은다."""
        raise NotImplementedError

    def build(self, graph, picked, catalog=None, rng=None):
        """뽑힌 요소 값으로 run 하나를 정의한다.

        돌려주는 dict
            config    `config.normalize` 가 받는 부분 설정
            route     기준 경로 (PATROL 이 타는 것)
            suspect   SUSPECT 전용 경로. 없으면 기준 경로를 같이 탄다
            npcs      주변 트래픽 스펙 목록. 비어 있으면 도로에 두 대뿐이다
            intent    의도 기록 — 무엇을 모으려 한 run 인지. meta.json 에 남는다

        `rng` 는 요소를 뽑은 난수원이다. 주변 트래픽의 흔들림(종방향 자리 ·
        속도)이 여기서 나온다 — **같은 run seed 면 같은 트래픽이어야** 미리보기와
        실제 run 이 어긋나지 않는다.
        """
        raise NotImplementedError

    # ── 공통 도우미 ─────────────────────────────────────────
    def _route(self, graph, candidate, picked):
        """요청한 주행 거리만큼 달리는 경로 — (경로, 주행 거리 기록).

        후보보다 **짧게** 요청하면 도착점을 당기고(`shapes.trim_route`), **길게**
        요청하면 앞으로 길을 이어 늘린다(`shapes.extend_route`).

        예전에는 자르기만 했다. 그래서 1000 m 를 고정해도 후보가 132 m 면 132 m 만
        달렸고, 위치가 변동이라 run 마다 거리가 들쭉날쭉했다 — 고정해 둔 값이
        아무것도 정하지 않았다 (실측 2026-09-18 · S15P21A205-201).

        늘리다 유형의 정체성이 깨지는 지점은 `_extension_ok` 가 막는다.
        """
        drive_m = (picked or {}).get('drive_m')
        base = graph.route_between(candidate['start'], candidate['goal'])
        if drive_m is None:
            return base, _drive_info(None, base['length'], None)

        want = float(drive_m)
        if want > base['length']:
            link = graph.links.get(candidate.get('link'))
            if link is None:
                return base, _drive_info(want, base['length'], shapes.SHORT_NO_ROAD)
            route, reason = shapes.extend_route(
                graph, link, base, want,
                self._extension_ok(graph, candidate, picked),
                allow_turn=self._extend_allow_turn(picked))
            return route, _drive_info(want, route['length'], reason)

        start, goal = shapes.trim_route(base['points'], want)
        route = (base if goal == base['points'][-1]
                 else graph.route_between(start, goal))
        return route, _drive_info(want, route['length'], None)

    def _extension_ok(self, graph, candidate, picked):
        """늘린 경로를 받을지 판정하는 함수. None 이면 무조건 받는다.

        유형마다 "늘려도 같은 데이터인가" 의 잣대가 다르다 — 차선 주행은 옆
        차선이 끝까지 있어야 하고, 직선 주행은 계속 곧아야 한다.
        """
        return None

    def _extend_allow_turn(self, picked):
        """이 run 에서 **교차로를 돌아서라도** 길을 이을 것인가.

        유형 상수(`EXTEND_ALLOW_TURN`)가 기본이지만, 같은 유형 안에서 요소가
        정체성을 바꾸면 run 마다 갈린다 — `서로 다른 차선 주행` 의 `직선 도로만`
        이 그렇다.
        """
        return self.EXTEND_ALLOW_TURN

    def drive_plan(self, graph, picked):
        """이 요소 조합이 **실제로** 몇 m 를 달리게 되는가. 미리보기가 쓴다.

        `build` 를 다 돌리지 않는다 — 미리보기는 규모만큼(최대 1000회) 확인해야
        하는데 NPC·구간까지 만들면 감당이 안 된다. 거리를 정하는 것은 `_route`
        하나이므로 그것만 부른다.

        주행 거리를 안 쓰는 유형(회전)은 None 이다.
        """
        if 'drive_m' not in self.FACTOR_KEYS:
            return None
        _, drive = self._route(graph, picked['location'], picked)
        return drive

    def drive_key(self, picked):
        """같은 경로가 나오는 조합을 한 묶음으로 보는 열쇠.

        미리보기가 이것으로 캐시한다. 100회를 걸어도 위치 후보는 수십 개뿐이라
        대부분 겹치고, 겹치는 만큼 `route_between` 을 다시 부르지 않는다
        (실측 — 캐시 없이 run 당 226 ms, 100회면 23초다).
        """
        location = picked.get('location') or {}
        # **링크가 아니라 후보 id 다.** 링크 하나에서 출발점을 여러 개 뽑으므로
        # (`shapes.CANDIDATE_START_STEP_M`) 링크로 묶으면 서로 다른 출발점이
        # 같은 것으로 캐시된다.
        return (location.get('id') or location.get('link'),
                round(float(picked.get('drive_m') or 0.0), 1))

    @staticmethod
    def _common_config(picked):
        """어느 유형이나 같은 방식으로 설정에 들어가는 요소들."""
        out = {
            'environment': {},
            'patrol': {},
            'suspect': {},
        }
        if 'weather' in picked:
            out['environment']['weather'] = picked['weather']
        if 'hour' in picked:
            out['environment']['hour'] = int(picked['hour'])
        if 'gap_m' in picked:
            out['patrol']['gap_m'] = float(picked['gap_m'])
        if 'suspect_kmh' in picked:
            out['suspect']['max_velocity_kmh'] = float(picked['suspect_kmh'])
        return out

    @staticmethod
    def _zones(picked, route):
        """주입 요소가 켜져 있으면 경로 전체를 덮는 구간 하나를 만든다.

        구간을 경로 전체로 두는 것은 의도적이다 — 배치는 "어디서" 가 아니라
        "무엇을" 모으는 것이고, 어디서 쏠지는 `interval` 이 정한다. 지점을
        고르고 싶으면 수동 실행으로 한다.

        크기·지속·간격은 요소로 흔들 수 있다. **뽑은 값이 비었으면 여기서
        유형 기본값으로 채워 적는다** — `config.normalize_zone` 도 같은 값으로
        채우지만, 비운 채로 넘기면 `meta.json` 의 구간이 "무엇으로 쏘았는가" 를
        말하지 않는다. 기록만 보고 run 을 가릴 수 있어야 한다.
        """
        kind = picked.get('disturbance') or 'NONE'
        if kind == 'NONE':
            return []
        spec = cfgmod.DISTURBANCE_TYPES[kind]
        pts = route['points']
        return [{
            'type': kind,
            'start': list(pts[0]),
            'end': list(pts[-1]),
            'magnitude': _or_default(picked.get('disturbance_magnitude'),
                                     spec['magnitude']),
            'duration': _or_default(picked.get('disturbance_duration'),
                                    spec['duration']),
            'interval': _or_default(picked.get('disturbance_interval'),
                                    cfgmod.ZONE_DEFAULTS['interval']),
        }]

    @staticmethod
    def _traffic(graph, picked, route, suspect_route, rng=None):
        """주변 NPC — (스펙 목록, 의도 기록). `npc_count` 를 안 쓰면 빈 목록이다.

        자리를 정하는 것은 `runtime/traffic.py` 다. 여기서는 유형이 만든 경로
        둘을 넘겨 줄 뿐이다 — 어느 유형이나 "PATROL 경로와 SUSPECT 경로" 로
        트래픽 자리가 정해지므로 유형마다 다시 쓸 것이 없다.

        `rng` 가 없으면 뽑힌 값에서 만든다. 시험이 `build` 를 직접 부를 때인데,
        그때도 **같은 입력이면 같은 트래픽**이어야 결과를 단언할 수 있다.
        """
        count = int(picked.get('npc_count') or 0)
        if count <= 0:
            return [], None
        if rng is None:
            rng = random.Random(repr(sorted(
                (k, str(v)) for k, v in picked.items())))
        gap = float(picked.get('gap_m')
                    or cfgmod.DEFAULTS['patrol']['gap_m'])
        target = float(picked.get('suspect_kmh')
                       or cfgmod.DEFAULTS['suspect']['max_velocity_kmh'])
        variety = picked.get('npc_variety') or traffic.VARIETY_MIXED
        # **비운 칸이 "SUSPECT 목표를 따라가라" 다** (`factors.npc_speed_kmh`).
        # `or` 를 쓰면 그 뜻과 "0 을 걸었다" 가 같아진다.
        npc_kmh = picked.get('npc_speed_kmh')
        return traffic.plan(graph, route, suspect_route, gap, count, rng, target,
                            variety=variety, npc_kmh=npc_kmh)


@register
class LaneRelative(CollectionKind):

    KEY = 'LANE_RELATIVE'
    LABEL = '서로 다른 차선 주행'
    DOC = ('SUSPECT 가 PATROL 기준 같은 차선 · 1칸 우측 · 1칸 좌측에서 앞서 '
           '달린다. 직선·곡선을 가리지 않는다 — `도로 형상` 을 `직선 도로만` 으로 '
           '두면 직선 주행과 같은 잣대(방향 변화 %.0f도 이내)로 좁힌다.'
           % shapes.STRAIGHT_TOL_DEG)
    FACTOR_KEYS = ('lane_side', 'road_shape', 'location', 'drive_m',
                   'suspect_kmh', 'gap_m', 'weather', 'hour',
                   'npc_count', 'npc_variety', 'npc_speed_kmh') + DISTURBANCE_KEYS
    # **돌아도 된다.** 이 유형이 정하는 것은 "SUSPECT 가 PATROL 기준 어느 차선에
    # 있는가" 이지 길이 곧은가가 아니다. 곧은 길이 모자랄 때만 쓰이고(`extend_route`),
    # 돌아서 옆 차선이 끊기면 `_extension_ok` 가 막는다.
    # `직선 도로만` 인 run 에서는 `_extend_allow_turn` 이 거짓으로 뒤집는다.
    EXTEND_ALLOW_TURN = True

    # 차선 방향 -> parallel_route 의 side
    SIDES = {'SAME': None, 'RIGHT_1': 'right', 'LEFT_1': 'left'}

    def catalog(self, graph, settings=None):
        """차선에 따라 후보가 다르다 — 우측 차선이 있는 구간과 좌측이 있는 구간이
        같지 않다.

        **차선을 변동으로 두면 양쪽이 다 되는 구간만 남긴다.** 한쪽만 되는
        구간에서 반대쪽이 뽑히면 그 run 은 "차선 변경이 허용되지 않는다" 로
        실패한다 — 규모 100을 걸어 두고 절반이 그렇게 날아가면 뜻이 없다.

        `SAME` 은 인접 차선이 필요 없지만 **같은 후보 집합을 쓴다.** 그래야
        "같은 차선" 과 "1칸 우측" 을 같은 장소에서 모아 비교할 수 있다.

        `도로 형상` 이 `직선 도로만` 이면 링크 안의 곧은 부분 구간에서만 뽑는다
        (`shapes.lane_pair_candidates` 의 `straight_only`).
        """
        want = self._wanted_sides(settings)
        straight = self._wants_straight(settings)
        # **링크 하나에 후보가 여럿이다** — 출발점을 100 m 마다 밀기 때문이다
        # (`shapes.CANDIDATE_START_STEP_M`). 링크를 열쇠로 dict 를 만들면 링크당
        # 하나만 남아 후보가 통째로 준다 (실측 2026-09-18 — 98곳이 41곳이 됐다).
        # 묶는 까닭은 "양쪽이 다 되는 링크" 를 고르기 위해서이므로 값은 목록으로 둔다.
        pools = {}
        for side in ('right', 'left'):
            by_link = {}
            for c in shapes.lane_pair_candidates(graph, side,
                                                 straight_only=straight):
                by_link.setdefault(c['link'], []).append(c)
            pools[side] = by_link

        need = [s for s in want if s is not None]
        if not need:
            # SAME 만 모은다. 후보가 많은 쪽 기준으로 위치를 고른다.
            best = max(pools.values(),
                       key=lambda d: sum(len(v) for v in d.values()))
            return [c for link in sorted(best) for c in best[link]]

        links = None
        for side in need:
            keys = set(pools[side])
            links = keys if links is None else (links & keys)
        primary = pools[need[0]]
        return [c for link in sorted(links or ()) for c in primary[link]]

    def _wanted_sides(self, settings):
        """설정이 쓸 수 있는 차선 방향들 — parallel_route 의 side 값 (None=같은 차선)."""
        setting = (settings or {}).get('lane_side') or fac.default_setting('lane_side')
        if setting.get('mode') == fac.MODE_FIXED:
            values = [setting.get('value')]
        else:
            values = setting.get('choices') or list(self.SIDES)
        return [self.SIDES.get(v) for v in values]

    def _wants_straight(self, settings):
        """이 설정이 `직선 도로만` 을 뽑을 수 있는가 — 그러면 카탈로그를 좁힌다.

        **변동으로 둬도 좁힌다.** 카탈로그는 배치마다 한 번 만드는데
        (`runtime/batch.py:catalog`), 넓게 두면 곧지 않은 자리가 뽑힌 run 이
        `직선 도로만` 이라고 적힌 채 커브를 달린다. `SUSPECT 차선` 이 양쪽을
        다 되는 곳만 남기는 것과 같은 판단이다 — 좁은 쪽에 맞춘다.
        """
        setting = ((settings or {}).get('road_shape')
                   or fac.default_setting('road_shape'))
        if setting.get('mode') == fac.MODE_FIXED:
            values = [setting.get('value')]
        else:
            values = (setting.get('choices')
                      or fac.spec('road_shape')['choices'])
        return 'STRAIGHT_ONLY' in values

    def _extend_allow_turn(self, picked):
        """`직선 도로만` 이면 교차로를 돌아 잇지 않는다 — 직선 주행과 같다.

        `_extension_ok` 의 직선 검사만으로도 돌아 나간 경로는 거절되지만, 그
        전에 막는 편이 싸다. 후퇴를 한 번 할 때마다 1000 m 경로를 다시 재기
        때문이다 (`shapes.EXTEND_STEP_M` 머리말의 실측).
        """
        if (picked or {}).get('road_shape') == 'STRAIGHT_ONLY':
            return False
        return super()._extend_allow_turn(picked)

    def _extension_ok(self, graph, candidate, picked):
        """옆 차선이 **늘린 구간에서도** 카탈로그와 같은 잣대로 성립해야 한다.

        느슨하게 보면 SUSPECT 가 한 칸 옆이 아닌 곳을 타고도 그 run 은 "1칸 우측"
        이라고 적힌다. 같은 착오를 카탈로그에서 한 번 겪었다
        (`shapes.lane_pair_candidates` 머리말).

        다만 **최소 간격만은 눅게 본다** (`LANE_EXTEND_MIN_GAP_M`). 후보 하나를
        재는 잣대를 400~1000 m 경로의 최솟값에 그대로 쓰면 한 지점이 좁아진 것으로
        전체가 버려진다 — 그 머리말에 실측이 있다. 라벨이 맞는지를 지키는 것은
        부호와 중앙값 검사이고, 그 둘은 그대로다.

        `SAME` 은 옆 차선이 필요 없으므로 제한하지 않는다.

        `직선 도로만` 이면 **곧기도 같이 본다** — 카탈로그가 곧은 구간에서만
        뽑았는데 연장이 커브를 물고 오면 후보를 좁힌 뜻이 없다. 직선 검사를
        앞에 두는 것은 값싸기 때문이다. 옆 차선 검사는 `parallel_route` 를
        돌리고, 그것이 연장 후퇴마다 걸리는 비용이다.
        """
        checks = []
        if picked.get('road_shape') == 'STRAIGHT_ONLY':
            checks.append(lambda route: shapes.straight_ok(route['points']))
        side = self.SIDES.get(picked.get('lane_side') or 'SAME')
        link = graph.links.get(candidate.get('link'))
        if side is not None and link is not None:
            checks.append(lambda route: shapes.lane_pair_ok(
                graph, route, side, link,
                min_gap=shapes.LANE_EXTEND_MIN_GAP_M) is not None)
        if not checks:
            return None
        return lambda route: all(check(route) for check in checks)

    def drive_key(self, picked):
        # 같은 후보라도 차선 방향·도로 형상이 다르면 늘릴 수 있는 거리가 다르다.
        return super().drive_key(picked) + (picked.get('lane_side'),
                                            picked.get('road_shape'))

    def build(self, graph, picked, catalog=None, rng=None):
        candidate = picked['location']
        route, drive = self._route(graph, candidate, picked)
        lane = picked.get('lane_side') or 'SAME'
        side = self.SIDES.get(lane)

        suspect = None
        separation = None
        if side is not None:
            suspect = graph.parallel_route(route, side)
            separation = shapes.lane_separation(route['points'], suspect['points'])

        npcs, npc_info = self._traffic(graph, picked, route, suspect, rng)
        return {
            'config': self._common_config(picked),
            'route': route,
            'suspect_route': suspect,
            'zones': self._zones(picked, route),
            'npcs': npcs,
            'intent': {
                'npcs': npc_info,
                'kind': self.KEY,
                'lane_side': lane,
                'road_shape': picked.get('road_shape') or 'ANY',
                # **달린 경로에서 다시 잰다.** 후보가 곧았다는 말만으로는
                # 연장이 커브를 물고 왔는지 기록만 보고 가릴 수 없다
                # (`StraightDrive` 가 같은 까닭으로 남긴다 · S15P21A205-202).
                'bend_max_deg': round(shapes.straight_bend_deg(route['points']), 1),
                'lane_link': None if suspect is None else suspect['link_path'][0],
                'lane_gap_m': (None if separation is None
                               else [round(v, 2) for v in separation]),
                # **부호 있는 실측값.** 크기만 남기면 "1칸 우측" 이라고 적힌 run 이
                # 실제로 좌측을 달렸는지 기록만으로 가릴 수 없다 (실측 —
                # runs/20260917-123204-batch-lane_relative 의 run 4·10·15).
                'lane_offset_m': (None if suspect is None
                                  else suspect.get('lane_offset_m')),
                **_place_info(candidate),
                'length_m': round(route['length'], 1),
                **drive,
            },
        }


@register
class StraightDrive(CollectionKind):

    KEY = 'STRAIGHT'
    LABEL = '직선 주행'
    DOC = ('둘 다 직선 구간을 달린다 — 방향 변화 %.0f도 이내, %.0f m 이상.'
           % (shapes.STRAIGHT_TOL_DEG, shapes.STRAIGHT_MIN_M))
    FACTOR_KEYS = ('location', 'drive_m', 'suspect_kmh', 'gap_m',
                   'weather', 'hour', 'npc_count', 'npc_variety',
                   'npc_speed_kmh') + DISTURBANCE_KEYS

    def catalog(self, graph, settings=None):
        return shapes.straight_candidates(graph)

    def _extension_ok(self, graph, candidate, picked):
        """늘린 구간까지 포함해 **계속 직선**이어야 한다.

        직선 후보는 링크 끝에서 커브로 넘어가는 곳이 많다. 그냥 이으면 "직선
        주행" 이라고 적힌 데이터가 커브를 품는다.

        **양끝 방향차로 재지 않는다** — 좌로 꺾은 만큼 우로 꺾으면 0도고, 한
        바퀴 돌아도 0도다. 실제로 주행로를 한 바퀴 돈 경로가 그 잣대를 통과해
        직선으로 기록됐다 (`mgeo/shapes.py` 의 `STRAIGHT_WINDOW_M` 머리말에 실측).
        카탈로그와 같은 `shapes.straight_ok` 를 쓴다.
        """
        return lambda route: shapes.straight_ok(route['points'])

    def build(self, graph, picked, catalog=None, rng=None):
        candidate = picked['location']
        route, drive = self._route(graph, candidate, picked)
        npcs, npc_info = self._traffic(graph, picked, route, None, rng)
        return {
            'config': self._common_config(picked),
            'route': route,
            'suspect_route': None,
            'zones': self._zones(picked, route),
            'npcs': npcs,
            'intent': {
                'npcs': npc_info,
                'kind': self.KEY,
                **_place_info(candidate),
                'length_m': round(route['length'], 1),
                # **달린 경로에서 다시 잰다.** 후보 값을 그대로 적으면 연장이
                # 커브를 물고 와도 기록은 후보가 곧았다는 말만 한다 — 한 바퀴
                # 돈 run 의 후보 값이 0.7도였다 (S15P21A205-202).
                'turn_deg': round(shapes.heading_change(
                    route['points'], 0, len(route['points']) - 1), 1),
                'bend_max_deg': round(shapes.straight_bend_deg(route['points']), 1),
                'base_turn_deg': candidate.get('turn_deg'),
                **drive,
            },
        }


@register
class SingleTurn(CollectionKind):
    """**교차로에서** 좌/우회전한다. 휘어진 차선을 따라 달리는 것이 아니다.

    사용자 보고 2026-09-17 — 회전 방향을 골랐는데 매 run 이 좌·우로 휘어진 단일
    차선을 따라 달렸다. 회전을 "경로 접선의 누적 변화" 로 찾았기 때문이고, KIAPI
    에서 그 기준에 걸리는 곳은 전부 본선 커브였다. 이제 MGeo 의 교차로 연결로
    (`link_type` 1)를 밟는 경로만 후보다 (`mgeo/shapes.py` 머리말).
    """

    KEY = 'TURN'
    LABEL = '좌회전 / 우회전'
    DOC = ('교차로에서 한 번 돌고 끝난다. 맵에 그 방향 후보가 없을 수 있다 — '
           '후보 수는 미리보기에 나온다.')
    FACTOR_KEYS = ('turn_side', 'location', 'suspect_kmh', 'gap_m',
                   'weather', 'hour', 'npc_count', 'npc_variety',
                   'npc_speed_kmh') + DISTURBANCE_KEYS

    # SUSPECT 가 교차로에서 이만큼은 앞에 여유를 두고 출발해야 한다. 진입 직선이
    # 추적 간격보다 짧으면 SUSPECT 가 **교차로 안에서** 스폰돼 회전을 놓친다.
    GAP_MARGIN_M = 10.0

    def catalog(self, graph, settings=None):
        """회전 후보는 방향으로 갈린다. 고른 방향만 돌려준다.

        회전은 주행 거리를 흔들지 않는다 — 경로를 당기면 교차로 전에 끝난다.
        """
        setting = ((settings or {}).get('turn_side')
                   or fac.default_setting('turn_side'))
        if setting.get('mode') == fac.MODE_FIXED:
            want = {setting.get('value')}
        else:
            want = set(setting.get('choices') or ('LEFT', 'RIGHT'))
        return [c for c in shapes.turn_candidates(graph) if c['side'] in want]

    def build(self, graph, picked, catalog=None, rng=None):
        candidate = picked['location']
        # 회전 후보의 좌표는 이미 "진입 직선 + 교차로 + 진출" 로 잡혀 있다.
        # 자르지 않는다.
        route = graph.route_between(candidate['start'], candidate['goal'])
        want = picked.get('turn_side')
        if want and candidate['side'] != want:
            raise MGeoError('뽑힌 후보가 %s 인데 %s 를 요청했다'
                            % (candidate['side'], want))
        config = self._common_config(picked)
        gap, capped = self._fit_gap(picked.get('gap_m'), candidate)
        if gap is not None:
            config['patrol']['gap_m'] = gap
        # **간격을 줄인 뒤에 트래픽을 놓는다.** SUSPECT 자리가 간격으로 정해지고
        # 앞차는 그 앞에 서므로, 줄이기 전 값으로 놓으면 교차로 안에 앉는다.
        npc_picked = dict(picked)
        if gap is not None:
            npc_picked['gap_m'] = gap
        npcs, npc_info = self._traffic(graph, npc_picked, route, None, rng)
        return {
            'config': config,
            'route': route,
            'suspect_route': None,
            'zones': self._zones(picked, route),
            'npcs': npcs,
            'intent': {
                'npcs': npc_info,
                'kind': self.KEY,
                'turn_side': candidate['side'],
                'turn_deg': candidate['turn_deg'],
                'turn_s': candidate.get('turn_s'),
                # 꺾이는 교차로 연결로 — "어느 교차로인가" 가 이 값이다
                'base_link': candidate['link'],
                'approach_m': candidate.get('approach_m'),
                'exit_m': candidate.get('exit_m'),
                'length_m': round(route['length'], 1),
                'gap_m': gap,
                # 줄였을 때만 원래 뽑힌 값을 남긴다. 기록만 보고 "왜 간격이
                # 설정한 범위 밖인가" 를 알 수 있어야 한다.
                'gap_requested_m': capped,
            },
        }

    def _fit_gap(self, gap, candidate):
        """추적 간격을 진입 직선 안으로 줄인다 — (쓸 값, 줄였으면 원래 값).

        SUSPECT 는 경로 시작점에서 추적 간격만큼 앞에 놓인다
        (`runtime/runner.py`). 진입 직선이 35 m 인데 간격이 35 m 면 SUSPECT 가
        교차로 입구에서 출발해 회전 데이터가 반쪽이 된다.

        줄이지 않았으면 두 번째 값이 None 이다 — 반올림 차이를 "줄였다" 로
        적으면 기록에서 그 구분이 사라진다.
        """
        if gap is None:
            return None, None
        asked = float(gap)
        approach = float(candidate.get('approach_m') or 0.0)
        if approach <= 0.0:
            return round(asked, 1), None
        limit = max(float(fac.spec('gap_m')['lo']),
                    approach - self.GAP_MARGIN_M)
        if asked <= limit:
            return round(asked, 1), None
        return round(limit, 1), round(asked, 1)


@register
class LaneChange(CollectionKind):
    """**차선을 한 번 바꾸고 끝난다.** 곧게 달리다 옆 차선으로 옮겨 가는 거동
    자체가 이 데이터의 정체성이다.

    그래서 주행 거리를 흔들지 않는다. run 길이는 네 조각의 합으로 정해진다 —

        추적 간격    SUSPECT 는 자기 경로에서 이만큼 앞에 놓인다 (`runtime/runner.py`)
        진입 직선    `change_at_m` — 출발해서 곧게 달리는 구간
        전이         목표 속도 × `CHANGE_SEC` (아래)
        이탈         `exit_m` — 바꾼 차선에서 자리를 잡고 끝낸다 (정지 거리만큼)

    `서로 다른 차선 주행` 과 갈리는 점이 여기다. 그쪽은 **줄곧 한 차선에서**
    나란히 달리는 데이터고, 이쪽은 옮겨 가는 순간이 전부다.

    시작 차선과 변경 방향이 묶여 도착 차선이 정해진다 — `1칸 우측`에서
    `좌측으로` 바꾸면 SUSPECT 가 **PATROL 차선 앞으로 끼어든다**
    (`intent.into_patrol_lane`).
    """

    KEY = 'LANE_CHANGE'
    LABEL = '차선 변경'
    DOC = ('SUSPECT 가 PATROL 기준 같은 차선 · 1칸 우측 · 1칸 좌측에서 곧게 '
           '달리다 한 칸 옆으로 바꾸고 끝난다. 주행 거리는 흔들지 않는다 — '
           '추적 간격 + 진입 직선 + 전이 + 이탈로 정해진다.')
    FACTOR_KEYS = ('lane_side', 'lane_change_side', 'location', 'change_at_m',
                   'suspect_kmh', 'gap_m', 'weather', 'hour',
                   'npc_count', 'npc_variety', 'npc_speed_kmh') + DISTURBANCE_KEYS
    # 시작 차선은 **같은 차선이 기본**이다. 옆 차선 주행과 달리 여기서는 시작
    # 차선이 정체성이 아니고, 같은 차선에서 시작하는 쪽이 후보도 가장 많다
    # (실측 2026-09-19 · KIAPI — 같은 차선 25~26곳, 1칸 옆에서 더 옆으로 16~17곳).
    FACTOR_DEFAULTS = {'lane_side': {'mode': fac.MODE_FIXED, 'value': 'SAME'}}

    # PATROL 기준 시작 차선 -> parallel_route 의 side
    SIDES = {'SAME': None, 'RIGHT_1': 'right', 'LEFT_1': 'left'}
    CHANGE_SIDES = {'LEFT': 'left', 'RIGHT': 'right'}
    # 왼쪽이 양수 — `lane_offset_m`·`rel_y` 와 같은 축이다
    LANE_REL = {'SAME': 0, 'RIGHT_1': -1, 'LEFT_1': 1}
    CHANGE_REL = {'LEFT': 1, 'RIGHT': -1}

    # 차선을 바꾸는 데 쓰는 시간 [s]. 전이 거리는 여기에 속도를 곱해 나온다.
    #
    # **거리를 고정하지 않는 까닭**은 속도를 흔들기 때문이다. 35 m 로 박아 두면
    # 30 km/h 에서는 4.2초, 50 km/h 에서는 2.5초가 걸려 run 마다 거동이 제각각이
    # 된다. 시간을 고정하면 횡가속이 일정하다 — smoothstep 의 최대 횡가속은
    # 차선폭×6/T² 이라 3.5 m·4초면 1.3 m/s² 고, 이는 실제 차선 변경의 값이다
    # (급차선변경은 2 m/s² 위다).
    #
    # **값과 식은 `mgeo/graph.py` 가 들고 있다.** 경유 경로의 차선 변경
    # (`route_through`)이 같은 거리를 써야 하기 때문이다 — 두 군데에 적으면
    # 한쪽만 고쳐져 같은 40 km/h 가 서로 다른 거동이 된다.
    CHANGE_SEC = LANE_CHANGE_SEC
    # 전이 거리의 위아래 한계 [m]. 아주 느린 run 에서 8 m 만에 3.5 m 를 옮기면
    # 조향이 꺾이고, 아주 빠른 run 에서는 전이만 100 m 를 먹는다.
    CHANGE_MIN_M = LANE_CHANGE_MIN_M
    CHANGE_MAX_M = LANE_CHANGE_MAX_M
    # 바꾼 뒤 더 달리는 구간 [m]. 0 으로 두면 옮겨 가는 도중에 경로가 끝나
    # **차선 변경이 끝나는 장면이 없는** run 이 된다.
    #
    # **정지 거리만큼은 둔다.** 참값 AD 는 경로 끝에 서려고 `DECEL_LIMIT` 로
    # 목표 속도를 미리 낮추는데(`ad/path_manager.py`), 그 램프가 전이 구간까지
    # 뻗치면 SUSPECT 가 **차선을 바꾸면서 감속한다.** 실측 2026-09-19 (이탈을
    # 25 m 로 두고 잰 전이 끝의 목표 속도) — 30 km/h 는 30.0 그대로였지만
    # 40 km/h 는 35.5, 50 km/h 는 36.4 로 떨어졌다. 감속과 차선 변경이 겹친
    # 데이터는 둘 중 무엇이 거동인지 가릴 수 없다.
    EXIT_MIN_M = 25.0
    EXIT_MARGIN_M = 10.0

    def catalog(self, graph, settings=None):
        """설정이 뽑을 수 있는 차선 이동이 **모두** 되는 곧은 구간.

        길이 기준은 **가장 긴 run** 이다 (간격·진입 직선·속도의 최댓값). 뽑기
        마다 다시 거르지 않고 후보 목록에서 한 번에 거른다 — 못 가는 곳이
        뽑히면 그 run 이 통째로 날아간다 (`shapes.lane_change_candidates`).
        """
        return shapes.lane_change_candidates(
            graph, self._chains(settings), self._max_length(settings))

    def _chains(self, settings):
        """설정이 뽑을 수 있는 (시작 차선, 변경 방향) 조합의 차선 이동 목록."""
        starts = self._choices('lane_side', settings, self.SIDES)
        changes = self._choices('lane_change_side', settings, self.CHANGE_SIDES)
        out = []
        for start in starts:
            for change in changes:
                sides = self._sides(start, change)
                if sides not in out:
                    out.append(sides)
        return out

    @classmethod
    def _sides(cls, lane, change):
        """PATROL 차선에서 도착 차선까지 옆으로 옮기는 순서.

        시작 차선이 `1칸 우측`이면 먼저 우측으로 한 칸 간 뒤 변경 방향으로 한 칸
        더 간다. 되돌아오는 이동(`('right', 'left')`)도 그대로 표현된다 — 그때
        도착 차선이 PATROL 차선이다.
        """
        side = cls.SIDES.get(lane or 'SAME')
        steps = [] if side is None else [side]
        steps.append(cls.CHANGE_SIDES[change or 'RIGHT'])
        return tuple(steps)

    def _choices(self, key, settings, table):
        setting = ((settings or {}).get(key)
                   or fac.default_setting(key, self.FACTOR_DEFAULTS))
        if setting.get('mode') == fac.MODE_FIXED:
            return [setting.get('value')]
        return list(setting.get('choices') or list(table))

    def _max_length(self, settings):
        """이 설정이 만들 수 있는 **가장 긴** run 의 경로 길이 [m]."""
        return self._length(self._high('gap_m', settings),
                            self._high('change_at_m', settings),
                            self._high('suspect_kmh', settings))

    @staticmethod
    def _high(key, settings):
        """그 요소가 뽑을 수 있는 가장 큰 값. 범위의 최댓값이다."""
        setting = (settings or {}).get(key) or fac.default_setting(key)
        if setting.get('mode') == fac.MODE_FIXED:
            return float(setting['value'])
        rng = setting.get('range') or fac.spec(key)['default']
        return float(max(rng))

    @classmethod
    def _length(cls, gap, change_at, kmh):
        """경로 길이 [m] — 네 조각의 합.

        **추적 간격의 두 배 아래로는 내려가지 않는다.** 실행기는 SUSPECT 를
        `min(간격, 경로 길이 / 2)` 지점에 놓으므로(`runtime/runner.py`), 경로가
        간격의 두 배보다 짧으면 SUSPECT 가 계획보다 앞에서 출발해 차선 변경
        시점이 통째로 어긋난다.
        """
        gap = float(gap)
        return max(gap + float(change_at) + cls.change_m(kmh) + cls.exit_m(kmh),
                   2.0 * gap)

    @classmethod
    def exit_m(cls, kmh):
        """차선을 바꾸고 나서 더 달리는 거리 [m] — 정지 거리에 여유를 더한 값."""
        speed = float(kmh) / 3.6
        return max(cls.EXIT_MIN_M,
                   speed * speed / (2.0 * PathManager.DECEL_LIMIT)
                   + cls.EXIT_MARGIN_M)

    @classmethod
    def change_m(cls, kmh):
        """전이 거리 [m] — 목표 속도로 `CHANGE_SEC` 동안 간 거리."""
        return lane_change_length(kmh)

    def drive_key(self, picked):
        # 주행 거리 요소를 안 쓰므로 지금은 아무도 부르지 않는다. 그래도 맞게
        # 둔다 — 물려받은 것은 `drive_m` 을 보므로, 나중에 미리보기가 이 유형의
        # 경로를 캐시하면 길이가 다른 run 이 같은 열쇠로 묶인다.
        location = picked.get('location') or {}
        return (location.get('id') or location.get('link'),
                round(self._needed(picked), 1),
                picked.get('lane_side'), picked.get('lane_change_side'))

    def _needed(self, picked):
        return self._length(
            picked.get('gap_m') or cfgmod.DEFAULTS['patrol']['gap_m'],
            picked.get('change_at_m') or 0.0,
            picked.get('suspect_kmh')
            or cfgmod.DEFAULTS['suspect']['max_velocity_kmh'])

    def build(self, graph, picked, catalog=None, rng=None):
        candidate = picked['location']
        lane = picked.get('lane_side') or 'SAME'
        change = picked.get('lane_change_side') or 'RIGHT'
        gap = float(picked.get('gap_m') or cfgmod.DEFAULTS['patrol']['gap_m'])
        change_at = float(picked.get('change_at_m') or 0.0)
        kmh = float(picked.get('suspect_kmh')
                    or cfgmod.DEFAULTS['suspect']['max_velocity_kmh'])
        change_m = self.change_m(kmh)

        # PATROL 경로 — 필요한 만큼만 남긴다. 후보는 그보다 길 수 있다
        # (카탈로그는 가장 긴 run 기준으로 골랐다).
        full = graph.route_between(candidate['start'], candidate['goal'])
        need = self._length(gap, change_at, kmh)
        start, goal = shapes.trim_route(full['points'], need)
        route = (full if goal == full['points'][-1]
                 else graph.route_between(start, goal))

        # SUSPECT 가 출발하는 차선 -> 바꿔 갈 차선
        side = self.SIDES.get(lane)
        from_route = route if side is None else graph.parallel_route(route, side)
        to_route = graph.parallel_route(from_route, self.CHANGE_SIDES[change])
        # SUSPECT 는 자기 경로에서 추적 간격만큼 앞에 선다. 거기서 진입 직선을
        # 달린 지점이 차선 변경 시작이다 — **출발점이 아니라 경로 기준**이라
        # 기록의 `change_start_s` 와 `gt.csv` 의 호길이가 같은 축이 된다.
        suspect = graph.lane_change_route(
            from_route, to_route, gap + change_at, change_m)

        separation = shapes.lane_separation(from_route['points'],
                                            to_route['points'])
        target_rel = (self.LANE_REL.get(lane, 0)
                      + self.CHANGE_REL.get(change, 0))
        npcs, npc_info = self._traffic(graph, picked, route, suspect, rng)
        return {
            'config': self._common_config(picked),
            'route': route,
            'suspect_route': suspect,
            'zones': self._zones(picked, route),
            'npcs': npcs,
            'intent': {
                'npcs': npc_info,
                'kind': self.KEY,
                # PATROL 기준 시작 차선과 어느 쪽으로 바꾸는가
                'lane_side': lane,
                'lane_change_side': change,
                # 도착 차선 (PATROL 기준 · 좌측 양수). 0 이면 PATROL 차선이다
                'target_lane_rel': target_rel,
                'into_patrol_lane': target_rel == 0,
                'change_at_m': round(change_at, 1),
                # SUSPECT **경로** 기준 시작 호길이. 출발 지점이 `gap` 이다
                'change_start_s': round(gap + change_at, 1),
                'change_length_m': round(change_m, 1),
                'lane_link': to_route['link_path'][0],
                'lane_gap_m': [round(v, 2) for v in separation],
                # **부호 있는 실측값** — 시작 차선 기준 도착 차선의 횡편차다.
                # 라벨과 어긋나면 `parallel_route` 가 이미 거절한다.
                'lane_offset_m': to_route.get('lane_offset_m'),
                **_place_info(candidate),
                'length_m': round(route['length'], 1),
                'suspect_length_m': round(suspect['length'], 1),
                # 달릴 구간이 얼마나 곧았는가 (후보를 고른 잣대)
                'bend_max_deg': candidate.get('bend_max_deg'),
            },
        }
