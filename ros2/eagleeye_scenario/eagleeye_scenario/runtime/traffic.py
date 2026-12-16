# -*- coding: utf-8 -*-
"""대량 수집의 **주변 트래픽** — run 하나에 NPC 를 몇 대, 어디에 놓는가.

수동 실행은 사람이 지도를 눌러 NPC 를 놓는다 (`runtime/app.py:add_npc`). 배치는
사람이 없으므로 여기서 자리를 정한다. 정하는 것은 세 가지다.

    자리    SUSPECT · PATROL 의 앞 · 뒤 · 옆. 아래 `SLOTS` 가 목록이다
    경로    밟을 링크 목록. run 이 끝날 때까지 달릴 만큼 길게 (`shapes.corridor_links`)
    속도    기준 속도 언저리. 자리마다 위아래로 갈린다. 기준은 `npc_speed_kmh`
            요소이고, 비어 있으면 그 run 의 SUSPECT 목표 속도다
    겉모습  차종과 색. `npc_variety` 가 섞기면 NPC 마다 뽑는다

## 왜 경로와 속도를 우리가 정하는가

`SetVehicleDestination` 만 쓰면 시뮬레이터가 경로를 짜므로 **어디로 갈지 모르고**,
내장 AI 는 링크 제한속도 가까이 몬다 (2026-09-24 실측 — 48~60 km/h). 그러면 run 중간에
NPC 가 목적지에 닿아 정차하거나 사라진다 — 주변 트래픽이 도중에 없어진 run 은
"트래픽 있음" 이라고 적힌 채로 절반만 그렇다.

그래서 코리도를 **run 경로 길이의 `CORRIDOR_FACTOR` 배 + 여유**로 잡는다. 배수를
두는 까닭은 속도 지정이 **걸리지 않을 수 있기** 때문이다. 이것은 상한이라
(`sim/world.py:set_speed_limit`) 그 도로의 AI 속도보다 높게 걸면 아무 일도
일어나지 않는다. 그러면 NPC 가 60 km/h 까지 달리는데, SUSPECT 목표가 25 km/h 면
같은 시간에 2배를 간다. 배수가 그 경우를 덮는다.

## SUSPECT 와 PATROL **사이 같은 차선**에는 놓지 않는다

사용자 결정 2026-09-19. 그 자리에 차가 들어가면 —

  · PATROL 의 ACC 가 **그 NPC 를 따라간다.** `gap_m` 추종이 깨지고 `rel_x` 가
    설정한 값과 무관해진다 (`runtime/patrol.py` 는 SUSPECT 만 추종 대상에서 뺀다)
  · 카메라에 SUSPECT 가 가린다. `target_measurements` 가 비는 run 이 된다

옆 차선은 그렇지 않으므로 사이에도 놓는다 (`*_MID`). 가림 상황 자체를 데이터로
모을 일이 생기면 슬롯을 늘리면 된다 — 화면은 `npc_count` 하나만 보므로 여기만
고치면 된다.
"""
from __future__ import annotations

from ..mgeo import shapes
from ..mgeo.graph import (MGeoError, cumulative_length, heading_at,
                          project_on_path)
from . import config as cfgmod

# 한 run 에 놓을 수 있는 최대 대수. `SLOTS` 길이와 같다 — 자리 하나에 한 대다.
# 같은 자리에 겹쳐 놓으면 스폰이 막혀 조용히 안 만들어진다 (`sim/world.py`).
MAX_NPCS = 14

# 코리도 길이 = run 경로 × 이 배수 + 여유 [m]. 머리말의 근거.
CORRIDOR_FACTOR = 2.0
CORRIDOR_MARGIN_M = 150.0

# **이만큼도 못 잇는 자리에는 놓지 않는다.** 코리도가 run 보다 짧으면 그 NPC 는
# 주행 중에 도착해 사라지고, 그것이 바로 막아야 할 일이다.
#
# 요청(위 두 값)보다 눅게 잡는다 — 넉넉히 요청하되 받아들이는 문턱은 "run 을
# 덮는가" 다. 1.3배는 속도 지정이 먹었을 때의 속도 배수 상한(1.2)에 여유를
# 더한 값이다 (`SPEED_SCALE`).
#
# 실측 2026-09-19 (KIAPI 274 링크) — 800 m 를 채우는 링크는 192개다. 나머지는
# 막다른 링크이거나 그 앞이다 (`A219AR140049` 는 7.5 m 짜리에 다음 링크가 없다).
# 관문이 없던 판에서 30 run · NPC 212대 중 29대가 경로보다 짧은 코리도를 받았고
# 3대는 사실상 0 m 였다.
MIN_CORRIDOR_FACTOR = 1.3
MIN_CORRIDOR_MARGIN_M = 50.0

# ── 스폰 지점 사이 최소 거리 [m] ───────────────────────────
#
# **같은 차선과 옆 차선을 따로 잰다.** 하나로 두면 어느 쪽이든 틀린다 —
# 차선 폭이 3.5 m 라(KIAPI 274개 전부) 같은 차선 기준을 옆 차선에 쓰면 나란히
# 달리는 자리가 전부 버려지고, 옆 차선 기준을 같은 차선에 쓰면 앞뒤로 3 m 붙은
# 차가 생긴다. 실측 2026-09-19 — 7 m 하나로 재던 판에서 `RIGHT_SUS`·`LEFT_SUS`·
# `*_PAT`·`*_MID` 가 **매번 `too_close` 로 빠졌다.**
#
# 옆 차선 값이 `NpcTraffic.CLEAR_RADIUS`(6 m)보다 커야 한다. 스폰이 그 반경
# 안의 NPC 를 치우므로, 그보다 가까우면 **나중에 놓는 차가 먼저 놓은 차를
# 지운다.**
MIN_SAME_LANE_M = 12.0
MIN_CROSS_LANE_M = 7.0

# 옆 차선 자리의 종방향 어긋남 [m] — **0 이 되지 않게 최솟값을 둔다.**
#
# 딱 나란히 놓으면 차선 폭(3.5 m)만 떨어져 위의 옆 차선 기준에 걸린다. 범위를
# 두는 것은 흔들기도 겸한다 — 100 run 이 전부 같은 구도면 흔드는 뜻이 없다.
SIDE_OFFSET_M = (8.0, 16.0)

# 속도 배수. 자리마다 SUSPECT 목표 속도의 몇 배로 두는가.
#
#   앞      느리면 SUSPECT 가 따라잡아 들이받는다. 같거나 빠르게
#   뒤      빠르면 PATROL 을 밀고 추월한다. 같거나 느리게
#   옆      자유롭게. 추월당하고 추월하는 것이 실제 트래픽이다
SPEED_SCALE = {
    'ahead': (1.00, 1.20),
    'behind': (0.80, 1.00),
    'side': (0.80, 1.20),
}
# 속도 하한 [km/h]. 배수를 곱해 이보다 낮아지면 트래픽이 아니라 장애물이다.
MIN_SPEED_KMH = 15.0

# ── 겉모습 ────────────────────────────────────────────────
#
# `npc_variety` 가 `MIXED` 면 차종과 색을 NPC 마다 뽑는다. 100 run 이 전부 같은
# 파란 세단이면 주변 트래픽이 아니라 같은 차의 복제이고, 카메라로 모으는
# 데이터에서 그 차이는 작지 않다.
#
# **뽑기는 자리·속도와 같은 난수원을 쓴다** (`factors.run_random`). 그래야 시드
# 하나로 run 이 통째로 재현된다.
VARIETY_MIXED = 'MIXED'
VARIETY_UNIFORM = 'UNIFORM'

# 뽑기에 쓸 색. 빨강은 SUSPECT 와 같은 색이라 빠진다 (`config.NPC_COLORS` 의 `mix`).
MIX_COLORS = tuple(k for k, v in cfgmod.NPC_COLORS.items() if v.get('mix'))
MIX_MODELS = tuple(cfgmod.NPC_MODELS)

# ── 자리 목록 ──────────────────────────────────────────────
#
# 순서가 곧 **우선순위**다. `npc_count` 가 3이면 앞에서 3개를 쓴다 — 대수를
# 조금만 걸었을 때 가장 트래픽답게 보이는 자리부터 채운다.
#
#   anchor  어디를 기준으로 재는가
#             suspect  SUSPECT 가 서는 자리 (그 차의 경로 위)
#             patrol   PATROL 이 서는 자리 (= 기준 경로 시작점)
#             middle   둘 사이 한가운데
#   side    None 이면 기준 차와 **같은 차선**, 'left'·'right' 면 그쪽 옆 차선
#   offset  기준에서 앞뒤로 [m]. 양수가 앞이다
SLOTS = (
    {'name': 'AHEAD_1', 'anchor': 'suspect', 'side': None, 'offset': 35.0},
    {'name': 'RIGHT_SUS', 'anchor': 'suspect', 'side': 'right', 'offset': 0.0},
    {'name': 'BEHIND_1', 'anchor': 'patrol', 'side': None, 'offset': -30.0},
    {'name': 'LEFT_SUS', 'anchor': 'suspect', 'side': 'left', 'offset': 0.0},
    {'name': 'RIGHT_MID', 'anchor': 'middle', 'side': 'right', 'offset': 0.0},
    {'name': 'AHEAD_2', 'anchor': 'suspect', 'side': None, 'offset': 85.0},
    {'name': 'LEFT_MID', 'anchor': 'middle', 'side': 'left', 'offset': 0.0},
    {'name': 'RIGHT_PAT', 'anchor': 'patrol', 'side': 'right', 'offset': 0.0},
    {'name': 'BEHIND_2', 'anchor': 'patrol', 'side': None, 'offset': -75.0},
    {'name': 'LEFT_PAT', 'anchor': 'patrol', 'side': 'left', 'offset': 0.0},
    {'name': 'RIGHT_AHEAD', 'anchor': 'suspect', 'side': 'right', 'offset': 50.0},
    {'name': 'LEFT_AHEAD', 'anchor': 'suspect', 'side': 'left', 'offset': 50.0},
    # **맨 뒤는 같은 차선이다.** 옆 차선이 없는 도로에서는 `*_SUS`·`*_PAT`·
    # `*_MID` 가 통째로 빠지므로(실측 — 직선 주행 50 run 에서 `no_lane` 208회),
    # 대수를 걸어도 절반이 안 선다. 줄지어 가는 차는 옆 차선이 없어도 놓인다.
    {'name': 'AHEAD_3', 'anchor': 'suspect', 'side': None, 'offset': 140.0},
    {'name': 'BEHIND_3', 'anchor': 'patrol', 'side': None, 'offset': -125.0},
)
assert len(SLOTS) == MAX_NPCS

# 자리를 못 잡은 까닭. 화면과 기록이 그대로 쓴다.
SKIP_NO_LANE = 'no_lane'            # 그쪽에 옆 차선이 없다
SKIP_OFF_ROUTE = 'off_route'        # 경로 밖이거나 끝에 너무 가깝다
SKIP_TOO_CLOSE = 'too_close'        # 다른 차와 겹친다
SKIP_NO_ROAD = 'no_road'            # 이어 붙일 길이 없다
SKIP_SHORT_ROAD = 'short_road'      # 길이 run 보다 먼저 끝난다
SKIP_LABELS = {
    SKIP_NO_LANE: '옆 차선이 없다',
    SKIP_OFF_ROUTE: '경로 밖이다',
    SKIP_TOO_CLOSE: '다른 차와 겹친다',
    SKIP_NO_ROAD: '이어 붙일 길이 없다',
    SKIP_SHORT_ROAD: '길이 run 보다 먼저 끝난다',
}


def plan(graph, route, suspect_route, gap_m, count, rng, target_kmh,
         variety=VARIETY_MIXED, npc_kmh=None):
    """run 하나의 주변 트래픽 — (NPC 스펙 목록, 자리별 결과).

    `count` 가 0이면 빈 목록이다 — 지금까지의 배치와 같은 run 이 된다.

    돌려주는 스펙은 `config.normalize_npc` 가 받는 모양이고, 그대로
    `app.set_npcs` 로 들어간다. 두 번째 값은 의도 기록용이다 — 몇 대를 걸었고
    실제로 몇 대가 섰는지, 못 선 것은 왜인지가 `meta.json` 에 남아야 한다.
    **요청과 실제를 나란히 남기는 것은 주행 거리와 같은 이유다**
    (`runtime/kinds.py:_drive_info`).

    `npc_kmh` 는 트래픽의 **기준** 속도다. 없으면 `target_kmh`(SUSPECT 목표)를
    쓴다 — 지금까지의 배치가 그랬다. 자리별 배수(`SPEED_SCALE`)는 어느 쪽이든
    그대로 곱한다. 배수까지 없애면 앞차가 SUSPECT 보다 느려질 수 있고, 그러면
    따라잡아 들이받는다.
    """
    want = max(0, min(int(count or 0), MAX_NPCS))
    if want <= 0:
        return [], {'requested': 0, 'placed': 0, 'slots': [], 'skipped': []}

    base_pts = route['points']
    base_cum = cumulative_length(base_pts)
    sus_route = suspect_route or route
    sus_pts = sus_route['points']
    sus_cum = cumulative_length(sus_pts)
    # SUSPECT 가 실제로 서는 자리. **실행기와 같은 식을 쓴다** — 다르면 계획한
    # 간격과 실제 간격이 어긋나 앞차를 너무 가까이 놓게 된다
    # (`runtime/runner.py` 의 `sus_index`).
    sus_s = min(float(gap_m), sus_cum[-1] * 0.5)

    anchors = {
        'patrol': (base_pts, base_cum, route, 0.0),
        'suspect': (sus_pts, sus_cum, sus_route, sus_s),
        'middle': (base_pts, base_cum, route, sus_s * 0.5),
    }
    # 이미 자리를 잡은 차들 — (링크, 좌표). **링크가 있어야** 같은 차선인지
    # 옆 차선인지 갈린다 (`MIN_SAME_LANE_M` 머리말).
    sus_index = _index_at(sus_cum, sus_s)
    taken = [
        (_link_at(route, 0), list(base_pts[0])),
        (_link_at(sus_route, sus_index), list(sus_pts[sus_index])),
    ]

    corridor_m = float(route['length']) * CORRIDOR_FACTOR + CORRIDOR_MARGIN_M
    need_m = float(route['length']) * MIN_CORRIDOR_FACTOR + MIN_CORRIDOR_MARGIN_M
    # `or` 로 고르지 않는다 — 0 은 올 수 없는 값이지만, 그렇게 쓰면 나중에
    # 하한이 내려갔을 때 "0 을 걸었다" 가 조용히 "안 걸었다" 가 된다.
    base = target_kmh if npc_kmh is None else npc_kmh
    speed_base = max(MIN_SPEED_KMH, float(base or 0.0))

    specs, slots, skipped = [], [], []
    for slot in SLOTS:
        if len(specs) >= want:
            break
        try:
            spec = _place(graph, slot, anchors, taken, corridor_m, need_m,
                          speed_base, rng, variety)
        except MGeoError as exc:
            skipped.append({'slot': slot['name'], 'why': SKIP_NO_ROAD,
                            'detail': str(exc)})
            continue
        if isinstance(spec, str):               # 자리를 못 잡은 까닭
            skipped.append({'slot': slot['name'], 'why': spec})
            continue
        specs.append(spec)
        slots.append({'slot': slot['name'], 'link': spec['link'],
                      'speed_kmh': spec['speed_kmh'],
                      'corridor_m': spec.pop('_corridor_m'),
                      'start': spec['start'],
                      # 무엇을 놓기로 했는가. 실제로 띄운 차종은 스폰이 정한다
                      # (`runtime/npc.py` — 거부되면 기본 차종으로 되받는다).
                      'model': spec.get('model'), 'color': spec.get('color')})
        taken.append((spec['link'], list(spec['start'])))

    return specs, {
        'requested': want,
        'placed': len(specs),
        # 기준 속도와 그것이 어디서 왔는지를 남긴다. 자리별 속도만 적으면 같은
        # 40 km/h 라도 사람이 건 것인지 SUSPECT 목표를 따라간 것인지 모른다 —
        # `suspect_kmh` 를 흔든 배치에서 둘은 전혀 다른 run 이다.
        'speed_base_kmh': round(speed_base, 1),
        'speed_base_from': 'NPC_SPEED' if npc_kmh is not None else 'SUSPECT',
        'slots': slots,
        # 못 잡은 자리도 남긴다. "5대를 걸었는데 왜 3대인가" 를 기록만 보고
        # 알 수 있어야 한다 — 맵에 옆 차선이 없는 구간이 흔하다.
        'skipped': skipped,
    }


def _place(graph, slot, anchors, taken, corridor_m, need_m, speed_base, rng,
           variety=VARIETY_MIXED):
    """자리 하나. 놓지 못하면 까닭 문자열을 돌려준다."""
    points, cum, route, anchor_s = anchors[slot['anchor']]
    offset = float(slot['offset'])
    if slot['side'] is not None:
        # 앞뒤 어느 쪽으로 어긋날지도 뽑는다. 한쪽으로만 밀면 옆 차선 차가
        # 늘 뒤처져 보인다.
        offset += rng.choice((-1.0, 1.0)) * rng.uniform(*SIDE_OFFSET_M)

    spot = _at(graph, route, points, cum, anchor_s + offset)
    if spot is None:
        return SKIP_OFF_ROUTE

    if slot['side'] is not None:
        other = graph.lane_neighbour(spot['link'], slot['side'])
        if other is None:
            return SKIP_NO_LANE
        spot = _onto_link(graph, other, spot['point'])

    for link, xy in taken:
        limit = (MIN_SAME_LANE_M if link == spot['link'] else MIN_CROSS_LANE_M)
        if _dist(xy, spot['point']) < limit:
            return SKIP_TOO_CLOSE

    corridor = shapes.corridor_links(graph, spot['link'], corridor_m, spot['s'])
    if corridor['length'] < need_m:
        # 길이 run 보다 먼저 끝난다. 여기 놓으면 주행 중에 도착해 사라진다.
        return SKIP_SHORT_ROAD
    lo, hi = SPEED_SCALE[_speed_kind(slot)]
    speed = max(MIN_SPEED_KMH, speed_base * rng.uniform(lo, hi))
    looks = _looks(variety, rng)
    return {
        'kind': 'DRIVING',
        'start': [round(v, 2) for v in spot['point']],
        'heading': round(spot['heading'], 2),
        'link': spot['link'],
        'goal': [round(v, 2) for v in corridor['goal']],
        'route_links': corridor['links'],
        'speed_kmh': round(speed, 1),
        # **사라지게 둔다.** 도착은 애초에 일어나지 않아야 하는 일이고
        # (코리도를 그만큼 길게 잡는다), 그래도 닿았을 때 그 자리에 세워 두면
        # 차로를 막은 고장차가 되어 남은 run 을 망친다. 사라지는 것은 기록에
        # `NPC_ARRIVED` 로 남으므로 사후에 그 run 을 가려낼 수 있다.
        'on_arrival': 'DESTROY',
        'slot': slot['name'],
        'model': looks['model'],
        'color': looks['color'],
        '_corridor_m': corridor['length'],
    }


def _looks(variety, rng):
    """이 NPC 의 차종과 색. 통일이면 **비워 둔다.**

    비워 두는 것이 곧 기본값이다 (`config.NPC_DEFAULTS` 의 겉모습 절) — 여기서
    기본 이름을 박아 넣으면 지금까지 돌린 배치와 설정 파일이 달라 보인다.
    """
    if variety != VARIETY_MIXED:
        return {'model': None, 'color': None}
    return {'model': rng.choice(MIX_MODELS), 'color': rng.choice(MIX_COLORS)}


def _speed_kind(slot):
    if slot['side'] is not None:
        return 'side'
    return 'ahead' if slot['offset'] >= 0.0 else 'behind'


def _at(graph, route, points, cum, s):
    """경로 호길이 `s` 의 자리 — {link, s, point, heading}. 못 잡으면 None.

    **`s` 가 음수면 길을 거슬러 올라간다** (`shapes.step_back`). PATROL 뒤는
    경로 밖이라 경로점만으로는 좌표가 나오지 않는다.
    """
    if s < 0.0:
        first = (route.get('link_path') or [None])[0]
        if first is None:
            return None
        start_s = _link_s(graph, first, points[0])
        back = shapes.step_back(graph, first, start_s, -s)
        # 요청한 만큼 물러서지 못했으면 PATROL 바로 뒤에 놓게 된다. 그 자리는
        # 겹침 검사가 어차피 막지만, 왜 막혔는지가 흐려지므로 여기서 끊는다.
        if back['distance'] < -s * 0.5:
            return None
        return {'link': back['link'], 's': back['s'],
                'point': back['point'], 'heading': back['heading']}

    if s > cum[-1]:
        # **경로 끝을 넘어가도 된다.** 거기가 SUSPECT 가 서는 곳일 뿐, 도로는
        # 이어진다 — 앞차는 원래 그보다 앞에 있다 (`shapes.step_ahead`).
        last = _link_at(route, len(points) - 1)
        if last is None:
            return None
        end_s = _link_s(graph, last, points[-1])
        ahead = shapes.step_ahead(graph, last, end_s, s - cum[-1])
        if ahead['distance'] < (s - cum[-1]) * 0.5:
            return None
        return {'link': ahead['link'], 's': ahead['s'],
                'point': ahead['point'], 'heading': ahead['heading']}

    index = _index_at(cum, s)
    point = [float(points[index][0]), float(points[index][1])]
    link = _link_at(route, index)
    if link is None or link not in graph.links:
        return None
    return {'link': link, 's': _link_s(graph, link, point), 'point': point,
            'heading': heading_at(points, index)}


def _link_at(route, index):
    """경로점 번호의 링크 id. 점마다 링크가 붙어 있다 (`graph.route_between`)."""
    labels = route.get('link_of_point')
    if labels and 0 <= index < len(labels):
        return labels[index]
    path = route.get('link_path') or [None]
    return path[0] if index <= 0 else path[-1]


def _onto_link(graph, link_idx, xy):
    """좌표를 링크 위로 투영한다 — 옆 차선 자리를 잡는 방법이다."""
    pts = graph.links[link_idx]['points']
    hit = project_on_path(pts, xy)
    return {'link': link_idx, 's': hit['s'],
            'point': [float(hit['position'][0]), float(hit['position'][1])],
            'heading': hit['heading']}


def _link_s(graph, link_idx, xy):
    return project_on_path(graph.links[link_idx]['points'], xy)['s']


def _index_at(cum, target):
    target = max(0.0, min(cum[-1], float(target)))
    lo, hi = 0, len(cum) - 1
    while lo < hi:
        mid = (lo + hi) // 2
        if cum[mid] < target:
            lo = mid + 1
        else:
            hi = mid
    return lo


def _dist(a, b):
    return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5
