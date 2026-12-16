#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""NPC 교통 도우미 — 회피(lattice)를 실제 시뮬레이터에서 확인할 때 쓴다.

    cd ros2/eagleeye_scenario
    python test/probe_npc.py --list                 # 지금 떠 있는 액터
    python test/probe_npc.py --spawn 3              # 경로 앞쪽에 NPC 3대
    python test/probe_npc.py --spawn 1 --stopped    # 고장차(AI 끔) 한 대
    python test/probe_npc.py --clean                # 우리가 만든 것 정리
    python test/probe_npc.py --models               # 표의 차종이 뜨는지 확인
    python test/probe_npc.py --spawn 1 --model 2017_Kia_Sorento --color BLACK
    python test/probe_npc.py --cruise               # 속도 지정이 먹는지 · 단위는 무엇인지
    python test/probe_npc.py --route                # 경로 지정이 먹는지 (갈림길로 가린다)

**실측으로 알아낸 것** (2026-09-15)

  · `GetAllActorsState` 는 NPC 도 돌려준다. `actor_info.object_type` 도 맞게 온다
  · `SetAI(enable=true)` 는 Ego 에는 거부되지만 **NPC 에는 먹는다.** 켜면 링크
    제한속도 가까이 몬다 (2026-09-24 실측 — 47.9 · 60.0 km/h)
  · `SetVehicleDynamicsSpeedLimit.speed_limit` 의 **단위는 m/s 다** (2026-09-24).
    km/h 를 그대로 보내면 3.6배가 되어 아무 제한도 걸리지 않는다
  · `SetVehicleEgoCruise` 는 수락되고도 아무 일도 하지 않는다 (2026-09-24)
  · `SetVehicleRoute` 는 **2026-09-25 까지 한 번도 나간 적이 없다.** 링크를
    문자열 목록으로 보내 직렬화에서 깨졌고 `soft` 가 예외를 삼켰다. 모양은
    고쳤다 (`sim/world.py:route_request`) — 실제로 먹는지는 `--route` 로 본다
  · 스폰 id 는 `client_key` 를 같이 보낼 때만 지켜진다. 빼면 시뮬레이터가 매긴다
  · 스폰 지점이 막혀 있으면 SpawnVehicle 이 **성공을 돌려주고도 차를 안 만든다**

기본 위치는 KIAPI 첫 링크를 따라 일정 간격 앞이다. 관리 페이지에서 그린 경로와
겹치게 하려면 `--from` 으로 링크를 직접 고른다.
"""
from __future__ import annotations

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo.graph import (LinkGraph, MGeoError,  # noqa: E402
                                          cumulative_length, heading_at)
from eagleeye_scenario.runtime import config as cfgmod            # noqa: E402
from eagleeye_scenario.sim import world as W                      # noqa: E402
from eagleeye_scenario.sim.client import (ACTOR, SimClient, SimError,  # noqa: E402
                                          link_of, speed_kmh, type_of, xy_of)

MODEL = '2021_Hyundai_G80'        # surround_vehicle. GV70 계열은 ego 전용이라 거부된다
KIND = {0: '사람', 1: '차량', 2: '장애물'}


def road_points(map_name, link_idx, distances):
    """링크를 따라 주어진 호길이들의 (위치, 방위)."""
    graph = LinkGraph(map_name)
    idx = link_idx or sorted(graph.links)[0]
    if idx not in graph.links:
        raise MGeoError('링크 %s 를 모른다' % idx)
    pts = [list(p) for p in graph.links[idx]['points']]
    cum = cumulative_length(pts)
    out = []
    for d in distances:
        i = next((k for k, s in enumerate(cum) if s >= d), len(pts) - 1)
        out.append(([pts[i][0], pts[i][1], 0.0], heading_at(pts, i)))
    return idx, out


def check_models(sim, map_name, link_idx):
    """표의 차종을 하나씩 NPC 로 띄워 본다 — `config.NPC_MODELS` 검증용.

    `GetAvailableObject` 가 이 빌드에서 빈 목록을 돌려주므로(`sim/client.py`
    머리말) **띄워 보는 것이 유일한 확인 방법**이다. 걸리는 것 두 가지를 가른다.

        DATA_DOES_NOT_EXIST     그런 이름의 모델이 없다
        NOT_FOUND_OPTION_NAME   ego 전용이라 surround_vehicle 로는 못 띄운다

    **성공을 돌려주고도 차가 안 생길 수 있다** (스폰 지점이 막힌 경우). 그래서
    응답이 아니라 액터 목록으로 판정한다.
    """
    names = list(cfgmod.NPC_MODELS)
    distances = [60.0 + 30.0 * i for i in range(len(names))]
    idx, places = road_points(map_name, link_idx or None, distances)
    print('링크 %s 위에서 차종 %d 개를 확인한다\n' % (idx, len(names)))
    W.resume(sim)

    results = []
    for name, (pos, heading) in zip(names, places):
        vid = 'npc_probe'
        sim.soft(ACTOR + 'DestroyActor', sim.actor(vid))
        time.sleep(0.5)
        why = ''
        try:
            W.spawn_npc(sim, vid, pos, heading, model=name)
        except SimError as exc:
            results.append((name, False, str(exc)[:60]))
            continue
        time.sleep(1.5)
        ok = vid in sim.states()
        if not ok:
            why = '응답은 성공인데 차가 없다 (스폰 지점이 막혔을 수 있다)'
        results.append((name, ok, why))
        sim.soft(ACTOR + 'DestroyActor', sim.actor(vid))
        time.sleep(0.5)

    print('%-22s %-6s %s' % ('차종', '결과', '비고'))
    for name, ok, why in results:
        listed = cfgmod.NPC_MODELS[name].get('verified')
        note = why or ('' if listed else '표의 verified 를 True 로 올릴 것')
        print('%-22s %-6s %s' % (name, '뜬다' if ok else '거부', note))
    bad = [n for n, ok, _ in results if not ok]
    if bad:
        print('\n거부된 차종은 `runtime/config.py:NPC_MODELS` 에서 뺄 것 — %s'
              % ', '.join(bad))
    return 0


# 걸어 볼 속도들. **첫 값이 낮아야 단위가 갈린다** — 링크 제한이 60 km/h 인
# 도로에서 20 을 걸면 m/s 환산은 72 라 제한에 눌려 기준과 같아지고, 그러면 "m/s
# 다" 와 "안 먹는다" 를 구분할 수 없다. 5 는 km/h 면 5, m/s 면 18 이라 기준과도
# 서로와도 멀다. 나머지 둘은 낮은 값 하나가 우연히 맞은 것이 아님을 본다.
CRUISE_VALUES = (5.0, 20.0, 35.0)


def _verdict(value, cruise, base):
    """순항 속도가 무엇을 말하는가 — 건 값 · m/s 환산 · 기준 중 가장 가까운 것.

    **겹치면 겹친다고 적는다.** 가까운 것 하나만 고르면, m/s 환산이 링크 제한에
    눌려 기준과 같아진 경우를 "m/s 다" 로 단정하게 된다 — 그 시행은 둘을 가르지
    못한 것이고, 그렇게 적어야 낮은 값 시행을 보고 판단한다.
    """
    def slack(want):
        return max(4.0, abs(want) * 0.15)

    cands = [('먹는다 · 단위 km/h', value), ('먹는다 · 단위 m/s', value * 3.6)]
    if base is not None:
        cands.append(('안 먹는다 (기준과 같다)', base))
    name, want = min(cands, key=lambda c: abs(cruise - c[1]))
    if abs(cruise - want) > slack(want):
        return '건 값과도 기준과도 다르다 — 길이 모자랐는지 볼 것'
    also = [n for n, w in cands if n != name and abs(cruise - w) <= slack(w)]
    return name + (' — %s 와 구분 안 됨' % also[0] if also else '')


def _apply_limit(sim, vid, kmh):
    """지금 쓰는 RPC. 차량 동역학의 속도 리미터다."""
    return sim.soft(ACTOR + 'SetVehicleDynamicsSpeedLimit', {
        'actor_info': sim.actor(vid), 'speed_limiter': True,
        'speed_limit': float(kmh), 'reset': False}) is not None


def _apply_cruise(sim, vid, kmh):
    """내장 AI 의 순항 속도. `EGO_CRUISE_TYPE_LINK` 가 기본이라 놔두면 링크
    제한속도로 몬다 — 그것이 실측에서 보이는 60.0 km/h 의 정체로 보인다."""
    return sim.soft(ACTOR + 'SetVehicleEgoCruise', {
        'actor_info': sim.actor(vid), 'cruise_on': True,
        'cruise_type': 'EGO_CRUISE_TYPE_CONSTANT',
        'constant_velocity': float(kmh)}) is not None


def _plateau(sim, vid, seconds, hz=5.0):
    """(최고, 순항) [km/h]. 순항은 **마지막 1/3 의 중앙값**이다.

    최고만 보면 가속 중에 스친 값이 잡히고, 평균을 내면 0 에서 올라오는 구간이
    섞여 건 값보다 늘 낮게 나온다.
    """
    samples = []
    n = max(6, int(seconds * hz))
    for _ in range(n):
        state = sim.states().get(vid)
        samples.append(speed_kmh(state) if state else 0.0)
        time.sleep(1.0 / hz)
    tail = sorted(samples[-max(3, n // 3):])
    return max(samples), tail[len(tail) // 2]


def check_cruise(sim, map_name, link_idx, seconds):
    """속도 지정이 먹는지, 먹는다면 단위가 무엇인지 — 한 번에 가린다.

    **매 시행마다 같은 자리에 다시 띄운다.** 한 대를 계속 굴리면 시행이 갈수록
    링크 끝에 가까워져, 뒤 시행의 낮은 속도가 속도 지정 때문인지 길이 끝나서인지
    알 수 없다.

    읽는 법 — `걸지 않음` 이 기준이다.

        순항 ≈ 건 값          그 RPC 가 먹고 단위는 km/h 다
        순항 ≈ 건 값 × 3.6    단위가 m/s 다 (링크 제한에 눌리면 기준과 같아진다)
        순항 ≈ 기준           그 RPC 는 이 빌드에서 아무 일도 하지 않는다
    """
    idx, places = road_points(map_name, link_idx or None, [60.0])
    pos, heading = places[0]
    vid = 'npc_probe'
    trials = [('걸지 않음', None, None)]
    trials += [('SetVehicleDynamicsSpeedLimit', _apply_limit, v) for v in CRUISE_VALUES]
    trials += [('SetVehicleEgoCruise', _apply_cruise, v) for v in CRUISE_VALUES]

    print('링크 %s 의 60 m 지점에서 %d 번 달려 본다 (시행마다 %.0f 초)\n'
          % (idx, len(trials), seconds))
    W.resume(sim)
    rows = []
    for label, apply_fn, value in trials:
        sim.soft(ACTOR + 'DestroyActor', sim.actor(vid))
        time.sleep(0.8)
        try:
            W.spawn_npc(sim, vid, pos, heading, model=MODEL)
        except SimError as exc:
            print('  스폰 실패 — %s' % exc)
            continue
        time.sleep(1.5)
        if vid not in sim.states():
            print('  응답은 성공인데 차가 없다. 스폰 지점이 막혔다')
            continue
        W.activate(sim, vid, log=lambda *a: None)
        # 속도를 **AI 보다 먼저** 건다 — `runtime/npc.py` 가 하는 순서 그대로여야
        # 여기 결과를 시나리오에 그대로 옮길 수 있다.
        took = apply_fn(sim, vid, value) if apply_fn else None
        W.set_ai(sim, vid, True)
        top, cruise = _plateau(sim, vid, seconds)
        rows.append((label, value, took, top, cruise))
        print('  %-30s %-6s 최고 %5.1f  순항 %5.1f'
              % (label, ('%.0f' % value) if value else '—', top, cruise))
    sim.soft(ACTOR + 'DestroyActor', sim.actor(vid))

    base = next((c for l, v, t, _, c in rows if v is None), None)
    print('\n%-30s %-6s %-8s %-7s %s' % ('RPC', '건값', '수락', '순항', '판정'))
    for label, value, took, top, cruise in rows:
        verdict = ('기준 — 내장 AI 가 알아서 내는 속도다' if value is None
                   else _verdict(value, cruise, base))
        print('%-30s %-6s %-8s %-7.1f %s'
              % (label, ('%.0f' % value) if value else '—',
                 '—' if took is None else ('예' if took else '거부'),
                 cruise, verdict))
    # RPC 마다 한 줄로 맺는다. **가장 낮은 값이 판정을 쥔다** — 높은 값은
    # m/s 여도 링크 제한에 눌려 기준과 같아지므로 아무것도 가르지 못한다.
    print()
    for label in dict.fromkeys(l for l, v, _t, _m, _c in rows if v is not None):
        mine = [(v, c) for l2, v, _t, _m, c in rows if l2 == label]
        value, cruise = min(mine, key=lambda vc: vc[0])
        print('→ %s — 가장 낮은 값 %.0f 에서 %s'
              % (label, value, _verdict(value, cruise, base)))
    print('\n수락 칸은 **RPC 가 에러를 안 냈다**는 뜻일 뿐이다. 먹었는지는 순항이 말한다.')
    return 0


def _forks_from(graph, link_idx, reach_m=400.0):
    """`link_idx` 에서 앞으로 가다 만나는 **첫 갈림길**.

    (앞선 링크들, [갈래 A 로 가는 꼬리, 갈래 B 로 가는 꼬리]) 를 돌려준다.
    못 찾으면 None.

    **갈림길이 있어야 이 확인이 뜻을 가진다.** 외길에서는 경로를 걸든 말든
    차가 같은 링크를 밟으므로, 지정이 먹은 것인지 그냥 길이 하나인 것인지
    가릴 수 없다.
    """
    head, cur, gone = [], link_idx, 0.0
    while cur and gone < reach_m:
        head.append(cur)
        gone += graph.links[cur]['length']
        nexts = [l for l in graph.out_links.get(graph.links[cur]['to'], [])
                 if not graph.links[l]['is_lane_change']]
        if len(nexts) >= 2:
            return head, [_tail_from(graph, n, reach_m) for n in nexts[:2]]
        cur = nexts[0] if nexts else None
    return None


def _tail_from(graph, link_idx, want_m):
    """갈림길 뒤로 `want_m` 만큼 이어지는 링크열. 갈림길에서는 첫 갈래다."""
    out, cur, gone = [], link_idx, 0.0
    while cur and gone < want_m:
        out.append(cur)
        gone += graph.links[cur]['length']
        nexts = [l for l in graph.out_links.get(graph.links[cur]['to'], [])
                 if not graph.links[l]['is_lane_change']]
        cur = nexts[0] if nexts else None
    return out


def _drive(sim, vid, seconds, hz=5.0):
    """달리는 동안 **밟은 링크를 차례대로** 모은다. 이어진 중복은 접는다."""
    seen = []
    for _ in range(max(6, int(seconds * hz))):
        state = sim.states().get(vid)
        link = link_of(state) if state else None
        if link and (not seen or seen[-1] != link):
            seen.append(link)
        time.sleep(1.0 / hz)
    return seen


def check_route(sim, map_name, link_idx, seconds):
    """`SetVehicleRoute` 가 먹는지 — **갈림길에서 시킨 쪽으로 가는가**로 가린다.

    같은 자리에서 두 번 달린다. 한 번은 갈래 A 를, 한 번은 갈래 B 를 걸고
    실제로 밟은 링크를 본다.

        A 를 걸면 A 로 · B 를 걸면 B 로   먹는다. 경로를 우리가 쥔다
        둘 다 같은 쪽으로                 안 먹는다. 시뮬레이터가 제 길을 짠다
        거부됨                            요청 모양이 또 틀렸다 (`sim/world.py`)

    **2026-09-25 까지 이 RPC 는 한 번도 나간 적이 없었다.** 링크를 문자열
    목록으로 보내 직렬화에서 깨졌고 `soft` 가 예외를 삼켜, 기록에는
    `routed=False` 만 남았다 (107대 전부). 모양은 고쳤고 이 확인이 남았다.

    **첫 링크를 눈여겨볼 것.** 차는 링크 중간(스폰 자리)에서 출발하는데 경로에는
    그 링크가 통째로 들어간다. 차가 링크 머리로 되돌아가려 하면 `waypoint_idx`
    를 채워야 한다는 뜻이다 (`sim/world.py:route_request`).
    """
    graph = LinkGraph(map_name)
    idx = link_idx or sorted(graph.links)[0]
    if idx not in graph.links:
        raise MGeoError('링크 %s 를 모른다' % idx)
    found = _forks_from(graph, idx)
    if not found:
        print('링크 %s 앞에 갈림길이 없다. --link 로 교차로 앞 링크를 고를 것' % idx)
        return 2
    head, tails = found
    print('갈림길 — %s 까지 온 뒤 %s 와 %s 로 갈린다'
          % (head[-1], tails[0][0], tails[1][0]))
    print()

    _, places = road_points(map_name, idx, [5.0])
    pos, heading = places[0]
    vid = 'npc_probe'
    W.resume(sim)

    rows = []
    for n, tail in enumerate(tails):
        links = head + tail
        sim.soft(ACTOR + 'DestroyActor', sim.actor(vid))
        time.sleep(0.8)
        try:
            W.spawn_npc(sim, vid, pos, heading, model=MODEL)
        except SimError as exc:
            print('  스폰 실패 — %s' % exc)
            continue
        time.sleep(1.5)
        if vid not in sim.states():
            print('  응답은 성공인데 차가 없다. 스폰 지점이 막혔다')
            continue
        W.activate(sim, vid, log=lambda *a: None)
        # 시나리오와 **같은 순서로** 건다 (`runtime/npc.py:_launch`).
        took = W.set_route(sim, vid, links)
        W.set_ai(sim, vid, True)
        seen = _drive(sim, vid, seconds)
        # 갈림길 뒤로 어디를 밟았는가. 앞선 구간은 어느 쪽을 걸든 같다.
        after = [l for l in seen if l in tail]
        rows.append((tail[0], took, seen, after))
        print('  갈래 %s 를 걸었다 — 수락 %s · 밟은 링크 %s'
              % (tail[0], '예' if took else '거부',
                 ' -> '.join(seen) if seen else '(없음)'))
        print('    그중 그 갈래의 링크: %s' % (' '.join(after) or '없음'))
    sim.soft(ACTOR + 'DestroyActor', sim.actor(vid))

    print()
    if len(rows) < 2:
        print('두 갈래를 다 달려 보지 못했다. 판정할 수 없다')
        return 1
    if not any(took for _, took, _, _ in rows):
        print('→ 요청이 거부됐다. `sim/world.py:route_request` 의 모양을 다시 볼 것')
        return 1
    went = [bool(after) for _, _, _, after in rows]
    if all(went):
        print('→ **먹는다.** 시킨 갈래로 갔다 — 경로를 우리가 쥔다')
        return 0
    if not any(went):
        print('→ 두 번 다 시킨 갈래를 안 밟았다. 이 빌드에서 경로 지정은 '
              '아무 일도 하지 않는다 — 목적지를 경유점마다 다시 거는 쪽으로 갈 것')
        return 1
    print('→ 한 번만 시킨 갈래로 갔다. 우연일 수 있으니 --seconds 를 늘려 다시 볼 것')
    return 1


def listing(sim):
    states = sim.states()
    if not states:
        print('액터가 없다. 관리 페이지에서 시나리오를 한 번 시작할 것')
        return states
    print('%-10s %-8s %-9s %-16s %s' % ('id', '종류', '속도', '링크', '위치'))
    for vid, st in sorted(states.items()):
        x, y = xy_of(st)
        print('%-10s %-8s %6.1f    %-16s (%.1f, %.1f)'
              % (vid, KIND.get(type_of(st), '?'), speed_kmh(st),
                 link_of(st) or '-', x, y))
    return states


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default='R_KR_PG_KIAPI')
    ap.add_argument('--link', default='', help='기준 링크 idx. 비우면 첫 링크')
    ap.add_argument('--spawn', type=int, default=0, help='띄울 NPC 대수')
    ap.add_argument('--first', type=float, default=60.0, help='첫 대까지 [m]')
    ap.add_argument('--every', type=float, default=35.0, help='대 간격 [m]')
    ap.add_argument('--stopped', action='store_true',
                    help='AI 를 켜지 않는다. 길을 막은 고장차가 된다')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--clean', action='store_true')
    ap.add_argument('--models', action='store_true',
                    help='`config.NPC_MODELS` 의 차종을 하나씩 띄워 확인한다')
    ap.add_argument('--cruise', action='store_true',
                    help='속도 지정이 먹는지와 그 단위를 가린다')
    ap.add_argument('--route', action='store_true',
                    help='경로 지정이 먹는지 — 갈림길에서 시킨 쪽으로 가는가')
    ap.add_argument('--seconds', type=float, default=12.0,
                    help='--cruise · --route 한 시행을 달리는 시간 [s]')
    ap.add_argument('--model', default='', help='띄울 차종. 비우면 기본 차종')
    ap.add_argument('--color', default='',
                    help='색 이름 (%s)' % ' · '.join(cfgmod.NPC_COLORS))
    args = ap.parse_args()
    if args.model and args.model not in cfgmod.NPC_MODELS:
        print('모르는 차종이다: %s' % args.model)
        return 2
    if args.color and args.color not in cfgmod.NPC_COLORS:
        print('모르는 색이다: %s' % args.color)
        return 2

    sim = SimClient()
    if not sim.ping():
        print('시뮬레이터에 닿지 못했다. 후보 %s' % ', '.join(sim._candidates))
        return 1
    print('연결 — %s (%s)\n' % (sim.version(), sim.target))

    if args.clean:
        # 우리 키로 만든 것만 지운다. PATROL 과 SUSPECT 는 시나리오가 관리한다.
        removed = 0
        for vid in sorted(sim.states()):
            if vid.startswith('npc'):
                sim.soft(ACTOR + 'DestroyActor', sim.actor(vid))
                print('%s 제거' % vid)
                removed += 1
        print('%d 대 지웠다' % removed)
        sim.close()
        return 0

    if args.models:
        code = check_models(sim, args.map, args.link or None)
        sim.close()
        return code

    if args.cruise:
        code = check_cruise(sim, args.map, args.link or None, args.seconds)
        sim.close()
        return code

    if args.route:
        code = check_route(sim, args.map, args.link or None,
                           max(args.seconds, 20.0))
        sim.close()
        return code

    if args.spawn:
        W.resume(sim)
        distances = [args.first + args.every * i for i in range(args.spawn)]
        link_idx, places = road_points(args.map, args.link or None, distances)
        print('링크 %s 를 따라 %s m 지점에 띄운다'
              % (link_idx, ', '.join('%.0f' % d for d in distances)))
        made = []
        for i, (pos, heading) in enumerate(places):
            vid = 'npc_%d' % (i + 1)
            # 스폰 지점이 막혀 있으면 성공을 돌려주고도 차가 안 생긴다. 먼저 치운다.
            for other, st in sim.states().items():
                if other != vid and \
                        (xy_of(st)[0] - pos[0]) ** 2 + (xy_of(st)[1] - pos[1]) ** 2 < 36:
                    print('  %s 를 스폰 지점에서 치운다' % other)
                    sim.soft(ACTOR + 'DestroyActor', sim.actor(other))
                    time.sleep(0.5)
            try:
                sim.call(ACTOR + 'SpawnVehicle', {
                    'spawn_info': {
                        'actor_info': sim.actor(vid),   # client_key 를 꼭 넣는다
                        'transform': {
                            'location': {'x': pos[0], 'y': pos[1], 'z': pos[2]},
                            'rotation': {'x': 0.0, 'y': 0.0, 'z': float(heading)}},
                        'model_name': args.model or MODEL, 'label': vid,
                        'is_multi_object_one_mode': False,
                        'color': cfgmod.npc_color_rgba(args.color or None),
                    },
                    'velocity': 0.0, 'pause': False,
                    'multi_ego': False,             # false = 시뮬레이터가 모는 NPC
                }, 30.0)
            except SimError as exc:
                print('  %s 스폰 실패 — %s' % (vid, exc))
                continue
            made.append(vid)

        time.sleep(2.0)
        live = sim.states()
        made = [v for v in made if v in live]
        print('만들어진 것: %s' % (made or '없음'))

        if not args.stopped:
            for vid in made:
                W.activate(sim, vid, log=lambda *a: None)
                if sim.soft(ACTOR + 'SetAI',
                            {'actor_info': sim.actor(vid), 'enable': True}) is None:
                    print('  %s SetAI 거부됨' % vid)
            print('내장 AI 를 켰다. 몇 초 뒤 움직이기 시작한다')
        else:
            print('AI 를 켜지 않았다. 길을 막은 고장차로 남는다')
        print()

    listing(sim)
    sim.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
