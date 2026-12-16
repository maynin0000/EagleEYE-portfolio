#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""동행 차량(multi-ego) 타당성 확인 — **구현 전에 이것부터 돌린다.**

    cd ros2/eagleeye_scenario
    python test/probe_escort.py                  # 5대 띄워 30 Hz 로 몰아 본다
    python test/probe_escort.py --count 1        # 한 대만 (기준선)
    python test/probe_escort.py --seconds 20 --kmh 40
    python test/probe_escort.py --clean          # 이 프로브가 만든 것 정리

시나리오 4단계의 *SUSPECT 와 함께 달리는 차들* 을 내장 AI(NPC)가 아니라 **우리
참값 AD** 로 몰 수 있는지를 가린다. 셋을 본다 —

  ① **multi_ego 를 더 띄울 수 있는가.** 지금 multi_ego 는 SUSPECT 한 대뿐이다.
    MORAI 가 몇 대까지 받는지 모른다. 못 띄우면 이 방식 자체가 성립하지 않는다
  ② **30 Hz 에 여러 대 제어가 도는가.** 한 틱은 `GetAllActorsState` 한 번에
    차마다 `ControlVehicle` 한 번이고, 전부 같은 `SimClient` 락에 직렬화된다.
    틱 예산(33 ms)을 넘으면 **SUSPECT 주행부터** 흔들린다
  ③ **그 차종에서 PID 가 목표 속도까지 올라가는가.** 참값 AD 의 PID 계수는
    Sorento 것이라 차마다 다시 재야 한다 — G80 은 49 km/h 언저리가 천장이었다

②를 위해 틱을 쪼개 잰다. `states` 한 번 값과 **차 한 대당 값**을 따로 내므로,
결과에서 *몇 대까지 되는가* 가 바로 나온다 —

    최대 대수 ≈ (틱 예산 − states) / 차 한 대당

**이 프로브는 지우지 않는다.** 스폰 지점이 막혀 있으면 `SpawnVehicle` 은 성공을
돌려주고도 차를 안 만드는데(`sim/world.py` 머리말), 그것을 미리 치워 버리면
"옆에 차가 있어도 띄워지는가" 를 못 보게 된다. 동행 차량은 정의상 다른 차 옆에
서므로 그 답이 필요하다. 시나리오를 띄워 둔 채로 돌려 볼 것.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.ad import VehicleState                       # noqa: E402
from eagleeye_scenario.ad.driver import SuspectDriver               # noqa: E402
from eagleeye_scenario.mgeo.graph import (LinkGraph, MGeoError,     # noqa: E402
                                          cumulative_length, heading_at,
                                          resample)
from eagleeye_scenario.sim import world as W                        # noqa: E402
from eagleeye_scenario.sim.client import (ACTOR, SimClient, SimError,  # noqa: E402
                                          speed_kmh, xy_of, yaw_of)

# surround_vehicle 모델이어야 한다. GV70 계열은 ego 전용이라 거부된다
# (`sim/client.py` 머리말). SUSPECT 와 같은 차종을 쓴다 — 제원이 같아야 PID
# 결과를 SUSPECT 의 것과 견줄 수 있다.
MODEL = '2021_Hyundai_G80'
# id 앞머리. PATROL(0) · SUSPECT(1) · NPC(npc_*) 어느 것과도 겹치지 않아야 한다.
ID_PREFIX = 'escort_'
# 경로 점 간격 [m]. 참값 AD 가 쓰는 경로와 같은 규약이다 (`graph.route_between`).
POINT_SPACING = 0.5
# 앞차부터 몇 m 씩 띄워 세우는가. 스폰이 막히지 않을 만큼은 떨어뜨린다.
FIRST_M = 40.0
GAP_M = 35.0


def chain_from(graph, link_idx, want_m):
    """링크를 따라 `want_m` 만큼 이어 붙인 링크열. 갈림길에서는 첫 갈래다."""
    out, cur, gone = [], link_idx, 0.0
    while cur and gone < want_m:
        out.append(cur)
        gone += graph.links[cur]['length']
        nexts = [l for l in graph.out_links.get(graph.links[cur]['to'], [])
                 if not graph.links[l]['is_lane_change']]
        cur = nexts[0] if nexts else None
    return out


def road_path(map_name, link_idx, want_m):
    """달릴 길 — 참값 AD 에 넘길 점열. (점열, 누적 호길이, 첫 링크)."""
    graph = LinkGraph(map_name)
    idx = link_idx or sorted(graph.links)[0]
    if idx not in graph.links:
        raise MGeoError('링크 %s 를 모른다' % idx)
    links = chain_from(graph, idx, want_m)
    points, _labels = graph.join_links(links)
    points = resample(points, POINT_SPACING)
    return points, cumulative_length(points), idx


def index_at(cum, distance):
    """누적 호길이에서 `distance` 이상인 첫 점 번호."""
    return next((i for i, s in enumerate(cum) if s >= distance), len(cum) - 1)


def spawn_ego(sim, vid, position, heading_deg, timeout=30.0):
    """**multi_ego 로** 띄운다 — 밖에서 제어하는 두 번째 Ego 다.

    `world.spawn_suspect` 를 쓰지 않는 까닭은 그것이 반경 6 m 의 액터를 **지우기**
    때문이다. 동행 차량은 SUSPECT 옆에 서므로 그대로 쓰면 SUSPECT 를 지운다 —
    실제 기능에서도 이 점이 그대로 문제가 된다 (계획 3단계).
    """
    return sim.call(ACTOR + 'SpawnVehicle', {
        'spawn_info': {
            'actor_info': sim.actor(vid),       # client_key 를 꼭 넣는다
            'transform': {'location': {'x': position[0], 'y': position[1],
                                       'z': position[2]},
                          'rotation': {'x': 0.0, 'y': 0.0,
                                       'z': float(heading_deg)}},
            'model_name': MODEL,
            'label': vid,
            'is_multi_object_one_mode': False,
            'color': {'r': 60, 'g': 160, 'b': 90, 'a': 255},
        },
        'velocity': 0.0,
        'pause': False,
        # **이 한 줄이 이 프로브의 전부다.** true = 밖에서 제어하는 Ego,
        # false = 시뮬레이터가 모는 NPC (지금까지의 주변 차량).
        'multi_ego': True,
    }, timeout=timeout)


def make_driver(points, start_i, spec, kmh, rate):
    """그 차를 몰 참값 AD. **회피와 추월은 끈다.**

    동행 차량은 정해진 길을 그대로 달리는 것이 일이고, 켜 두면 틱 비용이 늘어
    ②의 측정이 무엇 때문인지 흐려진다. 차선 정보도 안 넘기므로 어차피 꺼진다
    (`ad/driver.py:_gate_avoidance`).
    """
    driver = SuspectDriver(None, {
        'sampling_rate': rate,
        'max_velocity': kmh,
        'is_closed_path': False,
        'avoid': False,
        'overtake': False,
        **{k: v for k, v in (spec or {}).items()},
    })
    # **제 자리에서 시작하는 길을 준다.** 뒤에 선 차에 앞차의 길을 통째로 주면
    # 원본이 경로 첫머리부터 훑어야 하고, 되돌아가려 들 수도 있다.
    driver.set_path(points[start_i:], is_closed_path=False)
    return driver


def place(sim, points, cum, count, ground_z):
    """차를 세우고 (id, 경로 위 시작 번호) 목록을 돌려준다. 실패는 건너뛴다."""
    made = []
    for n in range(count):
        vid = '%s%d' % (ID_PREFIX, n + 1)
        i = index_at(cum, FIRST_M + GAP_M * n)
        pos = [points[i][0], points[i][1], ground_z]
        heading = heading_at(points, i)
        sim.soft(ACTOR + 'DestroyActor', sim.actor(vid))
        time.sleep(0.4)
        try:
            spawn_ego(sim, vid, pos, heading)
        except SimError as exc:
            print('  %s 스폰 거부 — %s' % (vid, exc))
            continue
        time.sleep(1.0)
        if vid not in sim.states():
            # 성공을 돌려주고도 차가 없다. 스폰 지점이 막혔거나 multi_ego 한도다
            print('  %s — 응답은 성공인데 차가 없다 (자리가 막혔거나 한도다)' % vid)
            continue
        W.activate(sim, vid, log=lambda *a: None)
        made.append((vid, i))
        print('  %s 떴다 — 경로 %.0f m 지점' % (vid, cum[i]))
    return made


def pct(values, q):
    """백분위수. 정렬 비용이 붙지만 한 번만 부른다."""
    if not values:
        return 0.0
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(len(ordered) * q))]


def drive(sim, cars, seconds, rate):
    """`seconds` 동안 30 Hz 로 몬다. 틱을 쪼갠 소요와 차별 속도를 돌려준다.

    **러너와 같은 순서로 돈다** (`runtime/runner.py:_loop`) — 상태를 한 번 받고,
    그 한 벌로 모든 차를 몬다. 차마다 상태를 따로 받으면 대수만큼 왕복이 늘어
    여기 결과가 실제 루프보다 나쁘게 나온다.
    """
    period = 1.0 / rate
    ticks, state_ms, car_ms = [], [], []
    speeds = {vid: [] for vid, _ in cars}
    moved = {vid: 0.0 for vid, _ in cars}
    where = {}
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        tick0 = time.monotonic()
        states = sim.states(timeout=1.0)
        after_states = time.monotonic()
        for vid, driver in cars:
            state = states.get(vid)
            if state is None:
                continue
            x, y = xy_of(state)
            kmh = speed_kmh(state)
            speeds[vid].append(kmh)
            if vid in where:
                moved[vid] += math.dist((x, y), where[vid])
            where[vid] = (x, y)
            control, _local = driver.execute(
                VehicleState(x, y, math.radians(yaw_of(state)), kmh / 3.6),
                # 앞차를 보긴 해야 한다. **자기 자신만 뺀다** — 안 빼면 제 위치에
                # 장애물이 있다고 보고 급제동한다 (`runner._objects`).
                objects_except(states, vid), [])
            W.control(sim, vid, throttle=control.accel, brake=control.brake,
                      steer_rad=control.steering_angle)
        done = time.monotonic()
        ticks.append((done - tick0) * 1000.0)
        state_ms.append((after_states - tick0) * 1000.0)
        if cars:
            car_ms.append((done - after_states) * 1000.0 / len(cars))
        sleep = period - (done - tick0)
        if sleep > 0:
            time.sleep(sleep)
    return {'ticks': ticks, 'states': state_ms, 'per_car': car_ms,
            'speeds': speeds, 'moved': moved}


def objects_except(states, vid):
    """참값 AD 에 넘길 주변 객체. 자기 자신만 뺀다."""
    from eagleeye_scenario.ad import ObjectInfo
    from eagleeye_scenario.sim.client import type_of
    out = []
    for other, state in states.items():
        if other == vid:
            continue
        x, y = xy_of(state)
        out.append(ObjectInfo(x, y, speed_kmh(state) / 3.6, type_of(state),
                              name=other))
    return out


def report(made, asked, result, rate, kmh):
    """판정. **세 물음에 각각 한 줄로 답한다.**"""
    budget = 1000.0 / rate
    ticks, per_car = result['ticks'], result['per_car']
    states_p50 = pct(result['states'], 0.5)
    car_p50 = pct(per_car, 0.5)
    over = sum(1 for t in ticks if t > budget)

    print()
    print('── 차마다 ' + '─' * 46)
    print('%-10s %-8s %-8s %-8s %s' % ('id', '최고', '순항', '이동', '판정'))
    for vid in result['speeds']:
        samples = result['speeds'][vid]
        if not samples:
            print('%-10s %s' % (vid, '상태를 한 번도 못 받았다'))
            continue
        tail = sorted(samples[-max(3, len(samples) // 3):])
        cruise = tail[len(tail) // 2]
        verdict = ('제어가 안 먹었다 — multi_ego 가 아니거나 기어·물리가 꺼져 있다'
                   if result['moved'][vid] < 1.0
                   else ('목표까지 올라갔다' if cruise >= kmh * 0.9
                         else '목표 %.0f 에 못 미친다 — PID 계수를 이 차종에서 다시 잴 것' % kmh))
        print('%-10s %-8.1f %-8.1f %-8.0f %s'
              % (vid, max(samples), cruise, result['moved'][vid], verdict))

    print()
    print('── 틱 예산 ' + '─' * 45)
    print('예산 %.1f ms (%.0f Hz) · 중앙 %.1f · p95 %.1f · 최대 %.1f · 초과 %d/%d 틱'
          % (budget, rate, pct(ticks, 0.5), pct(ticks, 0.95), max(ticks or [0]),
             over, len(ticks)))
    print('  그중 states %.1f ms · 차 한 대당 %.1f ms' % (states_p50, car_p50))
    if car_p50 > 0:
        room = int((budget - states_p50) / car_p50)
        print('  → 이 예산으로 **최대 %d 대**까지 몰 수 있다 (SUSPECT 포함)' % room)

    print()
    print('── 판정 ' + '─' * 48)
    print('① multi_ego 추가 — %d/%d 대가 떴다%s'
          % (len(made), asked,
             '' if len(made) == asked else '. 한도이거나 자리가 막혔다'))
    print('② 30 Hz 여력 — %s'
          % ('넉넉하다' if over == 0 else
             '**틱을 %d 번 넘겼다.** 저빈도 제어나 단순 추종기를 봐야 한다' % over))
    print('③ PID — 위 차별 표의 순항 속도로 본다')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--map', default='R_KR_PG_KIAPI')
    ap.add_argument('--link', default='', help='출발 링크 idx. 비우면 첫 링크')
    # 기본을 `config.MAX_ESCORTS` 에 맞춘다 — 여력을 재는 것이 목적이라
    # **걸어 둔 최대에서** 봐야 한다. 한 대씩 재려면 `--count 1` 이다.
    ap.add_argument('--count', type=int, default=5, help='띄울 동행 차량 대수')
    ap.add_argument('--seconds', type=float, default=15.0, help='몰아 볼 시간 [s]')
    ap.add_argument('--kmh', type=float, default=40.0, help='목표 속도')
    ap.add_argument('--rate', type=float, default=30.0, help='제어 주기 [Hz]')
    ap.add_argument('--ground-z', type=float, default=0.0)
    ap.add_argument('--clean', action='store_true')
    args = ap.parse_args()

    sim = SimClient()
    if not sim.ping():
        print('시뮬레이터에 닿지 못했다. 후보 %s' % ', '.join(sim._candidates))
        return 1
    print('연결 — %s (%s)' % (sim.version(), sim.target))

    if args.clean:
        removed = 0
        for vid in sorted(sim.states()):
            if vid.startswith(ID_PREFIX):
                sim.soft(ACTOR + 'DestroyActor', sim.actor(vid))
                print('%s 제거' % vid)
                removed += 1
        print('%d 대 지웠다' % removed)
        sim.close()
        return 0

    want = FIRST_M + GAP_M * args.count + args.kmh / 3.6 * args.seconds * 1.5
    points, cum, idx = road_path(args.map, args.link or None, want)
    print('링크 %s 부터 %.0f m 를 달린다 (점 %d개)\n' % (idx, cum[-1], len(points)))

    W.resume(sim)
    made = place(sim, points, cum, args.count, args.ground_z)
    if not made:
        print('\n한 대도 띄우지 못했다. ① 에서 막혔다 — 이 방식은 성립하지 않는다')
        sim.close()
        return 1

    cars = []
    for vid, start_i in made:
        spec = W.vehicle_spec(sim, vid) or {}
        if spec:
            print('  %s 제원 — 축거 %.3f · 최대조향 %.3f도'
                  % (vid, spec.get('wheelbase', 0), spec.get('max_steering', 0)))
        cars.append((vid, make_driver(points, start_i, spec, args.kmh, args.rate)))

    print('\n%d 대를 %.0f 초 동안 %.0f Hz 로 몬다...' % (len(cars), args.seconds, args.rate))
    result = drive(sim, cars, args.seconds, args.rate)
    for vid, _ in cars:                         # 손을 뗀다 — 지우지는 않는다
        W.control(sim, vid, throttle=0.0, brake=1.0, steer_rad=0.0)
    report(made, args.count, result, args.rate, args.kmh)
    print('\n정리는 `--clean` 이다. 지우지 않고 두면 다음 시나리오 스폰을 막는다')
    sim.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
