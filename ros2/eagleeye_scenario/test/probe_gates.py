#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""게이트 확인 — 시뮬레이터 연동을 붙이기 전에 세 가지 전제를 실측한다.

    cd tools/morai-grpc-tester
    ./.venv/Scripts/python.exe ../../ros2/eagleeye_scenario/test/probe_gates.py

세 게이트는 각각 실패하면 설계가 바뀐다 (`ros2/eagleeye_scenario/README.md`).

    G-1  gRPC 로 스폰한 둘째 Ego 가 ROS 2 `/ego_2/*` 로 나오는가
         여기서는 gRPC 쪽 절반(스폰이 되는가 · 어떤 id 로 뜨는가)만 본다.
         ROS 토픽 확인은 WSL 이 필요하다.
    G-2  PATROL(첫 Ego)에 gRPC `ControlVehicle` 이 먹는가
    G-3  ROS 2 로 주행 중인 차량에 `SetVehicleDisturbance` 가 반응을 만드는가
         ROS 2 가 필요하므로 여기서는 gRPC 제어 중인 차량으로 대신 확인한다.
         `disturb_lab.py` 가 이미 본 것이라 재확인이지만, 우리 유형 네 가지가
         실제로 수락되고 거동을 만드는지는 따로 봐야 한다.

**끝나면 만든 차량을 지운다.** client_key 로 우리 것만 지우므로 남의 액터는 건드리지
않는다. Ctrl+C 로 끊어도 정리한다.
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

TESTER = Path(__file__).resolve().parents[3] / 'tools' / 'morai-grpc-tester'
sys.path.insert(0, str(TESTER))
sys.path.insert(0, str(TESTER / 'scenarios'))

import simlib as S  # noqa: E402
from simlib import ACTOR, ENV, SIM, SIMULATOR  # noqa: E402

for _s in (sys.stdout, sys.stderr):
    if hasattr(_s, 'reconfigure'):
        _s.reconfigure(encoding='utf-8', errors='replace')

MAP = 'R_KR_PG_KIAPI'
# PATROL 은 ego 차량이라 센서를 붙일 수 있는 모델을 쓴다.
MODEL = '2021_Hyundai_GV70_Sensor'
# SUSPECT 는 **surround_vehicle 목록의 모델**이어야 한다. GV70 계열은 ego 전용이라
# SpawnVehicle 이 NOT_FOUND_OPTION_NAME 으로 거부한다 (2026-09-14 실측).
# collect_suspect.py 가 검증한 값이 이것이다.
SUSPECT_MODEL = '2021_Hyundai_G80'
# collect_suspect 가 쓰는 검증된 스폰 (S15P21A205-47)
SPAWN_POS = [666.38, -1021.31, 0.5]
SPAWN_ROT = [0.869, 0.192, 131.932]

RESULTS = []


def record(gate, ok, detail):
    RESULTS.append((gate, ok, detail))
    mark = '통과' if ok else ('실패' if ok is False else '미확인')
    print('\n[%s] %s' % (mark, gate))
    for line in detail.splitlines():
        print('    ' + line)


def speed_of(state):
    return S.speed_kph(state)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--target', default='127.0.0.1:7789')
    ap.add_argument('--client-key', default='gateprobe')
    ap.add_argument('--start-timeout', type=float, default=180.0)
    ap.add_argument('--keep', action='store_true', help='끝나도 차량을 지우지 않는다')
    args = ap.parse_args()

    sim = S.Sim(args.target, args.client_key, timeout=5.0)
    try:
        version = S.wait_ready(sim, 60.0)
        S.info('시뮬레이터 %s' % version)
        run(sim, args)
    finally:
        if not args.keep:
            print('\n정리 — 이 스크립트가 만든 액터만 지운다')
            sim.soft(ACTOR + 'DestroyAllActors', {'value': args.client_key})
        sim.close()

    print('\n' + '=' * 64)
    for gate, ok, _ in RESULTS:
        print('  %-4s %s' % ('통과' if ok else ('실패' if ok is False else '미확인'), gate))
    print('=' * 64)
    return 0 if all(ok is not False for _g, ok, _d in RESULTS) else 1


def run(sim, args):
    # ── 시뮬레이션 시작 · PATROL 생성 ───────────────────────
    existing = sim.states()
    if '0' in existing:
        S.step('PATROL 이 이미 있다 — 맵을 다시 로드하지 않는다')
        patrol = existing['0']
        S.info('PATROL (%.2f, %.2f)' % S.xy_of(patrol))
        gate_one(sim, patrol)
        gate_two(sim)
        gate_three(sim)
        gate_env(sim)
        return

    S.step('시뮬레이션 시작 — PATROL 생성 [%s / %s]' % (MAP, MODEL))
    body = {
        'map_and_vehicle': {'map_name': MAP, 'ego_vehicle_model': MODEL},
        'ego_setting': {'ego_id': '0', 'label': 'PATROL', 'client_key': sim.key},
        'ego_transform': {'location': S.vec3(SPAWN_POS), 'rotation': S.vec3(SPAWN_ROT)},
        'mode': {'type': 'SYNC_MODE_TYPE_UNSPECIFIED', 'tick_period': 0},
        'simulation_settings': {'morai_scenario_filename': '',
                                'sensor_setting_filename': ''},
        'client_key': sim.key,
    }
    try:
        sim.call(SIM + 'Start', body, timeout=args.start_timeout)
    except S.SimError as exc:
        if 'DEADLINE_EXCEEDED' not in str(exc):
            raise
        S.warn('Start 응답이 늦다. 차량 등장 여부로 판정한다')

    patrol = S.wait_for(sim, '0', 'PATROL', args.start_timeout)
    S.info('PATROL 등장 — (%.2f, %.2f)' % S.xy_of(patrol))

    # ── G-1 : 둘째 Ego 스폰 ─────────────────────────────────
    gate_one(sim, patrol)
    # ── G-2 : PATROL gRPC 제어 ──────────────────────────────
    gate_two(sim)
    # ── G-3 : 외란 주입 ─────────────────────────────────────
    gate_three(sim)
    # ── 덤 : 환경 설정이 먹는지 ─────────────────────────────
    gate_env(sim)


def gate_one(sim, patrol):
    S.step('G-1 — gRPC 로 둘째 Ego 를 스폰한다 (multi_ego)')
    px, py = S.xy_of(patrol)
    yaw = S.yaw_of(patrol)
    # SUSPECT 는 PATROL 앞 30 m. 링크 방향으로 민다.
    ahead = 30.0
    pos = [px + ahead * math.cos(math.radians(yaw)),
           py + ahead * math.sin(math.radians(yaw)),
           SPAWN_POS[2]]
    body = {
        'spawn_info': {
            'actor_info': sim.actor('1'),
            'transform': {'location': S.vec3(pos),
                          'rotation': {'x': 0.0, 'y': 0.0, 'z': yaw}},
            'model_name': SUSPECT_MODEL,
            'label': 'SUSPECT',
            'is_multi_object_one_mode': False,
            'color': {'r': 200, 'g': 40, 'b': 40, 'a': 255},
        },
        'velocity': 0.0,
        'pause': False,
        # true = 외부에서 제어하는 두 번째 Ego, false = 시뮬레이터가 모는 NPC
        'multi_ego': True,
    }
    out = sim.soft(ACTOR + 'SpawnVehicle', body, timeout=60.0)
    if out is None:
        record('G-1 둘째 Ego 스폰', False,
               'SpawnVehicle 이 거부됐다. SIM UI 의 multi-ego 로 띄우고 배치만 gRPC 로 해야 한다')
        return

    state = None
    for _ in range(30):
        time.sleep(1.0)
        state = sim.states().get('1')
        if state:
            break
    if state is None:
        record('G-1 둘째 Ego 스폰', False,
               'id=1 이 30초 안에 나타나지 않았다. 현재 액터: %s'
               % sorted(sim.states()))
        return

    sx, sy = S.xy_of(state)
    record('G-1 둘째 Ego 스폰', True,
           'id=1 로 스폰됐다 — (%.2f, %.2f)\n'
           'ROS 2 토픽(/ego_2/*) 확인은 WSL 이 필요하다. 이 절반은 미확인이다'
           % (sx, sy))


def gate_two(sim):
    S.step('G-2 — PATROL(첫 Ego)에 gRPC ControlVehicle 이 먹는가')
    ok = S.verify_one(sim, '0', 'PATROL', rate=20.0, limit=12.0)
    record('G-2 PATROL gRPC 제어', bool(ok),
           '가속·제동 반응을 확인했다' if ok
           else '반응이 없다. 수집 모드에서 PATROL 을 gRPC 로 몰 수 없다')


def gate_three(sim):
    # SUSPECT 가 없으면 PATROL 로 확인한다. 외란이 먹는지는 차량과 무관하므로
    # G-1 이 막혀도 이 게이트는 답을 낼 수 있어야 한다.
    vid = '1' if '1' in sim.states() else '0'
    S.step('G-3 — SetVehicleDisturbance 가 실제 거동을 만드는가 (id=%s)' % vid)
    actor = sim.actor(vid)
    S.activate(sim, vid)

    types = [
        ('급제동', 'DISTURBANCE_LOCATION_BRAKE', 0.7, 0.8),
        ('급가속', 'DISTURBANCE_LOCATION_ACCEL', 0.8, 0.8),
        ('사행', 'DISTURBANCE_LOCATION_STEER', 0.5, 0.8),
        ('사이드브레이크', 'DISTURBANCE_LOCATION_HAND_BRAKE', 1.0, 0.6),
    ]
    accepted, effects = [], []
    loop = S.SpeedLoop(rate=20.0)

    for label, situation, magnitude, duration in types:
        # 먼저 40 km/h 로 안정시킨다
        for _ in range(60):
            me = sim.states().get(vid)
            if me is None:
                break
            cmd = S.throttle_cmd(loop, 40.0, speed_of(me))
            cmd['actor_info'] = actor
            sim.soft(ACTOR + 'ControlVehicle', cmd)
            time.sleep(0.05)

        before = sim.states().get(vid)
        out = sim.soft(ACTOR + 'SetVehicleDisturbance', {
            'actor_info': actor,
            'situation': situation,
            'behavior': 'DISTURBANCE_TYPE_PULSE',   # NONE=0 은 '끄기'가 아니라 '지속'이다
            'duration': duration,
            'magnitude': magnitude,
        })
        if out is None:
            print('    %-14s 거부됨' % label)
            continue
        accepted.append(label)

        # 주입 동안 정상 주행만 계속 지령한다. 흔들림은 전부 시뮬레이터가 만든 것이다.
        peak_yaw_rate, min_speed, max_speed = 0.0, 999.0, 0.0
        for _ in range(int(duration * 20) + 40):
            me = sim.states().get(vid)
            if me is None:
                break
            v = speed_of(me)
            min_speed, max_speed = min(min_speed, v), max(max_speed, v)
            peak_yaw_rate = max(peak_yaw_rate,
                                abs(me.get('angular_velocity', {}).get('z', 0.0)))
            cmd = S.throttle_cmd(loop, 40.0, v)
            cmd['actor_info'] = actor
            sim.soft(ACTOR + 'ControlVehicle', cmd)
            time.sleep(0.05)

        d_speed = max_speed - min_speed
        moved = d_speed > 3.0 or peak_yaw_rate > 0.05
        effects.append((label, d_speed, peak_yaw_rate, moved))
        print('    %-14s 속도폭 %5.1f km/h · 최대 요레이트 %.3f rad/s → %s'
              % (label, d_speed, peak_yaw_rate, '반응 있음' if moved else '반응 없음'))

    if not accepted:
        record('G-3 외란 주입', False, '네 유형 모두 거부됐다')
        return
    working = [e for e in effects if e[3]]
    detail = ['수락 %d/%d · 거동 변화 %d개' % (len(accepted), len(types), len(working))]
    for label, d, y, moved in effects:
        detail.append('  %-14s 속도폭 %5.1f km/h · 요레이트 %.3f → %s'
                      % (label, d, y, 'O' if moved else 'X'))
    detail.append('id=%s · gRPC 제어 중인 차량 기준이다. '
                  'ROS 2 제어 중일 때는 WSL 로 다시 봐야 한다' % vid)
    record('G-3 외란 주입 (gRPC 제어 차량)', bool(working), '\n'.join(detail))


def gate_env(sim):
    S.step('덤 — 환경 설정이 먹고 되읽히는가')
    lines = []
    ok = True
    for rpc, body, getter, key in (
            ('SetWeather', {'type': 'WEATHER_TYPE_RAINY', 'instantly': True},
             'GetWeather', 'type'),
            ('SetTime', {'hour': 22, 'data_only': False, 'instantly': True},
             'GetTime', 'hour')):
        sent = sim.soft(ENV + rpc, body)
        time.sleep(0.5)
        got = sim.soft(ENV + getter, {}) or {}
        lines.append('%-12s 보냄 %-16s 되읽음 %s'
                     % (rpc, body.get(key), got.get(key)))
        if sent is None:
            ok = False
    record('환경 설정', ok, '\n'.join(lines))


if __name__ == '__main__':
    sys.exit(main())
