# -*- coding: utf-8 -*-
"""순찰 경로 위에 **시험용 앞차**를 놓는다 (gRPC). WSL 에서 실행한다 (S15P21A205-204).

추적 · 추월 · 회피를 실제로 돌려 보려면 앞에 차가 있어야 한다. 자차 앞 경로 위에 NPC 를
놓고, 세워 두거나(회피) 느리게 몰게(추적 · 추월) 한다.

    python3 spawn_lead.py                      # 자차 앞 40 m 에 **세워 둔다** (회피 시험)
    python3 spawn_lead.py --drive              # 경로를 따라 몬다 (추적 시험)
    python3 spawn_lead.py --drive --limit 30   # 30 km/h 로 묶어 몬다 (추월 시험)
    python3 spawn_lead.py --ahead 60 --drive   # 자차 앞 60 m 에
    python3 spawn_lead.py --clear              # 놓은 차를 치운다
    python3 spawn_lead.py --list               # 지금 있는 액터

경로는 제어 · 판단 노드와 **같은 코드**(`eagleeye_common.route`)로 만든다. 다른 경로를 쓰면
자차가 안 가는 자리에 차를 놓게 된다.

실측으로 알아낸 것 (2026-09-15, `eagleeye_scenario/sim/world.py` 가 먼저 겪었다) —

  1. **id 는 우리가 준 이름으로 안 붙는다** (2026-09-18 이 빌드 실측). `client_key` 를 넣어도
     시뮬레이터가 `1` · `3` … 을 매긴다. 그래서 이름으로 찾지 않고 **스폰 전후 목록의 차이**로
     방금 만든 차를 알아낸다. (`eagleeye_scenario` 주석은 client_key 로 지켜진다고 적었는데,
     적어도 이 빌드에서는 그렇지 않았다.)
  2. 스폰 지점이 막혀 있으면 `NOT_CREATE_OBJECT` 다. 같은 자리에 두 번 만들 수 없다
  3. `SetAI(true)` 는 Ego 에는 거부되지만 **NPC 에는 먹는다** — 이것만으로 굴러간다
  4. GV70 계열은 ego 전용이라 NPC 모델로 거부된다. `2021_Hyundai_G80` 을 쓴다
  5. 응답 `description` 이 `Unknown error` 여도 차는 만들어져 있을 수 있다 — 목록으로 본다
"""
import argparse
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.normpath(os.path.join(HERE, '..'))                      # eagleeye_morai_io/
COMMON_PKG = os.path.normpath(os.path.join(PKG, '..', 'eagleeye_common'))
sys.path.insert(0, COMMON_PKG)
sys.path.insert(0, PKG)
sys.path.insert(0, os.path.join(PKG, 'eagleeye_morai_io', 'vendor'))

from eagleeye_common.route import nearest_offset, plan_route  # noqa: E402

DEFAULT_ENDPOINT = os.environ.get('EAGLEEYE_MORAI_GRPC') or '127.0.0.1:7789'
# NPC 로 쓸 수 있는 모델. ego 전용 모델(GV70 계열)은 거부된다(모듈 설명 4).
NPC_MODEL = '2021_Hyundai_G80'
# 우리가 놓는 차 id 앞머리. Ego 와 겹치지 않아야 한다.
LEAD_ID = 'lead'
GEAR_P = 1
GEAR_D = 4
# 스폰 지점을 막고 있는 액터를 치울 반경 (m).
CLEAR_RADIUS_M = 6.0


def _stub(endpoint):
    import grpc
    from morai.actor import actor_pb2_grpc

    channel = grpc.insecure_channel(endpoint)
    return channel, actor_pb2_grpc.ActorStub(channel)


def _actor(vid):
    """`client_key` 를 반드시 넣는다 — 빼면 id 가 안 지켜진다(모듈 설명 1)."""
    from morai.common import enum_pb2, object_identifier_pb2, object_info_pb2

    return object_info_pb2.ObjectInfo(
        id=object_identifier_pb2.ObjectIdentifier(value=str(vid)),
        object_type=enum_pb2.ObjectType.OBJECT_TYPE_VEHICLE,
        client_key='eagleeye-lead')


def _states(actor):
    """지금 있는 차량 액터 → {id: (x, y)}. `sim_bootstrap.observe` 와 같은 방식이다."""
    from morai.actor import actor_get_pb2

    try:
        got = actor.GetAllActorsState(actor_get_pb2.GetAllActorsFilter(vehicle=True), timeout=10.0)
    except Exception as exc:                                    # noqa: BLE001
        print(f'액터 목록 실패 — {type(exc).__name__}: {str(exc)[:80]}')
        return {}
    found = {}
    for state in got.states:
        loc = state.transform.location
        found[str(state.actor_info.id.value)] = (float(loc.x), float(loc.y))
    return found


def _ego_pose(actor, vehicle_id='Ego'):
    """자차 위치 · 방향 · **지면 높이**. 못 읽으면 None.

    z 를 같이 받는 이유 — 스폰에 z=0 을 주면 지면 아래에 만들어져 차가 안 나타난다.
    자차가 서 있는 높이가 그 자리 지면이다(`runtime/runner.py` 의 ground_z 와 같은 뜻).
    """
    try:
        got = actor.GetActorState(_actor(vehicle_id), timeout=10.0)
    except Exception as exc:                                    # noqa: BLE001
        print(f'자차 상태 실패 — {type(exc).__name__}: {str(exc)[:80]}')
        return None
    loc = got.transform.location
    return float(loc.x), float(loc.y), float(got.transform.rotation.z), float(loc.z)


def _route_points(args, pose):
    """제어 · 판단 노드와 같은 코드로 만든 순찰 경로."""
    planned = plan_route(args.map_name, args.mgeo_dir, start_link=args.start_link,
                         pose=(pose[0], pose[1], pose[2]))
    if planned is None:
        print('경로를 만들지 못했다 — 차가 도로 위 진행 방향에 있는지, map_name 이 맞는지 볼 것')
        return None
    return planned[0]


def _point_ahead(points, pose, ahead_m, spacing=0.5):
    """자차에서 경로를 따라 ahead_m 앞의 (x, y, 진행 방향 deg)."""
    index, _ = nearest_offset(points, pose[0], pose[1], closed=True)
    step = max(1, int(round(ahead_m / spacing)))
    i = (index + step) % len(points)
    x, y = points[i]
    nx, ny = points[(i + 4) % len(points)]
    return x, y, math.degrees(math.atan2(ny - y, nx - x))


def _clear_spot(actor, xy, keep=()):
    """스폰 지점을 막은 액터를 치운다 — 막혀 있으면 조용히 안 만들어진다(모듈 설명 2)."""
    for vid, pos in _states(actor).items():
        if vid in keep or vid == 'Ego':
            continue
        if math.dist(pos, xy) < CLEAR_RADIUS_M:
            _destroy(actor, vid)
            print(f'  스폰 지점을 막은 {vid} 를 치웠다')


def _destroy(actor, vid):
    try:
        actor.DestroyActor(_actor(vid), timeout=10.0)
        return True
    except Exception:                                           # noqa: BLE001
        return False


def _spawn(actor, vid, x, y, heading_deg, z=0.0, speed_kmh=0.0):
    """차를 만들고 **실제로 붙은 id** 를 돌려준다. 못 만들었으면 None.

    요청한 이름이 그대로 붙지 않으므로(모듈 설명 1) 스폰 전후 목록의 차이로 찾는다.
    응답 문구는 믿지 않는다 — `Unknown error` 인데 만들어져 있던 적이 있다(설명 5).
    """
    from morai.actor import actor_spawn_pb2
    from morai.common import type_pb2

    before = set(_states(actor))
    param = actor_spawn_pb2.VehicleSpawnParam(
        spawn_info=actor_spawn_pb2.ActorSpawnInfo(
            actor_info=_actor(vid),
            transform=type_pb2.Transform(
                location=type_pb2.Vector3(x=float(x), y=float(y), z=float(z)),
                rotation=type_pb2.Vector3(x=0.0, y=0.0, z=float(heading_deg))),
            model_name=NPC_MODEL,
            label=str(vid),
            is_multi_object_one_mode=False),
        velocity=float(speed_kmh), pause=False, multi_ego=False)   # 초기 속도(km/h)
    try:
        res = actor.SpawnVehicle(param, timeout=60.0)
        note = str(getattr(res, 'description', '') or '').strip()
    except Exception as exc:                                    # noqa: BLE001
        print(f'  SpawnVehicle 실패 — {type(exc).__name__}: {str(exc)[:80]}')
        return None
    fresh = sorted(set(_states(actor)) - before)
    if not fresh:
        print(f"  차가 안 만들어졌다 — 응답 '{note or '(없음)'}'")
        return None
    if note and note != 'Success':
        print(f"  응답은 '{note}' 였지만 차는 만들어졌다")
    return fresh[0]


def _enable(actor, vid, rpc, on):
    from morai.actor import actor_set_pb2

    try:
        getattr(actor, rpc)(actor_set_pb2.EnableActor(actor_info=_actor(vid), enable=bool(on)),
                            timeout=10.0)
    except Exception as exc:                                    # noqa: BLE001
        print(f'  {rpc} 실패 — {type(exc).__name__}')


def _disturb(actor, vid, magnitude, duration):
    """조향에 펄스를 넣어 **사행**시킨다 — 이상주행 판정(SWERVE · LANE_TOUCH · LANE_CROSS)을 실제로 건다.

    `--drive` 로 내장 AI 가 차로를 따라가는 동안 조향을 흔든다. 가짜 AI 점수와 달리 **인지 →
    룰 위험도**를 진짜로 통과하므로, α 0.8(운영 기본값)에서도 관찰 · 보고가 열린다.
    """
    from morai.actor import actor_set_pb2 as s

    # 열거값은 `morai_sim_api.actor.{DisturbanceLocation,DisturbanceType}` 에 있는데 생성된
    # 모듈의 최상위 속성으로 안 나온다. 숫자로 준다 — 디스크립터로 확인한 값이다.
    #   DisturbanceLocation: ACCEL 0 · BRAKE 1 · **STEER 2** · HAND_BRAKE 3
    #   DisturbanceType:     NONE 0 · **PULSE 1**
    STEER, PULSE = 2, 1
    try:
        actor.SetVehicleDisturbance(s.VehicleDisturbance(
            actor_info=_actor(vid), situation=STEER, behavior=PULSE,
            duration=float(duration), magnitude=float(magnitude)), timeout=10.0)
        return True
    except Exception as exc:                                    # noqa: BLE001
        print(f'  교란 실패 — {type(exc).__name__}: {exc}'[:160])
        return False


def _drive(actor, vid, goal_xy, limit_kmh=0.0):
    """내장 AI 로 목적지까지 몬다. 속도를 묶으면 느린 앞차가 된다(추월 시험)."""
    from morai.actor import actor_set_pb2

    if limit_kmh > 0.0:
        try:
            actor.SetVehicleDynamicsSpeedLimit(actor_set_pb2.VehicleDynamicsSpeedLimit(
                actor_info=_actor(vid), speed_limiter=True, speed_limit=float(limit_kmh),
                reset=False), timeout=10.0)
            print(f'  속도 상한 {limit_kmh:g} km/h')
        except Exception as exc:                                # noqa: BLE001
            print(f'  속도 상한 실패 — {type(exc).__name__} (AI 기본 28~49 km/h 로 달린다)')
    try:
        actor.SetVehicleDestination(actor_set_pb2.VehicleDestination(
            actor_info=_actor(vid), decision_range=5.0,
            position=_point(goal_xy)), timeout=10.0)
    except Exception as exc:                                    # noqa: BLE001
        print(f'  목적지 실패 — {type(exc).__name__}')
    _enable(actor, vid, 'SetAI', True)                          # NPC 에는 먹는다(모듈 설명 3)


def _point(xy):
    from morai.common import type_pb2

    return type_pb2.Vector3(x=float(xy[0]), y=float(xy[1]), z=0.0)


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--endpoint', default=DEFAULT_ENDPOINT)
    p.add_argument('--map', dest='map_name', default='R_KR_PG_K-City')
    p.add_argument('--mgeo-dir', dest='mgeo_dir', default=None)
    p.add_argument('--start-link', dest='start_link', default='')
    p.add_argument('--vehicle', default='Ego', help='자차 id — 이 차 앞에 놓는다')
    p.add_argument('--id', dest='lead_id', default=LEAD_ID)
    p.add_argument('--ahead', type=float, default=40.0, help='자차 앞 몇 m (기본 40)')
    p.add_argument('--goal', type=float, default=1500.0, help='--drive 목적지까지 경로 거리 (m)')
    p.add_argument('--drive', action='store_true', help='내장 AI 로 몬다 (기본은 세워 둔다)')
    p.add_argument('--limit', type=float, default=0.0, help='--drive 속도 상한 (km/h)')
    p.add_argument('--clear', action='store_true', help='놓은 차를 치운다')
    p.add_argument('--list', action='store_true', help='지금 있는 액터를 보여준다')
    # ── 이상주행 주입 (--drive 와 같이 쓴다) ──
    p.add_argument('--swerve', type=float, default=0.0,
                   help='조향 교란 세기. 0 이면 안 넣는다. 사행 → SWERVE · LANE_TOUCH · LANE_CROSS')
    p.add_argument('--swerve-sec', dest='swerve_sec', type=float, default=1.0, help='한 번에 흔드는 시간(초)')
    p.add_argument('--swerve-every', dest='swerve_every', type=float, default=6.0, help='흔드는 간격(초)')
    p.add_argument('--swerve-count', dest='swerve_count', type=int, default=12, help='몇 번 흔들지')
    args = p.parse_args()

    channel, actor = _stub(args.endpoint)
    try:
        if args.list:
            for vid, (x, y) in sorted(_states(actor).items()):
                print(f'  {vid:12s} ({x:9.2f}, {y:9.2f})')
            return 0

        if args.clear:
            # 요청한 이름이 안 붙으므로(모듈 설명 1) 자차만 남기고 차량을 다 치운다.
            gone = [vid for vid in _states(actor)
                    if vid != args.vehicle and _destroy(actor, vid)]
            print(f"치웠다 — {' · '.join(gone)}" if gone else '치울 차가 없다')
            return 0

        pose = _ego_pose(actor, args.vehicle)
        if pose is None:
            return 1
        print(f'자차 ({pose[0]:.2f}, {pose[1]:.2f}, z {pose[3]:.2f}) heading {pose[2]:.1f}°')

        points = _route_points(args, pose)
        if points is None:
            return 1

        x, y, heading = _point_ahead(points, pose, args.ahead)
        print(f'앞차 자리 — 경로 위 {args.ahead:g} m 앞 ({x:.2f}, {y:.2f}) heading {heading:.1f}°')

        _clear_spot(actor, (x, y), keep=(args.vehicle,))
        lead = _spawn(actor, args.lead_id, x, y, heading, z=pose[3])
        if lead is None:
            print('**앞차를 못 만들었다** — 자리가 막혔을 수 있다. --ahead 를 바꿔 다시 할 것')
            return 1
        print(f"앞차가 만들어졌다 — 시뮬레이터가 붙인 id '{lead}'")

        # 스폰 직후에는 물리가 꺼져 있거나 멈춰 있을 수 있다 — 지령을 받으면 굴러가게 만든다.
        _enable(actor, lead, 'SetPause', False)
        _enable(actor, lead, 'SetPhysics', True)

        if args.drive:
            gx, gy, _ = _point_ahead(points, pose, args.ahead + args.goal)
            _drive(actor, lead, (gx, gy), args.limit)
            print(f'앞차 주행 — 목적지 ({gx:.1f}, {gy:.1f})')
            if args.swerve > 0.0:
                # **이상주행을 실제로 만든다.** 가짜 AI 점수와 달리 인지 → 룰 위험도를 진짜로
                # 통과하므로 α 0.8(운영 기본값)에서도 관찰 · 보고가 열린다.
                print(f'  사행 주입 — 세기 {args.swerve:g} · {args.swerve_sec:g} s 씩 '
                      f'{args.swerve_every:g} s 간격으로 {args.swerve_count} 회')
                import time as _time
                for n in range(args.swerve_count):
                    if not _disturb(actor, lead, args.swerve, args.swerve_sec):
                        break
                    print(f'   {n + 1}/{args.swerve_count}')
                    if n + 1 < args.swerve_count:
                        _time.sleep(args.swerve_every)
        else:
            from morai.actor import actor_set_pb2

            _enable(actor, lead, 'SetAI', False)
            try:
                # **기어 P 다.** D 로 두면 크리핑으로 계속 굴러간다 — 2026-09-22 실측에서 '세워 둔' 차가
                # 3 m/s 로 215 m 를 흘러가, 회피(still_sec 3 s) 시험이 성립하지 않았다.
                actor.SetVehicleGear(actor_set_pb2.VehicleGear(
                    actor_info=_actor(lead), gear=GEAR_P), timeout=10.0)
            except Exception:                                   # noqa: BLE001
                pass
            print('앞차 정차(기어 P) — 회피 시험용')
        return 0
    finally:
        channel.close()


if __name__ == '__main__':
    raise SystemExit(main())
