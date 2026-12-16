# -*- coding: utf-8 -*-
"""순찰 코스 위 횡단보도에 보행자를 세운다 — 횡단보도 정지 · 긴급제동 시험용(S15P21A205-165 · 166).

시뮬레이터 참값을 주행에 쓰는 것이 아니라 **시험 상황을 만드는 도구**다. 판단 · 제어는 이 보행자를
LiDAR 로 보고 크기로 사람이라고 가른다(S15P21A205-162).

  python3 ros2/eagleeye_morai_io/scripts/place_pedestrian.py --list                 코스가 지나는 횡단보도 목록
  python3 ros2/eagleeye_morai_io/scripts/place_pedestrian.py --at 616               경로 616 m 횡단보도 한가운데
  python3 ros2/eagleeye_morai_io/scripts/place_pedestrian.py --at 616 --walk        건너가게 한다(반대편까지 걷기)
  python3 ros2/eagleeye_morai_io/scripts/place_pedestrian.py --remove               세워 둔 보행자를 지운다

세우는 자리는 그 횡단보도 폴리곤 가운데에서 **경로 위**로 잡는다 — 자차가 지나갈 자리다.
"""

import argparse
import math
import os
import sys

DEFAULT_ENDPOINT = os.environ.get('EAGLEEYE_MORAI_GRPC') or '127.0.0.1:7789'
DEFAULT_MAP = 'R_KR_PG_K-City'
DEFAULT_LINK = 'A219BS010323'
LABEL = 'eagleeye_test_ped'      # 우리가 세운 것만 지우기 위한 이름표


def _vendor():
    here = os.path.dirname(os.path.abspath(__file__))
    for path in (os.path.join(here, '..', 'eagleeye_morai_io', 'vendor'),
                 os.path.join(here, '..', '..', 'eagleeye_morai_io', 'eagleeye_morai_io', 'vendor')):
        full = os.path.abspath(path)
        if os.path.isdir(full):
            sys.path.insert(0, full)
            return
    raise SystemExit('morai vendor 모듈을 못 찾았다')


def spots(map_name, start_link, mgeo_dir):
    """코스가 지나는 횡단보도 목록 — (경로 위 거리, 가운데 좌표, 폭 방향)."""
    from eagleeye_common.route import DEFAULT_SPACING, build_circuit

    points, info = build_circuit(start_link, map_name=map_name, mgeo_dir=mgeo_dir)
    out = []
    for c in info['crosswalks']:
        mid = int(round((c.s + c.end) / 2.0 / DEFAULT_SPACING)) % len(points)
        nxt = points[(mid + 1) % len(points)]
        heading = math.atan2(nxt[1] - points[mid][1], nxt[0] - points[mid][0])
        out.append((c, points[mid], heading))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--endpoint', default=DEFAULT_ENDPOINT)
    p.add_argument('--map', dest='map_name', default=DEFAULT_MAP)
    p.add_argument('--link', dest='start_link', default=DEFAULT_LINK)
    p.add_argument('--mgeo-dir', default=os.environ.get('EAGLEEYE_MGEO_DIR') or None)
    p.add_argument('--list', action='store_true', help='코스가 지나는 횡단보도만 보여 준다')
    p.add_argument('--at', type=float, help='이 경로 위 거리(m)에 가장 가까운 횡단보도')
    p.add_argument('--model', default='Man1')
    p.add_argument('--name', default='TestPed')
    p.add_argument('--offset', type=float, default=0.0, help='경로 옆으로 이만큼 비켜 세운다 (m, 왼쪽 +)')
    p.add_argument('--walk', action='store_true', help='반대편으로 걸어가게 한다')
    p.add_argument('--speed', type=float, default=1.2, help='걷는 속도 (m/s)')
    p.add_argument('--remove', action='store_true', help='세워 둔 보행자를 지운다')
    args = p.parse_args()

    _vendor()
    import grpc
    from morai.actor import actor_pb2_grpc, actor_spawn_pb2
    from morai.common import enum_pb2, object_identifier_pb2, object_info_pb2, type_pb2

    found = spots(args.map_name, args.start_link, args.mgeo_dir)
    if args.list or (args.at is None and not args.remove):
        print(f'코스가 지나는 횡단보도 {len(found)}곳')
        for c, mid, _ in found:
            print(f'  경로 {c.s:7.1f} ~ {c.end:7.1f} m  ({mid[0]:8.2f}, {mid[1]:9.2f})'
                  f'{"  신호" if c.signal else ""}  {c.idx}')
        return 0

    actor = actor_pb2_grpc.ActorStub(grpc.insecure_channel(args.endpoint))
    target = object_info_pb2.ObjectInfo(
        id=object_identifier_pb2.ObjectIdentifier(value=args.name),
        object_type=enum_pb2.ObjectType.OBJECT_TYPE_PEDESTRIAN)

    if args.remove:
        try:
            actor.DestroyActor(target, timeout=5.0)
            print(f"보행자 '{args.name}' 지웠다")
        except grpc.RpcError as exc:
            print(f'지우기 실패 — {exc.code()} {str(exc.details())[:100]}')
        return 0

    c, mid, heading = min(found, key=lambda item: abs((item[0].s + item[0].end) / 2.0 - args.at))
    # 경로 옆으로 비켜 세울 때는 진행 방향의 왼쪽이 + 다.
    x = mid[0] - math.sin(heading) * args.offset
    y = mid[1] + math.cos(heading) * args.offset
    yaw_deg = math.degrees(heading) + 90.0        # 길을 가로지르는 방향으로 선다

    spawn = actor_spawn_pb2.PedestrianSpawnParam(
        spawn_info=actor_spawn_pb2.ActorSpawnInfo(
            actor_info=target,
            transform=type_pb2.Transform(
                location=type_pb2.Vector3(x=float(x), y=float(y), z=float(mid[2]) + 0.2),
                rotation=type_pb2.Vector3(x=0.0, y=0.0, z=float(yaw_deg))),
            model_name=args.model,
            label=LABEL),
        velocity=float(args.speed) if args.walk else 0.0,
        active_dist=0.0,
        move_dist=0.0,
        start_action=bool(args.walk))
    if args.walk:
        # 길 건너편까지 한 점. 서 있는 시험이면 웨이포인트를 주지 않는다.
        far_x = x - math.sin(heading) * 8.0
        far_y = y + math.cos(heading) * 8.0
        spawn.waypoints.waypoints.append(actor_spawn_pb2.PedestrianWaypoint(
            waypoint=type_pb2.Vector3(x=float(far_x), y=float(far_y), z=float(mid[2]) + 0.2),
            pause_time=0.0, speed=float(args.speed)))

    try:
        actor.SpawnPedestrian(spawn, timeout=10.0)
    except grpc.RpcError as exc:
        print(f'소환 실패 — {exc.code()} {str(exc.details())[:140]}')
        return 1
    print(f"보행자 '{args.name}'({args.model}) — 횡단보도 {c.idx} 경로 {c.s:.0f} m · "
          f'({x:.2f}, {y:.2f}) · {"걷는다" if args.walk else "서 있다"}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
