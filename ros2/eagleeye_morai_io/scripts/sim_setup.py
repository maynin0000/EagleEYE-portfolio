# -*- coding: utf-8 -*-
"""시뮬레이터를 gRPC 로 세운다 — 맵 · 차량 · 센서 · 연결. 사람이 MORAI 화면을 만지지 않는다(S15P21A205-169).

  python3 ros2/eagleeye_morai_io/scripts/sim_setup.py --map R_KR_PG_KIAPI
  python3 ros2/eagleeye_morai_io/scripts/sim_setup.py --map R_KR_PG_K-City --vehicle 2021_Hyundai_GV70_Sensor
  python3 ros2/eagleeye_morai_io/scripts/sim_setup.py --connect-only          맵은 그대로, 센서만 다시 붙인다
  python3 ros2/eagleeye_morai_io/scripts/sim_setup.py --bridge 70.12.246.202  센서를 다른 기계로 보낸다(2대 구성)
  python3 ros2/eagleeye_morai_io/scripts/sim_setup.py --keep-network          네트워크 설정은 손대지 않는다
  python3 ros2/eagleeye_morai_io/scripts/sim_setup.py --list                  맵 · 차량 · 센서 파일 목록

실측으로 알아낸 순서다(2026-09-16) —

  1. Pause → Stop 없이 Start 를 부르면 'load world failed' 로 거절된다
  2. 차량을 바꾸면 **센서 설정이 통째로 지워진다.** 그 차량의 센서 파일을 다시 걸어야 한다
  3. 연결만 켜도 센서는 발행되지 않는다. LoadSensorFile 을 한 번 더 걸어야 산다
  4. SetVehicleNetwork 는 ip_settings 를 비우면 'Set NetworkIPConfig failed' 다
  5. **붙어 있는데 SetVehicleNetwork 를 다시 부르면 제어가 깎인다** — 전속 10 초에 88 km/h 가
     6.6 km/h 로 떨어졌다. 그래서 센서가 안 들어올 때만 부른다(--connect-only)
  6. **브리지 주소는 센서 브리지가 도는 기계다.** 시뮬과 제어를 두 기계로 가르면 127.0.0.1 이
     아니다 — 그대로 보내면 MORAI 에 걸어 둔 원격 주소를 로컬로 덮어쓴다(--bridge · EAGLEEYE_BRIDGE).
     이미 화면에서 맞춰 뒀으면 --keep-network 로 건드리지 않는다

자차 AI 끄기 · 제어권 · 기어는 morai_io_node 가 뜰 때 건다(SimBootstrap.prepare).
"""

import argparse
import os
import sys
import time

DEFAULT_ENDPOINT = os.environ.get('EAGLEEYE_MORAI_GRPC') or '127.0.0.1:7789'
DEFAULT_MAP = 'R_KR_PG_KIAPI'
DEFAULT_VEHICLE = '2021_Hyundai_GV70_Sensor'
# 센서가 붙을 곳 = **우리 센서 브리지가 도는 기계**다. 시뮬과 제어를 두 기계로 가르면
# 127.0.0.1 이 아니다 — 그대로 보내면 MORAI 에 걸어 둔 원격 주소를 로컬로 덮어쓴다.
DEFAULT_BRIDGE = os.environ.get('EAGLEEYE_BRIDGE') or '127.0.0.1:9090'


def _vendor():
    here = os.path.dirname(os.path.abspath(__file__))
    for path in (os.path.join(here, '..', 'eagleeye_morai_io', 'vendor'),
                 os.path.join(here, '..', '..', 'eagleeye_morai_io', 'eagleeye_morai_io', 'vendor')):
        full = os.path.abspath(path)
        if os.path.isdir(full):
            sys.path.insert(0, full)
            return
    raise SystemExit('morai vendor 모듈을 못 찾았다')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--endpoint', default=DEFAULT_ENDPOINT)
    p.add_argument('--map', dest='map_name', default=DEFAULT_MAP)
    p.add_argument('--vehicle', default=DEFAULT_VEHICLE)
    p.add_argument('--sensor-file', default='', help="비우면 'SensorInfo_<차량>' 을 쓴다")
    p.add_argument('--bridge', default=DEFAULT_BRIDGE,
                   help='센서를 받을 브리지 주소 <IP>[:포트]. 비우면 EAGLEEYE_BRIDGE, 그것도 없으면 127.0.0.1:9090')
    p.add_argument('--keep-network', action='store_true',
                   help='네트워크 설정을 건드리지 않는다 — MORAI 화면에서 이미 맞춰 둔 주소를 지키고 싶을 때')
    p.add_argument('--connect-only', action='store_true', help='맵 · 차량은 그대로 두고 센서만 다시 붙인다')
    p.add_argument('--ego-label', dest='ego_label', default='',
                   help="시뮬 화면에 보이는 자차 이름 (예: police). 액터 id 는 'Ego' 그대로 둔다")
    p.add_argument('--list', action='store_true', help='맵 · 차량 목록만 보여 준다')
    args = p.parse_args()

    _vendor()
    import grpc
    from google.protobuf import empty_pb2, wrappers_pb2
    from morai.actor import actor_enum_pb2 as ae
    from morai.actor import actor_network_pb2 as an
    from morai.actor import actor_pb2_grpc, actor_set_pb2
    from morai.common import enum_pb2, object_identifier_pb2, object_info_pb2
    from morai.sensor import sensor_pb2_grpc
    from morai.simulation import simulation_pb2_grpc, start_param_pb2
    from morai.simulator import category_obstacles_pb2, simulator_pb2_grpc

    channel = grpc.insecure_channel(args.endpoint)
    sim = simulation_pb2_grpc.SimulationStub(channel)
    actor = actor_pb2_grpc.ActorStub(channel)
    sensor = sensor_pb2_grpc.SensorStub(channel)
    tor = simulator_pb2_grpc.SimulatorStub(channel)
    target = object_info_pb2.ObjectInfo(id=object_identifier_pb2.ObjectIdentifier(value='Ego'),
                                        object_type=enum_pb2.ObjectType.OBJECT_TYPE_VEHICLE)

    if args.list:
        maps = tor.GetAvailableMaps(empty_pb2.Empty(), timeout=15.0)
        print('맵 —', ' · '.join(next(iter(maps.ListFields()))[1]))
        cars = tor.GetAvailableObject(category_obstacles_pb2.CategoryObstacles(vehicle=True), timeout=15.0)
        for field, value in cars.ListFields():
            if field.name == 'ego_vehicle':
                print('차량 —', ' · '.join(value))
        return 0

    sensor_file = args.sensor_file or f'SensorInfo_{args.vehicle}'

    if not args.connect_only:
        print(f'맵 {args.map_name} · 차량 {args.vehicle}')
        for label, call in (('Pause', lambda: sim.Pause(empty_pb2.Empty(), timeout=10.0)),
                            ('Stop', lambda: sim.Stop(empty_pb2.Empty(), timeout=30.0))):
            try:
                call()
            except grpc.RpcError as exc:
                print(f'  {label} 실패 — {exc.code()}')
            time.sleep(2.0)

        param = start_param_pb2.StartParam()
        param.map_and_vehicle.map_name = args.map_name
        param.map_and_vehicle.ego_vehicle_model = args.vehicle
        if args.ego_label:
            # **id 는 'Ego' 로 못박고 이름표만 바꾼다.** gRPC Start 로 띄우면 액터 id 가
            # ego_setting.ego_id 가 된다(eagleeye_scenario/runtime/runner.py 실측). 우리 노드 ·
            # 도구가 전부 'Ego' 로 자차를 찾으므로 id 를 바꾸면 제어가 끊긴다.
            param.ego_setting.ego_id = 'Ego'
            param.ego_setting.label = args.ego_label
        try:
            res = sim.Start(param, timeout=120.0)
        except grpc.RpcError as exc:
            print(f'  맵 전환 실패 — {exc.code()} {str(exc.details())[:120]}')
            return 1
        if 'failed' in str(res).lower():
            print(f'  맵 전환 거절 — {str(res).strip()}')
            return 1
        print('  맵 전환 완료')
        time.sleep(8.0)

    try:
        sensor.LoadSensorFile(wrappers_pb2.StringValue(value=sensor_file), timeout=30.0)
        got = sensor.GetSensorInfos(target, timeout=10.0)
        print(f"센서 파일 '{sensor_file}' — 센서 {len(got.values)}개")
    except grpc.RpcError as exc:
        print(f'  센서 파일 실패 — {exc.code()} {str(exc.details())[:120]}')

    if args.keep_network:
        print('네트워크 설정은 건드리지 않는다(--keep-network)')
        print('끝 — 이제 morai_io.sh · decision.sh · control.sh 를 띄우면 된다')
        return 0

    bridge_ip, _, bridge_port = args.bridge.partition(':')
    bridge_port = bridge_port or '9090'
    setting = actor.GetVehicleNetworkSetting(target, timeout=10.0)
    kinds = ae.NetworkItemType
    items = [an.NetworkItem(type=kinds.NETWORK_ITEM_TYPE_HOST_IP, value=bridge_ip),
             an.NetworkItem(type=kinds.NETWORK_ITEM_TYPE_BRIDGE_IP, value=bridge_ip),
             an.NetworkItem(type=kinds.NETWORK_ITEM_TYPE_HOST_PORT, value=bridge_port),
             an.NetworkItem(type=kinds.NETWORK_ITEM_TYPE_BRIDGE_PORT, value=bridge_port)]
    done = 0
    for connect in (ae.NetworkConnetType.NETWORK_CONNECT_TYPE_EGO,
                    ae.NetworkConnetType.NETWORK_CONNECT_TYPE_PUBSUB,
                    ae.NetworkConnetType.NETWORK_CONNECT_TYPE_SIM):
        try:
            actor.SetVehicleNetwork(actor_set_pb2.NetworkConfig(
                actor_info=target, enabled=True, comm_type=setting.comm_type, frame_rate=30,
                protocol_settings=setting,
                ip_settings=[an.NetworkIpSetting(connect_type=connect, items=items)]), timeout=20.0)
            done += 1
        except grpc.RpcError as exc:
            print(f'  연결 실패 {ae.NetworkConnetType.Name(connect)} — {exc.code()}')
        time.sleep(1.5)
    print(f'센서 연결 {done}/3 — {bridge_ip}:{bridge_port}')

    # 연결을 켠 뒤 센서 파일을 한 번 더 건다 — 이걸 빼면 붙기만 하고 발행이 안 산다.
    try:
        sensor.LoadSensorFile(wrappers_pb2.StringValue(value=sensor_file), timeout=30.0)
        print('센서 발행 재개 요청')
    except grpc.RpcError as exc:
        print(f'  센서 파일 재적용 실패 — {exc.code()}')

    print('끝 — 이제 morai_io.sh · decision.sh · control.sh 를 띄우면 된다')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
