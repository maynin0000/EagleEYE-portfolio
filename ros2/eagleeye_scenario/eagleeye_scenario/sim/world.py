# -*- coding: utf-8 -*-
"""시뮬레이터 조작 — 기동 · 차량 배치 · 센서 · 환경 · 이상주행 주입.

전부 `SimClient` 를 통해 gRPC 로 나간다. 여기 있는 값과 순서는 2026-09-14 에
실제 시뮬레이터에 붙여 확인한 것이다 (`test/probe_gates.py`).
"""
from __future__ import annotations

import collections
import io
import json
import math
import os
import time

from .client import ACTOR, ENV_SVC, INFRA, SENSOR, SIM, SimClient, SimError, xy_of, z_of

from ..paths import find_upwards

# ── 차량 모델 ──────────────────────────────────────────────
#
# **PATROL 과 SUSPECT 는 서로 다른 계열이어야 한다.**
#   PATROL  ego 차량. 센서를 붙일 수 있는 `_Sensor` 모델을 쓴다
#   SUSPECT surround_vehicle 목록의 모델. GV70 계열은 ego 전용이라
#           SpawnVehicle 이 NOT_FOUND_OPTION_NAME 으로 거부한다 (실측)
#
# 모델 이름 자체가 없으면 DATA_DOES_NOT_EXIST 라 오류가 갈린다. 이 둘을 구분하면
# "모르는 모델" 인지 "ego 전용 모델" 인지 알 수 있다.
PATROL_MODEL = '2021_Hyundai_GV70_Sensor'
SUSPECT_MODEL = '2021_Hyundai_G80'

# NPC 기본 색. 관리 페이지에서 고르지 않았을 때 쓴다 — 지금까지의 파랑 그대로다.
# 고를 수 있는 색은 `runtime/config.py:NPC_COLORS` 에 있다.
NPC_COLOR = {'r': 40, 'g': 120, 'b': 220, 'a': 255}

GEAR_D = 'GEAR_MODE_D'
GEAR_P = 'GEAR_MODE_P'

# sensor_revise.json 의 (리스트 이름, 센서 타입 enum, 설정 블록 키)
#
# 세 번째가 센서별 설정이 들어 있는 키다. UDP 포트·주기가 거기 있고, 캡처가
# 그것을 쓴다 (`capture/`).
SENSOR_LISTS = [
    ('cameraList', 'SENSOR_TYPE_CAMERA', 'cc'),
    ('Lidar3DList', 'SENSOR_TYPE_LIDAR3D', 'lc'),
    ('Lidar2DList', 'SENSOR_TYPE_LIDAR2D', 'lc'),
    ('GPSList', 'SENSOR_TYPE_GPS', 'gc'),
    ('IMUList', 'SENSOR_TYPE_IMU', 'ic'),
    ('RadarList', 'SENSOR_TYPE_RADAR', 'rc'),
    ('UltrasonicList', 'SENSOR_TYPE_ULTRASONIC', 'uc'),
]

# AI 파트가 쓰는 센서. `ai/docs/AI_협업_구조_및_ERD_연동_결정.md` §2 —
# "Camera + 3D LiDAR + GPS/IMU + MGeo 를 필수로 사용한다. 2D LiDAR 와 Radar 는
# 사용하지 않는다" (2026-09-14 갱신).
#
# **Radar 를 뺀 것이 운용을 바꾼다.** 레이더는 UDP 가 아니라 rosbridge 로 와서
# MORAI 에서 사람이 Disconnect -> Connect 를 눌러야 붙었다. 빠지면서 run 한 번에
# 사람 손이 필요 없어졌다.
CAPTURE_TYPES = (
    'SENSOR_TYPE_CAMERA',
    'SENSOR_TYPE_LIDAR3D',
    'SENSOR_TYPE_GPS',
    'SENSOR_TYPE_IMU',
)


def vec3(xyz):
    return {'x': float(xyz[0]), 'y': float(xyz[1]), 'z': float(xyz[2])}


# ── 기동 ───────────────────────────────────────────────────
def start_simulation(sim: SimClient, map_name, patrol_id, position, heading_deg,
                     model=PATROL_MODEL, sensor_setting_name='', timeout=180.0,
                     log=print):
    """맵을 로드하고 PATROL 을 만든다. 맵 로딩이 오래 걸린다.

    응답이 늦어 DEADLINE_EXCEEDED 가 나도 로딩이 진행 중일 수 있으므로,
    차량이 실제로 나타나는지로 판정한다.
    """
    body = {
        'map_and_vehicle': {'map_name': map_name, 'ego_vehicle_model': model},
        'ego_setting': {'ego_id': str(patrol_id), 'label': 'PATROL',
                        'client_key': sim.key},
        'ego_transform': {'location': vec3(position),
                          'rotation': {'x': 0.0, 'y': 0.0, 'z': float(heading_deg)}},
        'mode': {'type': 'SYNC_MODE_TYPE_UNSPECIFIED', 'tick_period': 0},
        'simulation_settings': {'morai_scenario_filename': '',
                                'sensor_setting_filename': sensor_setting_name},
        'client_key': sim.key,
    }
    try:
        sim.call(SIM + 'Start', body, timeout=timeout)
    except SimError as exc:
        if 'DEADLINE_EXCEEDED' not in str(exc):
            raise
        log('Start 응답이 늦다. 차량 등장 여부로 판정한다')
    return wait_for(sim, patrol_id, 'PATROL', timeout, log=log)


def stop_simulation(sim: SimClient, log=print, timeout=60.0):
    """시뮬레이션을 내린다 — 씬이 정리되고 Ego 도 사라진다.

    **맵을 바꾸는 마지막 수단이다.** 이미 떠 있는 시뮬에 다른 맵으로
    `Simulation/Start` 를 보내도 바뀌지 않는 빌드가 있어서, 확인해 보고 안
    바뀌었을 때만 내렸다 올린다 (`runner._start_simulation`).
    """
    ok = sim.soft(SIM + 'Stop', {'value': sim.key}, timeout=timeout) is not None
    if not ok:
        log('Simulation/Stop 이 거부됐다')
    return ok


def resume(sim: SimClient, log=print):
    """시뮬레이션을 진행 상태로 만든다.

    **맵 로드를 건너뛸 때 반드시 부른다.** `Simulation/Start` 는 이 일을 함께
    하지만, 이미 떠 있는 시뮬에 붙을 때는 아무도 하지 않는다. 정지 상태면
    물리가 진행되지 않아 기어도 스로틀도 의미가 없다 — 차가 그냥 서 있고
    로그에는 아무 단서도 안 남는다(실측).
    """
    ok = sim.soft(SIM + 'Resume', {}) is not None
    if not ok:
        log('Simulation/Resume 이 거부됐다. 시뮬레이터가 정지 상태면 차가 안 움직인다')
    return ok


def wait_for(sim: SimClient, vid, label, limit, log=print):
    """차량이 상태 목록에 나타날 때까지 기다린다. 로딩 중에는 조회 자체가 느리다."""
    deadline = time.time() + limit
    while time.time() < deadline:
        try:
            state = sim.states(timeout=10.0).get(str(vid))
        except Exception:                       # noqa: BLE001 — 로딩 중 실패는 정상
            state = None
        if state:
            return state
        time.sleep(1.0)
    raise SimError('%s(id=%s) 가 %.0f초 안에 나타나지 않았다' % (label, vid, limit))


def spawn_suspect(sim: SimClient, suspect_id, position, heading_deg,
                  model=SUSPECT_MODEL, clear_radius=6.0, timeout=60.0, log=print):
    """SUSPECT 를 만든다. 스폰을 막는 액터가 있으면 먼저 지운다.

    실측에서 겪은 것들을 미리 막는다.
      · 같은 id 가 남아 있으면 Unknown error
      · 스폰 지점에 다른 액터가 있으면 NOT_CREATE_OBJECT

    **id 가 지켜지는 조건은 `client_key` 를 같이 보내는 것이다** (2026-09-15 실측).
    빼면 시뮬레이터가 0, 1, 2… 를 제멋대로 매긴다. `multi_ego` 와는 무관하다.

        client_key 있음 -> 요청한 id 그대로
        client_key 없음 -> 시뮬레이터가 매긴 번호

    `sim.actor()` 가 키를 항상 넣으므로 여기서는 요청 id 를 믿어도 된다. NPC 를
    추가할 때도 같은 규칙을 지킬 것 — 어기면 SUSPECT 와 번호가 뒤섞이고,
    주변 객체 목록에서 자기 자신을 못 걸러 제 앞에 장애물이 있다고 판단한다.
    """
    blockers = []
    for vid, state in sim.states().items():
        if vid == str(suspect_id):
            blockers.append(vid)
        elif math.dist(xy_of(state), (position[0], position[1])) < clear_radius:
            blockers.append(vid)
    for vid in blockers:
        log('스폰을 막는 액터 %s 를 지운다' % vid)
        sim.soft(ACTOR + 'DestroyActor', sim.actor(vid), timeout=timeout)
    if blockers:
        time.sleep(1.0)

    sim.call(ACTOR + 'SpawnVehicle', {
        'spawn_info': {
            'actor_info': sim.actor(suspect_id),
            'transform': {'location': vec3(position),
                          'rotation': {'x': 0.0, 'y': 0.0, 'z': float(heading_deg)}},
            'model_name': model,
            'label': 'SUSPECT',
            'is_multi_object_one_mode': False,
            'color': {'r': 200, 'g': 40, 'b': 40, 'a': 255},
        },
        'velocity': 0.0,
        'pause': False,
        # true = 외부에서 제어하는 두 번째 Ego, false = 시뮬레이터가 모는 NPC
        'multi_ego': True,
    }, timeout=timeout)
    return wait_for(sim, suspect_id, 'SUSPECT', max(timeout, 30.0), log=log)


def spawn_npc(sim: SimClient, vid, position, heading_deg, model=SUSPECT_MODEL,
              color=None, timeout=30.0):
    """주변 교통용 NPC 를 만든다.

    `multi_ego=False` 로 띄우면 시뮬레이터가 몰 수 있는 NPC 가 된다. SUSPECT 와
    같은 surround_vehicle 모델을 쓴다 — GV70 계열은 ego 전용이라 거부된다.

    **`sim.actor()` 로만 만든다.** client_key 를 빼면 시뮬레이터가 0, 1, 2… 를
    매겨 PATROL·SUSPECT 와 겹친다 (2026-09-15 실측).

    차종과 색은 관리 페이지에서 NPC 마다 고른다. 무엇을 고를 수 있는지는
    `runtime/config.py` 의 표이고, **이 계층은 이름을 모른다** — 받은 것을 그대로
    보낸다. 안 주면 지금까지와 같은 차(기본 모델 · 파랑)가 뜬다.
    """
    return sim.call(ACTOR + 'SpawnVehicle', {
        'spawn_info': {
            'actor_info': sim.actor(vid),
            'transform': {'location': vec3(position),
                          'rotation': {'x': 0.0, 'y': 0.0, 'z': float(heading_deg)}},
            'model_name': model,
            'label': vid,
            'is_multi_object_one_mode': False,
            'color': color or dict(NPC_COLOR),
        },
        'velocity': 0.0,
        'pause': False,
        'multi_ego': False,
    }, timeout=timeout)


def spawn_multi_ego(sim: SimClient, vid, position, heading_deg,
                    model=SUSPECT_MODEL, color=None, timeout=30.0):
    """**밖에서 제어하는** 차를 띄운다 — 동행 차량 (`runtime/escorts.py`).

    `multi_ego=True` 가 SUSPECT 와 같고, 다른 것 하나는 **막은 액터를 지우지
    않는다**는 것이다. `spawn_suspect` 는 반경 6 m 를 치우는데, 동행 차량은
    정의상 다른 차 옆에 서므로 그대로 쓰면 **SUSPECT 나 먼저 놓은 동행 차량을
    지운다.**

    막혀 있으면 `SpawnVehicle` 이 성공을 돌려주고도 차를 안 만든다 (머리말).
    그래서 부르는 쪽이 **액터 목록으로** 확인해야 한다 — 여기서는 보내기만 한다.
    """
    return sim.call(ACTOR + 'SpawnVehicle', {
        'spawn_info': {
            'actor_info': sim.actor(vid),
            'transform': {'location': vec3(position),
                          'rotation': {'x': 0.0, 'y': 0.0, 'z': float(heading_deg)}},
            'model_name': model,
            'label': vid,
            'is_multi_object_one_mode': False,
            'color': color or dict(NPC_COLOR),
        },
        'velocity': 0.0,
        'pause': False,
        # true = 외부에서 제어하는 Ego. 이 한 줄이 NPC 와 갈리는 곳이다.
        'multi_ego': True,
    }, timeout=timeout)


def set_ai(sim: SimClient, vid, on=True):
    """시뮬레이터 내장 주행 AI 를 켜고 끈다.

    **Ego 에는 거부되지만 NPC 에는 먹는다** (2026-09-15 실측). 켜면 링크 제한속도로
    달리고, 끄면 그 자리에 선다. 실패해도 예외를 올리지 않는다.
    """
    return sim.soft(ACTOR + 'SetAI',
                    {'actor_info': sim.actor(vid), 'enable': bool(on)})


def set_destination(sim: SimClient, vid, xy, decision_range=5.0):
    """NPC 의 목적지. 내장 AI 가 여기까지 몬다.

    **도착 여부는 이쪽에서 알려 주지 않는다.** `vehicle_state.is_pass_des_pos` 는
    목적지 4.7 m 앞에서도 False 였고 `remaining_link_count` 는 출발 직후 0 이 된다.
    도착 판정은 좌표로 한다 (`runtime/npc.py`).
    """
    return sim.soft(ACTOR + 'SetVehicleDestination', {
        'actor_info': sim.actor(vid),
        'decision_range': float(decision_range),
        'position': {'x': float(xy[0]), 'y': float(xy[1]), 'z': 0.0},
    })


def route_request(sim: SimClient, vid, link_ids, decision_range=5.0):
    """`SetVehicleRoute` 요청 본문. 밟을 링크가 없으면 None.

    **따로 떼어 둔 것은 시험이 디스크립터와 대조하기 위해서다**
    (`test/test_npc_route.py`). 아래 실수는 시뮬레이터에 닿기도 전에
    직렬화에서 깨졌고, `soft()` 가 그 예외를 삼켜 아무 데도 안 남았다.
    센서 부착이 똑같이 당했다 (`test/test_sensor_attach.py` 머리말).
    """
    links = [str(v) for v in (link_ids or []) if v]
    if not links:
        return None
    return {
        'actor_info': sim.actor(vid),
        'decision_range': float(decision_range),
        # **`LinkInfo` 메시지 목록이지 문자열 목록이 아니다** (아래 머리말).
        #
        # `waypoint_idx` 는 비워 둔다 (= 0). 링크 **안의** 어디서 시작하고
        # 끝나는지를 뜻하는 것으로 보이는데, 차는 링크 중간에서 출발한다
        # (`runtime/app._route_npc`). 0 이면 링크 머리로 되돌아가려 하는지,
        # 아니면 무시되는지가 아직 실측 전이다 — `--route` 가 거기까지 본다.
        'links': [{'id': {'value': lid}} for lid in links],
    }


def set_route(sim: SimClient, vid, link_ids, decision_range=5.0):
    """NPC 가 **어느 링크를 밟을지** 정한다. 먹었으면 참.

    `SetVehicleDestination` 은 좌표만 주고 경로는 시뮬레이터가 짠다 — 그래서
    **어디로 갈지 우리가 모르고, run 마다 다른 길로 간다.** 관리 페이지에서
    경유점을 찍어 놓은 NPC 와 대량 수집의 NPC 가 둘 다 이것을 쓴다.

    **2026-09-25 까지 이 RPC 는 한 번도 나간 적이 없다.** 링크를 문자열 목록으로
    보내고 있었는데 디스크립터는 이렇다 —

        VehicleRoute.links : repeated morai_sim_api.map.LinkInfo
        LinkInfo           : { id: {value: "A219AR140001"}, waypoint_idx: int32 }

    그래서 `ParseDict` 가 "LinkInfo has no field named A" 로 깨졌고, `soft` 가
    그 예외를 삼켜 **`routed=False` 만 남았다.** 기록에 남은 NPC 209대 중 링크
    목록을 받은 107대가 전부 그랬다 — 즉 대량 수집이 "경로를 우리가 쥔다" 고
    적어 둔 차가 한 대도 그러지 못했고, 전부 목적지 방식으로 떨어져 있었다.
    디스크립터는 레포 안 파일이라 이 대조는 **시뮬레이터 없이** 된다.

    **여기까지가 실측이고, 그 다음은 아직 아니다.** 요청이 이제 나가기는 하나
    시뮬레이터가 이 경로를 실제로 끝까지 따라가는지는 `test/probe_npc.py --route`
    로 확인한다. 그래서 여전히 `soft` 로 부르고 **먹었는지를 돌려준다** — 부르는
    쪽이 목적지 방식으로 되돌아갈 수 있어야 한다 (`runtime/npc.py`).

    `soft` 는 성공해도 빈 dict 를 줄 수 있으므로 `is not None` 으로 가린다.
    """
    body = route_request(sim, vid, link_ids, decision_range)
    if body is None:
        return False
    return sim.soft(ACTOR + 'SetVehicleRoute', body) is not None


# `SetVehicleDynamicsSpeedLimit.speed_limit` 의 단위는 **m/s 다** (2026-09-24
# 실측, `test/probe_npc.py --cruise`). 디스크립터가 말해 주지 않아 전에는 km/h 로
# 보냈고, 그래서 40 을 걸면 144 km/h 가 되어 **아무 제한도 걸리지 않았다** —
# 내장 AI 가 링크 제한속도로 몰았고 건 값은 기록에만 남았다.
SPEED_LIMIT_KMH_PER_UNIT = 3.6


def set_speed_limit(sim: SimClient, vid, kmh):
    """NPC 의 최고 속도를 제한한다 [km/h]. 먹었으면 참. None 이면 해제.

    **받는 값은 km/h 이고 보내는 값은 m/s 다.** 설정·화면·`meta.json` 이 전부
    km/h 라 여기서만 바꾼다 — 부르는 쪽마다 나누면 한 군데를 빠뜨렸을 때
    그 NPC 만 3.6배 빠른 채로 조용히 달린다.

    놔두면 내장 AI 는 **링크 제한속도 가까이** 몬다 (2026-09-24 실측 —
    `A219AR140001` 47.9 km/h · `A219AR140071` 60.0 km/h). 주변 트래픽을
    흉내내려면 SUSPECT 목표 속도에 맞춰야 한다 — 앞차가 더 느리면 뒤에서
    따라오던 차가 들이받고, 뒤차가 더 빠르면 run 중에 추월해 지나간다.

    **건 값보다 0.9 km/h 쯤 낮게 달린다** (25·35·45 셋 다 같은 폭). 내장 AI 가
    상한에 딱 붙지 않는 것으로, 자리 배치가 이 정도 차이에 기대면 안 된다.

    건 값이 AI 가 내던 속도보다 높으면 **아무 일도 일어나지 않는다.** 제한이지
    목표가 아니다 — 60 을 걸어도 그 링크에서 48 이 한계면 48 로 달린다.
    """
    if kmh is None:
        return sim.soft(ACTOR + 'SetVehicleDynamicsSpeedLimit', {
            'actor_info': sim.actor(vid),
            'speed_limiter': False, 'speed_limit': 0.0, 'reset': True,
        }) is not None
    return sim.soft(ACTOR + 'SetVehicleDynamicsSpeedLimit', {
        'actor_info': sim.actor(vid), 'speed_limiter': True,
        'speed_limit': float(kmh) / SPEED_LIMIT_KMH_PER_UNIT, 'reset': False,
    }) is not None


def activate(sim: SimClient, vid, log=print):
    """지령을 받으면 굴러가는 상태로 만든다.

    스폰 직후 차량은 물리가 꺼져 있거나 일시정지 상태일 수 있다. 그 상태에서는
    제어 명령이 도달해도 움직이지 않는다 — 브레이크등도 안 켜지고 그냥 서 있다.

    `SetAI` 는 이 빌드에서 Unknown error 로 거부된다. 실측에서 내장 AI 가
    개입하지 않는 것을 확인했으므로 무시해도 되는 경고다.
    """
    for rpc, body in (('SetPause', {'enable': False}),
                      ('SetPhysics', {'enable': True}),
                      ('SetAI', {'enable': False})):
        sim.soft(ACTOR + rpc, {'actor_info': sim.actor(vid), **body})
    sim.soft(ACTOR + 'SetVehicleGear',
             {'actor_info': sim.actor(vid), 'gear': GEAR_D})


def place(sim: SimClient, vid, position, heading_deg):
    """차량을 옮긴다. 지면 고도를 넘겨야 떨어지거나 파묻히지 않는다."""
    return sim.soft(ACTOR + 'SetTransform', {
        'actor_info': sim.actor(vid),
        'transform': {'location': vec3(position),
                      'rotation': {'x': 0.0, 'y': 0.0, 'z': float(heading_deg)}},
    })


def release(sim: SimClient, vid):
    """기어 P 로 두어 차가 굴러가지 않게 한다."""
    sim.soft(ACTOR + 'SetVehicleGear',
             {'actor_info': sim.actor(vid), 'gear': GEAR_P})


def destroy_ours(sim: SimClient):
    """이 client_key 로 만든 액터를 지운다.

    주의 — `GetAllActorsState` 는 client_key 를 넣어도 **걸러 주지 않는다**(실측).
    DestroyAllActors 가 실제로 키로 거르는지는 파괴적이라 확인하지 않았다.
    확실하게 우리 것만 지우려면 `DestroyActor` 를 id 로 부르는 쪽을 쓴다.
    """
    return sim.soft(ACTOR + 'DestroyAllActors', {'value': sim.key})


def destroy(sim: SimClient, vid):
    """id 로 한 대만 지운다. 무엇을 지우는지 확실하다."""
    return sim.soft(ACTOR + 'DestroyActor', sim.actor(vid))


# ── 제어 ───────────────────────────────────────────────────
def control(sim: SimClient, vid, throttle=0.0, brake=0.0, steer_rad=0.0,
            timeout=0.3):
    """gRPC 제어. 종방향은 THROTTLE 만 먹는다 (SPEED · ACCELERATION 은 무시된다).

    `steer` 는 조향각(rad) 이고 양수가 좌측이다. ROS 2 의 `front_steer`(-1~1
    정규화) 와 규약이 다르다 — 두 전송을 섞어 쓸 때 가장 틀리기 쉬운 곳이다.
    """
    return sim.soft(ACTOR + 'ControlVehicle', {
        'actor_info': sim.actor(vid),
        'long_cmd_type': 'LONG_CMD_TYPE_THROTTLE',
        'throttle': float(max(0.0, min(1.0, throttle))),
        'brake': float(max(0.0, min(1.0, brake))),
        'steer': float(steer_rad),
    }, timeout=timeout)


def vehicle_spec(sim: SimClient, vid):
    """축거·전장·최대조향각을 시뮬레이터에서 읽는다.

    **베껴 적으면 조용히 틀린다.** max_steering 을 36.25(실제 30.985)로 두어
    요구 조향의 85.5% 만 나간 적이 있다 (2026-09-11).

    차량마다 값이 다르다. 2026-09-14 실측 —

        GV70 (ego)    축거 2.845 · 전장 4.667 · 최대조향 35.577
        G80 (surround) 축거 3.010 · 전장 4.995 · 최대조향 32.140

    SUSPECT 는 G80 이라 PATROL 과 제원이 다르다. 한쪽 값을 양쪽에 쓰면 안 된다.
    """
    spec = sim.soft(ACTOR + 'GetVehicleSpec', sim.actor(vid))
    if not spec:
        return None
    out = {}
    for src, dst in (('wheel_base', 'wheelbase'),
                     ('length', 'vehicle_length'),
                     ('max_steering_angle', 'max_steering')):
        if spec.get(src):          # 0 이나 없는 값은 신뢰하지 않는다
            out[dst] = float(spec[src])
    return out or None


# ── 환경 ───────────────────────────────────────────────────
def set_environment(sim: SimClient, weather, hour, log=print):
    """날씨와 시간을 적용하고 **되읽어** 돌려준다.

    지시가 씹혔을 때 run 메타가 거짓말하지 않도록 Get* 으로 확인한다.
    enum 이름은 `WEATHER_TYPE_SUNNY` 다 — `WEATHER_` 접두사가 아니다.
    """
    sim.soft(ENV_SVC + 'SetWeather', {'type': weather, 'instantly': True})
    sim.soft(ENV_SVC + 'SetTime',
             {'hour': int(hour), 'data_only': False, 'instantly': True})
    time.sleep(0.3)
    got_weather = (sim.soft(ENV_SVC + 'GetWeather') or {}).get('type')
    got_hour = (sim.soft(ENV_SVC + 'GetTime') or {}).get('hour')
    applied = {'weather': got_weather, 'hour': got_hour}
    if got_weather != weather or int(got_hour or -1) != int(hour):
        log('환경이 지시대로 적용되지 않았다 — 보냄 %s/%s · 되읽음 %s/%s'
            % (weather, hour, got_weather, got_hour))
    return applied


# ── 신호등 ─────────────────────────────────────────────────
#
# 색은 **비트 조합**이다(`ros2/eagleeye_morai_io/reference/부록-gRPC-API.md` §6).
# 적색과 좌회전 녹색이 같이 켜지므로 색 하나로는 적을 수 없다. 비트 값은
# `eagleeye_common.traffic_light` · `eagleeye_msgs/TrafficLight` 와 같은 값이다 —
# 이 패키지는 그 둘에 의존하지 않으므로 여기 다시 적는다.
#
# **요청의 enum 에는 숫자를 그대로 넣는다.** json_format 이 받는다. 이름에 없는
# 조합(17 같은 것)도 숫자로는 실린다. 반대로 **응답은 이름으로 온다** — 그래서
# 읽을 때 `tl_bits` 로 되번역한다.
TL_RED, TL_YELLOW, TL_GREEN, TL_LEFT = 1, 4, 16, 32

# 신호 상태를 읽을 때 쓰는 타임아웃(초). **기본 5초를 쓰면 안 된다** — 시뮬레이터가
# 멎었을 때 한 호출이 5초씩 `SimClient` 의 락을 쥐고, 그동안 30 Hz 주행 명령이
# 통째로 막힌다. `morai_io_node` 의 신호 조회도 같은 까닭으로 0.1초를 쓴다.
TL_READ_TIMEOUT = 0.2

# 디스크립터(morai.desc) 의 TrafficLightColor 를 그대로 옮긴 것이다.
TL_COLOR_BITS = {
    'TL_COLOR_UNSPECIFIED': 0,
    'TL_COLOR_R': 1, 'TL_COLOR_Y': 4, 'TL_COLOR_SG': 16, 'TL_COLOR_LG': 32,
    'TL_COLOR_RG': 64, 'TL_COLOR_UTG': 128, 'TL_COLOR_ULG': 256,
    'TL_COLOR_URG': 512, 'TL_COLOR_LLG': 1024, 'TL_COLOR_LRG': 2048,
    'TL_COLOR_R_WITH_Y': 5, 'TL_COLOR_Y_WITH_G': 20, 'TL_COLOR_Y_WITH_GLEFT': 36,
    'TL_COLOR_G_WITH_GLEFT': 48, 'TL_COLOR_R_WITH_GLEFT': 33,
    'TL_COLOR_LLG_SG': 1040, 'TL_COLOR_R_LLG': 1025, 'TL_COLOR_ULG_URG': 768,
    # 음수 둘은 색이 아니라 "모른다" 는 답이다. 아래에서 None 으로 바꾼다.
    'TL_COLOR_UNDEFINED': -1, 'TL_COLOR_NOT_DETECTED': -2,
}


def tl_bits(value):
    """응답의 색(enum 이름 또는 숫자)을 비트로. 모르는 값 · 미검출이면 None.

    None 은 **색을 모른다**는 뜻이다. 제어 노드의 신호 게이트도 색을 모르면 넘지
    않는다(`eagleeye_control.driving.signal_gate.may_go`) — 같은 뜻으로 쓴다.
    """
    if isinstance(value, str):
        value = TL_COLOR_BITS.get(value.strip())
    if not isinstance(value, int) or isinstance(value, bool):
        return None
    return value if value > 0 else None


def set_traffic_light(sim: SimClient, light_id, color, sibling=False, impulse=False):
    """신호 하나의 색을 강제로 지정한다. 거부되면 SimError 를 던진다.

    **강제 지정이 얼마나 유지되는지는 이 빌드에서 미검증이다**(부록 §6 에서 ◐).
    교차로 제어기가 다음 현시에 덮어쓸 수 있으므로, 붙들고 있어야 하는 쪽
    (`runtime/signals.SignalControl`)이 읽은 색과 다르면 다시 건다.

      sibling  연동 신호등(맞은편 같은 방향)에 같이 건다
      impulse  MORAI 문서에 뜻이 적혀 있지 않다. 기본은 끈다
    """
    return sim.call(INFRA + 'SetTrafficLightState', {
        'info': {'id': {'value': str(light_id)}, 'color': int(color)},
        'is_impulse': bool(impulse),
        'set_sibling': bool(sibling),
    })


def read_intersection_lights(sim: SimClient, controller_id, timeout=TL_READ_TIMEOUT):
    """교차로 제어기 하나 아래의 신호 색 {신호 id: 비트}. 실패하면 None.

    신호마다 낱개로 묻지 않고 제어기 단위로 읽는다 — K-City 7곳 한 바퀴가
    11~20 ms 다(`eagleeye_morai_io` 2026-09-15 실측).
    """
    got = sim.soft(INFRA + 'GetIntersectionTLInfo', {'value': str(controller_id)},
                   timeout=timeout)
    if got is None:
        return None
    out = {}
    for item in got.get('traffic_lights') or []:
        lid = ((item.get('id') or {}).get('value') or '').strip()
        if lid:
            out[lid] = tl_bits(item.get('color'))
    return out


def read_traffic_light(sim: SimClient, light_id, timeout=TL_READ_TIMEOUT):
    """신호 하나의 색을 id 로 읽는다 — `(읽었나, 비트)`.

    제어기 응답에 없는 신호를 메우는 길이다 — 로컬 MGeo 에는 있는데 시뮬레이터가
    모르는 제어기가 있다(K-City IntTL8, 2026-09-15 실측).

    **못 읽은 것과 색을 모르는 것은 다르다.** 앞의 것만 "시뮬레이터에 없는 신호"
    라고 볼 근거가 된다(`runtime/signals.GIVE_UP_AFTER`). 둘 다 비트는 None 이라
    하나로 돌려주면 구분할 수 없다.
    """
    got = sim.soft(INFRA + 'GetTrafficLightInfo',
                   {'type': 'GET_TL_INFO_BY_TL_ID', 'value': str(light_id)},
                   timeout=timeout)
    if got is None:
        return False, None
    return True, tl_bits(got.get('color'))


# ── 센서 ───────────────────────────────────────────────────
def load_sensor_config(path):
    """MORAI GUI 내보내기 JSON 에서 센서 목록을 뽑는다.

    `attach_sensors` 는 `type`·`position`·`rotation` 만 쓰고, 캡처는 `unique_id`·
    `udp`·`period` 를 쓴다. 같은 파일을 두 곳에서 따로 파싱하면 어긋나므로
    한 함수가 전부 돌려준다.

    **`unique_id` 가 캡처 파일 이름이 된다** — `lidar3d-1.bin` 처럼. AI 어댑터가
    그 이름을 그대로 박아 두고 있으므로 센서 구성에서 번호를 바꾸면 조용히
    파일을 못 찾는다 (`docs/RUN_ARTIFACT.md`).
    """
    with io.open(path, encoding='utf-8') as f:
        raw = json.load(f)
    out = []
    for key, sensor_type, block in SENSOR_LISTS:
        for item in (raw.get(key) or []):
            pos = item.get('pos') or {}
            rot = item.get('rot') or {}
            conf = item.get(block) or {}
            out.append({
                'type': sensor_type,
                'position': [float(pos.get('x', 0)), float(pos.get('y', 0)),
                             float(pos.get('z', 0))],
                'rotation': [float(rot.get('roll', 0)), float(rot.get('pitch', 0)),
                             float(rot.get('yaw', 0))],
                'unique_id': item.get('m_SensorUniqueID'),
                'name': conf.get('sensorName') or sensor_type,
                'period': conf.get('sensorPeriod'),
                'udp': conf.get('udpConfig') or {},
            })
    return out


def sensor_tag(sensor):
    """캡처 파일 이름 — `<타입>-<unique_id>`. `lidar3d-1` 처럼."""
    kind = str(sensor.get('type') or '').replace('SENSOR_TYPE_', '').lower()
    return '%s-%s' % (kind, sensor.get('unique_id'))


def add_sensor_request(sim: SimClient, vid, spec):
    """`AddSensor` 요청 본문.

    **필드 이름은 `vehicle_id` 다. `actor_info` 가 아니다.** 다른 Actor RPC 는
    거의 다 `actor_info` 를 쓰는데 이것만 다르다 (2026-09-16 실측 — 디스크립터의
    `AddSensorParam` 은 `vehicle_id` · `sensor_type` · `transform` 뿐이다).

    틀린 이름으로 보내면 시뮬레이터에 닿기도 전에 **직렬화 단계에서** 깨진다.
    그 예외를 `soft()` 로 삼키면 "센서 부착 실패" 만 남고 원인이 사라진다 —
    실제로 그래서 센서가 한 번도 붙지 않았다. 순수 함수로 떼어 둔 이유는
    시뮬레이터 없이 디스크립터와 대조하기 위해서다 (`test/test_sensor_attach.py`).
    """
    return {
        'vehicle_id': sim.actor(vid),
        'sensor_type': spec['type'],
        'transform': {'location': vec3(spec['position']),
                      'rotation': {'x': spec['rotation'][0],
                                   'y': spec['rotation'][1],
                                   'z': spec['rotation'][2]}},
    }


def attached_types(sim: SimClient, vid):
    """지금 붙어 있는 센서 타입 목록."""
    got = sim.soft(SENSOR + 'GetSensorInfos', sim.actor(vid)) or {}
    return [v.get('sensor_type') for v in (got.get('values') or [])]


def attach_sensors(sim: SimClient, vid, sensors, log=print):
    """**진단 전용이다. 운용 경로에서 부르지 않는다.**

    `AddSensor` 는 타입과 부착 위치만 받는다. 해상도·화각·포트·토픽은 넣을 수
    없어서 **이렇게 붙인 센서는 UDP 를 한 패킷도 보내지 않는다** (2026-09-16 실측
    — 5개를 붙이고 4초를 들었는데 네 포트 모두 0). 그런데 `GetSensorInfos` 에는
    나타나므로 "붙었다" 로 잘못 읽힌다.

    송신하는 센서는 **시뮬레이터가 자기 센서 구성에서 만든 것**뿐이다. 그 구성은
    MORAI GUI 의 센서 편집 화면에서 JSON 을 불러와야 생기고, 그 뒤로는
    `Simulation/Start` 가 Ego 를 만들 때마다 함께 만들어 준다. 근거는 sensor id 다.

        GUI 구성에서 생성 : 4 · 1 · 2 · 3 · 5   (= 파일의 m_SensorUniqueID)
        AddSensor 로 생성 : 0 · 1 · 2 · 3 · 4   (순번. 요청에 id 필드가 없다)

    그래서 운용은 `runner._ensure_simulation` 이 센서가 모자라면 `Simulation/Start`
    를 다시 부르는 쪽으로 한다. 이 함수는 부착 자체를 시험할 때만 쓴다.

    "하나라도 있으면 건너뛴다" 로 두면 반쯤 붙은 상태를 온전한 것으로 보므로,
    타입별로 세어 모자란 만큼만 붙인다.
    """
    have = collections.Counter(attached_types(sim, vid))
    want = collections.Counter(spec['type'] for spec in sensors)
    if not (want - have):
        log('센서 %d개가 이미 붙어 있다 (구성 파일이 적용된 것으로 본다)'
            % sum(have.values()))
        return list(have.elements())

    added, failed = [], []
    for spec in sensors:
        if have[spec['type']] > 0:
            have[spec['type']] -= 1             # 이미 있는 것은 넘어간다
            continue
        try:
            sim.call(SENSOR + 'AddSensor', add_sensor_request(sim, vid, spec))
            added.append(spec['type'])
        except Exception as exc:                # noqa: BLE001
            # **원인을 그대로 남긴다.** 요청이 틀렸는지 시뮬레이터가 거절했는지
            # 구분되어야 한다. 삼키면 "실패" 만 남고 다음 수가 없다.
            failed.append('%s (%s)' % (spec['type'], str(exc).splitlines()[0][:120]))

    if failed:
        log('센서 부착 실패 %d건 — %s' % (len(failed), ' · '.join(failed)))
    log('센서 %d개 부착 · 기존 %d개' % (len(added), sum(
        collections.Counter(attached_types(sim, vid)).values()) - len(added)))
    return added


def default_sensor_file():
    """레포의 sensor_revise.json. 못 찾으면 None.

    올라가는 횟수를 세지 않는다 (`paths.find_upwards` 참고).
    """
    return find_upwards('tools', 'morai-grpc-tester', 'scenarios', 'sensors',
                        'sensor_revise.json', start=__file__)


# ── 이상주행 주입 ──────────────────────────────────────────
def inject(sim: SimClient, vid, situation, magnitude, duration):
    """외란 펄스를 한 발 쏜다.

    **`behavior` 를 반드시 PULSE 로 명시한다.** 비워 두면 0(=지속)이 들어가고,
    끄는 enum 이 없어 해제가 duration 만료뿐이다.

    이 메시지는 우리가 보내는 ControlVehicle 페이로드를 고쳐 쓰지 않는다.
    시뮬레이터 내부 상태를 세팅할 뿐이고 외란을 더하는 주체는 시뮬레이터다.
    그래서 주행 쪽은 교란이 걸려 있든 말든 정상 주행만 계속 지령한다.
    """
    return sim.soft(ACTOR + 'SetVehicleDisturbance', {
        'actor_info': sim.actor(vid),
        'situation': situation,
        'behavior': 'DISTURBANCE_TYPE_PULSE',
        'duration': float(duration),
        'magnitude': float(magnitude),
    })
