# -*- coding: utf-8 -*-
"""시나리오 설정 — 관리 페이지가 만들고, 저장하고, 다시 불러오는 값.

한 번의 run 을 재현하는 데 필요한 것만 담는다. 여기에 든 값과 seed 가 같으면
같은 주행이 나와야 한다. 실행 중에 바뀌는 상태(차량 위치·현재 주입 여부)는
여기 두지 않는다 — 그건 `state.py` 쪽이다.

**경로는 찍은 좌표로만 저장한다** (출발 · 경유점 · 도착). 점열까지 저장하면 맵이
갱신됐을 때 저장된 경로가 조용히 실제 도로와 어긋난다. 불러올 때 다시 탐색하면
그런 일이 없다.
"""
from __future__ import annotations

import copy
import io
import json
import os
import re
import time

# ── 이상주행 유형 ──────────────────────────────────────────
#
# gRPC `SetVehicleDisturbance` 로 나간다. 필드 뜻은 부록-gRPC-API.md 참고.
#     DisturbanceLocation  ACCEL=0 · BRAKE=1 · STEER=2 · HAND_BRAKE=3
#     DisturbanceType      NONE=0 · PULSE=1
#
# **`NONE=0` 은 "끄기" 가 아니라 "지속(continuous)" 이다.** behavior 를 비워
# 두면 0 이 들어가 의도치 않은 지속 외란이 걸리고, 끄는 enum 이 없어 해제는
# duration 만료뿐이다. 그래서 아래 표는 전부 PULSE 를 명시하고, 정상 주행
# (NONE 유형)에서는 메시지를 아예 만들지 않는다.
#
# magnitude 범위는 MORAI 문서에 없다. 아래 값은 disturb_lab.py 의 프리셋이
# 쓰던 1차값이며, 실측으로 조정하는 것을 전제로 한다.
DISTURBANCE_TYPES = {
    'NONE': {
        'label': '없음 (정상 주행)',
        'situation': None, 'magnitude': 0.0, 'duration': 0.0,
        'alternating': False,
        'doc': '대조군. 교란 메시지를 보내지 않는다. 오탐 검증에 쓴다.',
    },
    'HARD_BRAKE': {
        'label': '급제동',
        'situation': 'DISTURBANCE_LOCATION_BRAKE', 'magnitude': 0.7,
        'duration': 0.8, 'alternating': False,
        'doc': '제동 입력에 펄스를 더한다. HARD_BRAKE 이벤트를 만든다.',
    },
    'HARD_ACCEL': {
        'label': '급가속',
        'situation': 'DISTURBANCE_LOCATION_ACCEL', 'magnitude': 0.8,
        'duration': 0.8, 'alternating': False,
        'doc': '가속 입력에 펄스를 더한다. HARD_ACCEL 이벤트를 만든다.',
    },
    'SWERVE': {
        'label': '사행 (지그재그)',
        'situation': 'DISTURBANCE_LOCATION_STEER', 'magnitude': 0.5,
        'duration': 0.8, 'alternating': True,
        'doc': '조향 입력에 펄스를 좌우 번갈아 더한다.',
    },
    'HAND_BRAKE': {
        'label': '사이드브레이크',
        'situation': 'DISTURBANCE_LOCATION_HAND_BRAKE', 'magnitude': 1.0,
        'duration': 0.6, 'alternating': False,
        'doc': '주차 제동을 순간적으로 건다. 가장 거친 거동이다.',
    },
}

# 값은 gRPC `morai_sim_api.environment.WeatherType` 의 enum 이름 그대로다.
# 디스크립터에서 직접 읽어 확인했다 (2026-09-14) — 접두사가 `WEATHER_` 가 아니라
# `WEATHER_TYPE_` 다. 틀리면 SetWeather 가 파싱 단계에서 거부한다.
WEATHER_TYPES = {
    'WEATHER_TYPE_SUNNY': '맑음',
    'WEATHER_TYPE_CLOUDY': '흐림',
    'WEATHER_TYPE_FOGGY': '안개',
    'WEATHER_TYPE_RAINY': '비',
    'WEATHER_TYPE_SNOWY': '눈',
    'WEATHER_TYPE_STORM': '폭풍',
}

# ── 운용 모드 ─────────────────────────────────────────────
#
# SUSPECT 는 두 모드 모두 참값 AD(`ad/driver.py`)가 몰고, 지정 구간에서 gRPC
# 외란을 맞는다. 갈리는 것은 **PATROL 을 누가 모는가** 하나다.
#
# 이 구분이 없으면 두 프로세스가 같은 차에 제어를 넣어 서로 싸운다.
# `eagleeye_control` 은 이미 gRPC 로 첫 Ego 를 몰고 있다.
MODE_COLLECT = 'COLLECT'
MODE_DEMO = 'DEMO'

MODES = {
    MODE_COLLECT: {
        'label': '데이터 수집',
        'patrol': '시나리오 노드가 gRPC 로 추적',
        'doc': 'SUSPECT 를 지정 간격으로 따라가며 센서 데이터를 모은다.',
    },
    MODE_DEMO: {
        'label': '실제 시연',
        'patrol': '센서 기반 AD 노드가 ROS 2 로 제어',
        'doc': 'PATROL 을 센서 기반 AD 스택이 몬다. 시작해도 PATROL 을 옮기지 않는다 — '
               'SUSPECT 경로를 순찰 코스 위에 짠다.',
    },
}

# ── NPC 교통 ───────────────────────────────────────────────
#
# 주변 차량을 놓아 상황을 만든다. SUSPECT 는 이들을 회피하거나 뒤에서 감속한다.
# **id 는 `npc_1` 부터 붙인다.** PATROL(0) · SUSPECT(1) 와 겹치면 제어가 엉뚱한
# 차로 나가므로 시뮬레이터가 번호를 매기지 못하게 client_key 를 항상 같이 보낸다.
NPC_KINDS = {
    'STOPPED': {
        'label': '정지 차량',
        'doc': '지정한 지점에 세워 둔다. 길을 막은 고장차 역할이다.',
    },
    'DRIVING': {
        'label': '주행 차량',
        'doc': '출발점에서 도착점까지 시뮬레이터 내장 AI 가 몬다.',
    },
    'WAITING': {
        'label': '대기 차량 (큐로 출발)',
        'doc': '도착점을 들고 세워 둔다. 큐가 GO 를 걸 때 비로소 출발한다.',
    },
}

# **도착점을 받는 종류.** `WAITING` 은 출발만 미룰 뿐 `DRIVING` 과 같은 차다 —
# 길·속도 지시도 같이 받고, 출발한 뒤에는 도착 감시도 똑같이 걸린다.
DRIVING_KINDS = ('DRIVING', 'WAITING')

# 도착 판정은 **좌표 거리로 한다.** `is_pass_des_pos` 는 목적지를 4.7 m 앞에 두고도
# 끝까지 False 였다 (2026-09-15 실측). `remaining_link_count` 도 출발 직후 0 이 된다.
ARRIVAL_ACTIONS = {
    'STOP': {
        'label': '그 자리에 정차',
        'doc': '내장 AI 를 끄고 기어 P 로 세운다. 도착점이 계속 막힌다.',
    },
    'DESTROY': {
        'label': '사라짐',
        'doc': '차를 지운다. 지나간 교통을 흘려보낼 때 쓴다.',
    },
}

# ── NPC 겉모습 — 차종과 색 ────────────────────────────────
#
# **목록을 표로 둔다.** `GetAvailableObject` 가 이 빌드에서 빈 목록을 돌려주므로
# 시뮬레이터에 물어서 채울 수 없다 (`sim/client.py` 머리말 — 2026-09-14 실측).
#
# **ego 전용 모델은 넣지 않는다.** GV70 계열은 surround_vehicle 목록에 없어
# `NOT_FOUND_OPTION_NAME` 으로 거부된다 (실측). 여기 있는 것은 전부 NPC 로 띄울
# 수 있는 계열이어야 한다. 그래서 **표는 시뮬레이터의 NPC 추가 목록을 그대로
# 옮긴 것이다** — Sedan 6대 · SUV 7대, 화면에 보이는 철자 그대로다
# (2026-09-24). 키는 `SpawnVehicle` 에 그대로 실리므로 대소문자 한 글자도
# 고치면 안 된다: `2019_hyundai_genesis_g90` · `2020_volvo_xc90` 은 소문자이고,
# `2017_Kia_Niro(HEV)` 에는 괄호가 들어 있다.
#
# 이름표의 괄호는 **차체 모양**이다 — 시뮬레이터의 분류가 아니다. 골프 GTI 는
# 그쪽 목록에서 SUV 칸에 있지만 트래픽을 고르는 사람에게는 해치백이다.
#
# `verified` 는 **이 빌드에서 NPC 로 실제 띄워 봤는가** 다. 목록에 있다는 것과
# 이 맵에서 떴다는 것은 다르므로, 옮겨 적은 차종은 전부 미검증으로 둔다.
# 미검증 모델이 거부돼도 시나리오는 멈추지 않는다 — `runtime/npc.py` 가 기본
# 차종으로 한 번 더 띄우고 그 사실을 기록에 남긴다. 검증은
# `test/probe_npc.py --models` 다.
#
# **순서가 곧 화면 순서다.** 기본 차종을 맨 앞에 두고, 그 뒤로 세단 · SUV 를
# 시뮬레이터 목록 차례대로 놓는다.
NPC_MODELS = {
    '2021_Hyundai_G80': {
        'label': '제네시스 G80 (세단)', 'verified': True,
        'doc': '지금까지 NPC 가 쓰던 차종이다. 고르지 않으면 이것으로 뜬다.',
    },
    # ── 세단 ──
    '2016_Hyundai_Genesis_DH': {
        'label': '제네시스 DH (세단)', 'verified': False,
        'doc': '구형 제네시스다. 실측 미검증.',
    },
    '2016_Hyundai_Ioniq': {
        'label': '아이오닉 (해치백)', 'verified': False,
        'doc': 'gRPC 테스터의 NPC 스폰 프리셋이 쓰는 차종이다. 실측 미검증.',
    },
    '2019_Toyota_Prius': {
        'label': '프리우스 (해치백)', 'verified': False,
        'doc': '시뮬레이터 목록에서는 Sedan 칸에 있다. 실측 미검증.',
    },
    '2019_hyundai_genesis_g90': {
        'label': '제네시스 G90 (세단)', 'verified': False,
        'doc': '키가 전부 소문자다 — 목록에 그렇게 적혀 있다. 실측 미검증.',
    },
    '2020_Kia_Stinger': {
        'label': '스팅어 (세단)', 'verified': False,
        'doc': '차체가 낮은 세단이다. 실측 미검증.',
    },
    # ── SUV ──
    '2016_Hyundai_Santafe': {
        'label': '싼타페 (SUV)', 'verified': False,
        'doc': '실측 미검증.',
    },
    '2017_Kia_Niro(HEV)': {
        'label': '니로 HEV (소형 SUV)', 'verified': False,
        'doc': '키에 괄호가 들어 있다 — 목록에 그렇게 적혀 있다. 실측 미검증.',
    },
    '2017_Kia_Sorento': {
        'label': '쏘렌토 (SUV)', 'verified': False,
        'doc': 'morai_standard 가 제어 실측에 쓴 차종이다. NPC 스폰은 미검증.',
    },
    '2019_Hyundai_Nexo': {
        'label': '넥쏘 (SUV)', 'verified': False,
        'doc': '실측 미검증.',
    },
    '2020_volvo_xc90': {
        'label': '볼보 XC90 (SUV)', 'verified': False,
        'doc': '키가 전부 소문자다 — 목록에 그렇게 적혀 있다. 실측 미검증.',
    },
    '2021_Hyundai_Genesis_GV80': {
        'label': '제네시스 GV80 (SUV)', 'verified': False,
        'doc': 'PATROL 이 쓰는 GV70 과 다른 차다 — GV80 은 NPC 목록에 있다. '
               '실측 미검증.',
    },
    '2021_Volkswagen_Golf_GTI': {
        'label': '골프 GTI (해치백)', 'verified': False,
        'doc': '시뮬레이터 목록에서는 SUV 칸에 있다. 실측 미검증.',
    },
}
# 고르지 않았을 때의 차종. `sim/world.py:SUSPECT_MODEL` 과 같아야 한다 —
# 지금까지의 스폰과 같은 차가 나와야 저장해 둔 설정의 뜻이 바뀌지 않는다.
NPC_MODEL_DEFAULT = '2021_Hyundai_G80'

# 색은 `SpawnVehicle` 의 `spawn_info.color` (r · g · b · a) 로 나간다.
#
# **팔레트로 둔다.** 자유 색상값을 받으면 기록에 `#3a7fd4` 만 남아 run 끼리
# 견줄 수 없고, 지도 마커도 서로 구분되지 않는 색으로 덮인다.
#
# `mix` 는 **대량 수집이 무작위로 뽑을 때 쓰는가** 다. 빨강은 SUSPECT 와 같은
# 색이라(`sim/world.py:spawn_suspect` — 200, 40, 40) 뽑기에서 뺀다. 화면에서
# 어느 차가 감시 대상인지 흐려지기 때문이고, 사람이 손으로 고르는 것은 막지 않는다.
NPC_COLORS = {
    'BLUE': {'label': '파랑', 'rgb': [40, 120, 220], 'mix': True},
    'WHITE': {'label': '흰색', 'rgb': [235, 235, 235], 'mix': True},
    'SILVER': {'label': '은색', 'rgb': [165, 170, 175], 'mix': True},
    'BLACK': {'label': '검정', 'rgb': [28, 30, 34], 'mix': True},
    'GREEN': {'label': '초록', 'rgb': [50, 150, 80], 'mix': True},
    'YELLOW': {'label': '노랑', 'rgb': [230, 200, 60], 'mix': True},
    'ORANGE': {'label': '주황', 'rgb': [230, 130, 40], 'mix': True},
    'RED': {'label': '빨강', 'rgb': [200, 40, 40], 'mix': False},
}
# 고르지 않았을 때의 색. 지금까지 NPC 가 띄워지던 파랑이다.
NPC_COLOR_DEFAULT = 'BLUE'


def npc_model_name(key):
    """NPC 차종 이름. 비어 있으면 기본 차종이다."""
    return key or NPC_MODEL_DEFAULT


def npc_color_rgba(key, alpha=255):
    """`SpawnVehicle` 에 실을 색. 비어 있으면 기본 색이다."""
    rgb = NPC_COLORS[key or NPC_COLOR_DEFAULT]['rgb']
    return {'r': int(rgb[0]), 'g': int(rgb[1]), 'b': int(rgb[2]), 'a': int(alpha)}


def npc_color_hex(key):
    """관리 페이지가 지도 마커에 쓸 색."""
    rgb = NPC_COLORS[key or NPC_COLOR_DEFAULT]['rgb']
    return '#%02x%02x%02x' % (rgb[0], rgb[1], rgb[2])


NPC_DEFAULTS = {
    'kind': 'STOPPED',
    'start': None,        # 클릭 좌표 [x, y]. 도로에 스냅해서 쓴다
    'goal': None,         # DRIVING 만. 없으면 정지 차량과 같다
    # 출발과 도착 **사이**를 순서대로 거쳐 갈 점. SUSPECT 경로의 `vias` 와 같은
    # 규약이다 (`DEFAULTS['route']`). 여기서 나온 링크열이 `route_links` 로
    # 들어가고, 그것이 곧 그 차가 밟을 길이다 (`runtime/app._route_npc`).
    'vias': [],
    'on_arrival': 'STOP',
    # ── 겉모습 ──
    #
    # **비어 있는 것이 기본값이다.** 여기에 기본 차종·색 이름을 박아 넣으면
    # 저장해 둔 설정이 그 이름에 묶여, 나중에 기본값을 바꿔도 옛 설정만 옛 차로
    # 뜬다. 이 두 칸이 없는 옛 설정 파일도 그대로 불러진다.
    'model': None,        # 차종. `NPC_MODELS` 의 키
    'color': None,        # 색. `NPC_COLORS` 의 키
    # 스냅 결과. 관리 페이지에서 찍으면 `app.add_npc` 가 채우고, 대량 수집이
    # 놓는 NPC 는 `runtime/traffic.py` 가 채운다.
    'heading': None,      # 스폰 방위 [deg]. 없으면 0 — 차가 엉뚱한 쪽을 본다
    'link': None,         # 출발 링크 id
    # ── 주행 지시 ──
    #
    # **길은 이제 양쪽 다 채운다.** 대량 수집은 자리마다 코리도를
    # (`runtime/traffic.py`), 수동 배치는 사람이 찍은 점들을 이어
    # (`runtime/app._route_npc`) 밟을 링크를 정한다. 목적지만 주면 경로는
    # 시뮬레이터가 짜고 **run 마다 다른 길로 간다** — 배치에서는 run 이 끝나기
    # 전에 도착해 트래픽이 사라지는 것으로, 시연에서는 매번 다른 장면이 나오는
    # 것으로 드러난다. 자리는 여전히 대량 수집만 쓴다.
    'route_links': None,  # 밟을 링크 id 목록. `SetVehicleRoute` 로 나간다
    'slot': None,         # 어느 자리에 놓은 것인가. 기록에만 쓴다
    # 속도는 **관리 페이지에서도 고른다.** 겉모습과 같은 규약으로 빈 칸이
    # "안 골랐다" 고, 그러면 내장 AI 가 링크 제한속도 가까이 몬다.
    'speed_kmh': None,    # 최고 속도 [km/h]. DRIVING 만
}


# ── 동행 차량 (S15P21A205-239) ─────────────────────────────
#
# 시나리오 4단계의 *SUSPECT 와 함께 달리는 3대* 다. NPC 와 겉은 같아 보이지만
# **모는 주체가 다르다** —
#
#     NPC        시뮬레이터 내장 AI. 밟을 링크를 걸어 주고 맡긴다
#     동행 차량   우리 참값 AD (`ad/driver.py`). SUSPECT 와 같은 것이 몬다
#
# 그래서 손잡이도 다르다. NPC 의 `speed_kmh` 는 **상한**(그 도로 AI 속도보다
# 높으면 아무 일도 없다)이지만, 동행 차량의 `max_velocity_kmh` 는 **목표**다 —
# 우리가 그 속도를 내려고 가감속한다.
#
# 도착 동작(`on_arrival`)도 없다. 도착하면 그 자리에 선다 — 시연 중에 차가
# 사라지면 장면이 비고, 동행 차량은 SUSPECT 옆에서 끝까지 보여야 한다.
ESCORT_DEFAULTS = {
    'start': None,        # 클릭 좌표 [x, y]. 도로에 스냅해서 쓴다
    'vias': [],           # 출발과 도착 사이를 순서대로 거쳐 갈 점
    'goal': None,
    'heading': None,      # 스폰 방위 [deg]. 경로에서 나온다
    'link': None,         # 출발 링크 id
    # 밟을 링크. **주행 경로를 여기서 되살린다** — 저장에는 좌표만 남기고
    # 불러올 때 다시 짚는다 (`runtime/app._route_escort`).
    'route_links': None,
    # 목표 속도. 비우면 그 run 의 SUSPECT 목표 속도를 따라간다 — 나란히 달리는
    # 것이 이 차들의 일이라, 기본값을 따로 박아 두면 금세 뒤처지거나 앞선다.
    'max_velocity_kmh': None,
    'model': None,        # 차종. `NPC_MODELS` 의 키를 같이 쓴다
    'color': None,        # 색. `NPC_COLORS` 의 키를 같이 쓴다
}

# 한 시나리오에 놓을 수 있는 최대 대수.
#
# **틱 예산이 정하는 값이다.** 한 틱은 상태 조회 한 번에 차마다 `ControlVehicle`
# 한 번이고 전부 같은 `SimClient` 락에 직렬화된다. 30 Hz 면 33 ms 안에 끝나야
# 하고, 넘으면 **SUSPECT 주행부터** 흔들린다.
#
# 시연에 필요한 것이 최소 4대이고(사용자 결정 2026-09-26), 한 대를 여유로 둔다.
# **이 값이 예산 안에 드는지는 아직 실측 전이다** — `test/probe_escort.py` 가
# `차 한 대당 ms` 를 재므로, 5대가 넘치면 저빈도 제어나 단순 추종기로 가거나
# 이 값을 내려야 한다. 넘치는 것은 조용하지 않다: 틱이 밀리면 SUSPECT 부터
# 흔들리므로 프로브를 먼저 돌려 볼 것.
MAX_ESCORTS = 5


def normalize_escort(raw):
    """동행 차량 한 대를 검사하고 기본값을 채운다."""
    escort = copy.deepcopy(ESCORT_DEFAULTS)
    raw = raw or {}
    escort['start'] = _xy(raw.get('start'), 'escort.start')
    escort['goal'] = _xy(raw.get('goal'), 'escort.goal')
    # 갈 데가 없는 동행 차량은 뜻이 없다. NPC 의 `STOPPED` 에 해당하는 것이
    # 여기 없는 까닭이다 — 세워 둘 차는 NPC 로 놓으면 된다 (그쪽이 싸다).
    if escort['start'] and not escort['goal']:
        raise ConfigError('동행 차량은 도착점이 필요하다')
    escort['vias'] = _xy_list(raw.get('vias'), 'escort.vias')

    model = raw.get('model')
    if model is not None:
        if model not in NPC_MODELS:
            raise ConfigError('모르는 차종이다: %r' % (model,))
        escort['model'] = model
    color = raw.get('color')
    if color is not None:
        if color not in NPC_COLORS:
            raise ConfigError('모르는 색이다: %r' % (color,))
        escort['color'] = color

    if raw.get('heading') is not None:
        escort['heading'] = float(raw['heading'])
    escort['link'] = raw.get('link') or None
    links = raw.get('route_links')
    if links:
        if not isinstance(links, (list, tuple)):
            raise ConfigError('escort.route_links 는 링크 id 목록이어야 한다: %r'
                              % (links,))
        escort['route_links'] = [str(v) for v in links if v]
    speed = raw.get('max_velocity_kmh')
    if speed is not None:
        escort['max_velocity_kmh'] = _num(speed, 'escort.max_velocity_kmh',
                                          10.0, 140.0)
    return escort


DEFAULTS = {
    'name': '',
    'map': 'R_KR_PG_KIAPI',
    'mode': MODE_COLLECT,
    'seed': 20260930,
    # 실제 시연에서 PATROL 이 도는 순찰 경로 번호(ROUTE_A …). 시작할 때 그 코스의 출발 위치(코스 표 start_m)로
    # PATROL 을 옮긴다 — 관제에서 순찰을 시작할 때와 같은 자리다(`runtime/patrol_courses.py`). 비우면 옮기지 않는다.
    # 데이터 수집에서는 쓰지 않는다 — 그 모드는 PATROL 을 SUSPECT 경로 시작점에 놓는다.
    'patrol_route': '',
    # 경로 — 지도에서 찍은 점들. `vias` 는 출발과 도착 **사이**를 순서대로
    # 거쳐 갈 경유점이다. 비어 있으면 지금까지처럼 두 점을 잇는 경로다.
    'route': {'start': None, 'goal': None, 'vias': []},
    # 이상주행 주입 구간. 비어 있으면 정상 주행이다.
    'zones': [],
    # 주변 NPC 교통. 비어 있으면 도로에 PATROL 과 SUSPECT 뿐이다.
    'npcs': [],
    # 동행 차량 — **우리 참값 AD 가 모는** 주변 차량 (`runtime/escorts.py`).
    # 비어 있으면 없다. NPC 와 나란히 두는 까닭은 모는 주체가 다르기 때문이다:
    # NPC 는 시뮬레이터 내장 AI 가, 이쪽은 SUSPECT 와 같은 참값 AD 가 몬다.
    'escorts': [],
    # 신호 계획. 비어 있으면 신호는 교차로 주기대로 돈다 (`runtime/signal_plan.py`).
    'signal_plan': [],
    # 차량 큐 — 언제 어느 NPC 에 무엇을 시킬지 (`runtime/cues.py`). 비어 있으면
    # NPC 는 지금까지처럼 시나리오가 뜰 때 한꺼번에 출발한다.
    'cues': [],
    # 붙들어 둔 신호 — 신호등 카드에서 색을 지정해 둔 것(`runtime/signals.py`). 사람이 **고른** 신호만 싣는다
    # ({'id', 'color', 'sibling'}) — 연동 묶음은 걸 때 MGeo 에서 다시 푼다. 불러오면 지금 붙들기를 풀고 이것을 건다.
    'signal_holds': [],
    'environment': {'weather': 'WEATHER_TYPE_SUNNY', 'hour': 14},
    # 회피를 시작할 거리 [m]. **두 차가 같은 값을 쓴다** — 시작 시점이 갈리면
    #   PATROL 만 뒤늦게 급감속해 간격이 무너진다.
    #
    #   이 값이 곧 계획 지평이다. 장애물이 이 거리 안에 들어와야 회피 후보와
    #   충돌 판정이 나기 때문이다. **아래로 줄이면 절벽이 있다** (실측, 40 km/h)
    #       50 m -> 51 m 앞에서 시작 · 통과 29.6 km/h
    #       45 m -> 46 m 앞           · 통과 28.9 km/h  (여유 22%)
    #       40 m -> 41 m 앞           · 통과  5.0 km/h  기동이 성립하지 않아 크롤링
    #   차선 폭 3.5 m 를 횡가속 2.5 m/s^2 안에서 벌리는 데 40 km/h 에서 32 m 가
    #   필요한데, 40 m 에서는 쓸 수 있는 램프가 32 m 로 딱 붙어 버린다.
    'avoid_start_m': 50.0,
    'patrol': {
        'gap_m': 25.0,            # SUSPECT 와 유지할 거리
        'max_speed_kmh': 80.0,    # 프로파일 상한. 목표는 간격에서 나온다
        # 지정 경로 위의 NPC 를 비껴갈지. **끄면 들이받는다** — PATROL 은 경로를
        #   따라갈 뿐이라 SUSPECT 처럼 AD 가 알아서 피해 주지 않는다.
        #   켜면 SUSPECT 와 같은 모듈로 비껴가고, 비껴갈 곳이 없으면 선다.
        #   따라가야 할 SUSPECT 는 회피 대상이 아니다 (`runtime/patrol.py`).
        'avoid': True,
    },
    'suspect': {
        'max_velocity_kmh': 40.0,
        # 주변 NPC 교통을 횡방향으로 비껴갈지. 끄면 앞차 앞에서 감속·정지만 한다.
        #   켜면 회피 기동이 섞이는데 그것도 횡방향 움직임이라 주입한 이상주행과
        #   구분되지 않는다. 기록의 avoid_offset 열로 사후에 걸러야 한다.
        #   ROS 2 전송에서는 차선 정보를 실을 수 없어 이 값과 무관하게 꺼진다.
        'avoid': True,
    },
    'record': True,
    # 센서 UDP 캡처를 띄울지. **대량 수집에서 끌 수 있어야 한다** — 초당 2 MB 라
    # 60초 run 100회면 12 GB 가 쌓인다 (`runtime/runner.py:_start_capture`).
    # 수집 모드에서만 쓰인다. 시연 모드는 센서를 붙이지도 않는다.
    'capture': True,
}

ZONE_DEFAULTS = {
    'type': 'SWERVE',
    'start': None,       # 클릭 좌표 [x, y]
    'end': None,
    'magnitude': None,   # None 이면 유형 기본값
    'duration': None,
    'interval': 3.0,     # 구간 안에서 이 간격으로 펄스를 한 발씩
}

# ── 신호 계획 ──────────────────────────────────────────────
#
# SUSPECT 가 정지선에 다가오면 신호를 적색으로 바꾸고, 일정 시간 뒤 되돌린다.
# 판정과 상태 전이는 `runtime/signal_plan.py`, 실제로 거는 것은
# `runtime/signals.SignalControl` 이다.
SIGNAL_PLAN_DEFAULTS = {
    # 한 발동에 같이 걸 신호들. **첫 번째가 주 신호다** — 발동 지점을 그 신호가
    # 맡은 정지선에서 잡는다. 나머지는 교차 방향처럼 같이 바뀌어야 하는 것들이다.
    'lights': [],
    'lead_m': 60.0,       # 정지선 이만큼 앞에서 발동
    # 되돌리는 타이머를 쓸지. **끄면 적색을 계속 붙든다** — 시나리오가 끝날 때나
    # 화면에서 `자동` 을 누를 때까지다. 차를 세워 둔 채로 다른 것을 확인하거나,
    # 되돌리는 시점을 사람이 정하고 싶을 때 쓴다.
    'timer': True,
    'hold_sec': 10.0,     # 적색을 유지할 시간. `timer` 가 꺼져 있으면 쓰이지 않는다
    # 시간을 **SUSPECT 가 선 뒤부터** 잰다. 발동 시점부터 재면 차가 오는 동안
    # 다 지나가 서자마자 초록이 된다 (60 m · 25 km/h = 8.6초).
    'from_stop': True,
    # 안 서는 경우의 상한. 이만큼 지나면 섰든 아니든 되돌린다.
    'max_wait_sec': 30.0,
}

SIGNAL_LIGHT_DEFAULTS = {
    'id': '',
    'red': None,          # 발동했을 때 걸 색. None 이면 적색
    'green': None,        # 되돌릴 때 걸 색. None 이면 직진 녹색
}

# 쓸 수 있는 색 비트. `runtime/signals.SIGNAL_COLORS` 와 같은 목록이고, 같은지는
# `test_signal_plan` 이 본다. 여기서 `signals` 를 import 하지 않는 까닭은
# `normalize_signal_plan` 머리말에 있다.
SIGNAL_RED, SIGNAL_YELLOW, SIGNAL_GREEN, SIGNAL_LEFT = 1, 4, 16, 32
SIGNAL_COLOR_BITS = frozenset((
    SIGNAL_RED, SIGNAL_YELLOW, SIGNAL_GREEN, SIGNAL_LEFT,
    SIGNAL_GREEN | SIGNAL_LEFT, SIGNAL_RED | SIGNAL_LEFT,
))

# ── 차량 큐 ────────────────────────────────────────────────
#
# **언제 어느 차에 무엇을 시킬지.** 지금까지 NPC 는 시나리오가 뜰 때 한꺼번에
# 출발했고, 그 뒤에 손댈 수 있는 곳은 도착 판정 하나뿐이었다. 그래서 "SUSPECT 가
# 신호에 선 동안 교차로를 지나간다" 같은 장면의 **시점을 맞출 수가 없었다**
# (시연 5단계).
#
# 판정과 상태 전이는 `runtime/cues.py`, 실제로 거는 것은 `runtime/npc.py` 다.
# 구간·신호 계획과 같은 모양이다 — 목록을 설정에 두고, 매 틱 `step()` 이 "지금
# 할 것" 을 돌려주면 주행 루프가 실행한다.
#
# **트리거는 (기준 사건, 지연) 한 쌍이다.** '신호' 와 '외부' 를 종류로 나누면
# "외부 신호가 온 뒤 3초" 를 적을 자리가 없어진다 — POLICE 가 팝업 확정 직후가
# 아니라 조금 뒤에 출발해야 장면이 자연스러운데 그게 안 써진다.
CUE_TRIGGERS = {
    'AT_S': {
        'label': 'SUSPECT 가 지점 통과',
        'field': 's',
        'doc': '경로상 호길이로 판정한다. 좌표 거리로 하면 순환로에서 같은 '
               '지점을 두 번 지날 때 엉뚱하게 발동한다 (`runtime/zones.py`).',
    },
    'AFTER_SIGNAL': {
        'label': '신호 계획이 적색을 건 뒤',
        'field': 'plan',
        'doc': '신호 계획 번호를 고른다. 그 계획이 발동한 틱이 기준이다.',
    },
    'AFTER_STOP': {
        'label': 'SUSPECT 가 선 뒤',
        'field': None,
        'doc': '신호 대기 장면은 이쪽이 확실하다. 적색을 건 시점부터 재면 차가 '
               '아직 60 m 밖이라 빈 교차로를 지나간다 (`runtime/signal_plan.py`).',
    },
    'AFTER_ZONE': {
        'label': 'SUSPECT 가 주입 구간을 빠져나온 뒤',
        'field': 'zone',
        'doc': '주입 구간 번호를 고른다. 한 번 들어갔다가 앞으로 빠져나온 틱이 기준이다 '
               '(`runtime/zones.py` 의 exited). 시연에서 첫 주입 구간이 끝날 때 추적을 거는 데 쓴다.',
    },
    'EXTERNAL': {
        'label': '외부 신호',
        'field': 'name',
        'doc': '밖에서 켠다. 지금은 관리 페이지 버튼이, 나중에는 관제 백엔드가 '
               '같은 진입점(`/api/cue/fire`)을 부른다.',
    },
}

CUE_ACTIONS = {
    'GO': {
        'label': '출발',
        'doc': '대기 차량을 내장 AI 에 맡겨 도착점으로 보낸다. 속도를 같이 걸 수 있다.',
    },
    'STOP': {
        'label': '정차',
        'doc': '내장 AI 를 끄고 기어 P 로 세운다.',
    },
    'SPEED': {
        'label': '속도 변경',
        'doc': '달리는 중에 최고 속도를 바꾼다. **상한이라** 그 도로의 AI 속도보다 '
               '높게 걸면 아무 일도 일어나지 않는다 (`sim/world.py:set_speed_limit`).',
    },
    'DESTROY': {
        'label': '사라짐',
        'doc': '차를 지운다. 지나간 교통을 흘려보낼 때 쓴다.',
    },
    'TRACK_SUSPECT': {
        'label': 'SUSPECT 추적',
        'doc': '판단 노드에 SUSPECT 의 지금 자리를 보낸다(`/scenario/track_hint`). 판단이 그 자리의 인지 트랙을 '
               '골라 관찰 문턱 없이 보고 → 추적으로 간다. 순찰 스택을 `demo_hint:=true` 로 띄워야 받는다. '
               '대상 NPC 는 고르지 않는다.',
    },
    # 관제 표시 모의 AI(`runtime/demo_monitor.py`) — 순찰 스택을 `demo_monitor:=true` 로 띄웠을 때만 뜻이 있다.
    'AI_SUSPECT': {
        'label': 'AI 의심 (모의)',
        'doc': '관제 화면의 SUSPECT 이상 점수를 의심 단계(주황 · 45~60)로 올린다(`/scenario/demo_monitor`). '
               '순찰 스택을 `demo_monitor:=true` 로 띄워야 관제에 간다. 대상 NPC 는 고르지 않는다.',
    },
    'AI_CONFIRM': {
        'label': 'AI 확정 (모의)',
        'doc': '관제 화면의 SUSPECT 를 확정 단계(빨강 · 70~)로 올리고, comm 이 이상 사건을 등록한다 — 관제에 '
               '「음주 의심 차량 발견」 알림이 뜬다. `demo_monitor:=true` 일 때만. 대상 NPC 는 고르지 않는다.',
    },
}

# 대상 NPC 를 쓰지 않는 동작. 이 동작의 큐는 target 을 비운다(None).
CUE_ACTIONS_NO_TARGET = ('TRACK_SUSPECT', 'AI_SUSPECT', 'AI_CONFIRM')

# 모의 AI 단계를 올리는 동작 → 단계(`runtime/demo_monitor.STAGES`).
CUE_AI_STAGES = {'AI_SUSPECT': 'SUSPECT', 'AI_CONFIRM': 'CONFIRMED'}

# 출발점이 필요한 동작. 이 동작이 걸린 큐의 대상은 도착점을 든 차여야 한다.
CUE_ACTIONS_NEED_GOAL = ('GO',)

# 외부 신호 이름. **화면은 이 목록으로 버튼을 그린다** — 늘려도 UI 를 안 고친다.
# 관제 연동(`runtime/control_link.py`)이 출동 확정을 받으면 POLICE_DISPATCH 를 같은 길로 쏜다 — 백엔드가
# 관리 PC 를 부르지 않는다(인바운드는 NAT 에 막힌다). 관리 PC 가 관제 모니터링 채널을 구독한다.
EXTERNAL_NAMES = {
    'POLICE_DISPATCH': {
        'label': '경찰차 출동 확정',
        'doc': '시연 9단계. 관제 운용자가 팝업에서 출동을 확정한 것에 해당한다.',
    },
    'MANUAL_1': {'label': '수동 신호 1', 'doc': '쓰임이 정해지지 않은 예비 신호.'},
    'MANUAL_2': {'label': '수동 신호 2', 'doc': '쓰임이 정해지지 않은 예비 신호.'},
}

CUE_DEFAULTS = {
    'target': None,       # `config['npcs']` 의 인덱스. 스폰 id `npc_{i+1}` 로 푼다
    'trigger': 'AFTER_STOP',
    's': None,            # AT_S 전용. 경로상 발동 지점 [m]
    'plan': None,         # AFTER_SIGNAL 전용. 신호 계획 인덱스
    'name': None,         # EXTERNAL 전용. `EXTERNAL_NAMES` 의 키
    'zone': None,         # AFTER_ZONE 전용. `config['zones']` 의 인덱스
    'delay_sec': 0.0,     # 기준 사건 뒤 이만큼 지나서 건다
    'action': 'GO',
    # 같이 걸 최고 속도 [km/h]. `SPEED` 는 필수, `GO` 는 선택이다. 비우면
    # 내장 AI 가 링크 제한속도 가까이 몬다 (`runtime/npc.py` 머리말).
    'speed_kmh': None,
}

_NAME_OK = re.compile(r'^[0-9A-Za-z가-힣 _.-]{1,60}$')


class ConfigError(ValueError):
    pass


def new_config():
    return copy.deepcopy(DEFAULTS)


def _pick(raw, key, default):
    """raw[key] 를 꺼내되, **키가 없을 때와 값이 None 일 때 모두** 기본값을 준다.

    `dict.get(key, default)` 는 키가 있고 값이 None 이면 None 을 돌려준다.
    관리 페이지의 빈 입력칸은 `null` 로 나가므로 그대로 두면
    "숫자여야 한다: None" 이 된다 — 사용자는 건드린 적도 없는 칸이다.
    """
    value = raw.get(key)
    return default if value is None else value


def _num(value, name, lo, hi):
    try:
        out = float(value)
    except (TypeError, ValueError):
        raise ConfigError('%s 는 숫자여야 한다: %r' % (name, value))
    if not (lo <= out <= hi):
        raise ConfigError('%s 는 %g ~ %g 범위여야 한다: %g' % (name, lo, hi, out))
    return out


def _xy(value, name):
    if value is None:
        return None
    if not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ConfigError('%s 는 [x, y] 여야 한다: %r' % (name, value))
    return [float(value[0]), float(value[1])]


def _xy_list(value, name):
    if value is None:
        return []
    if not isinstance(value, (list, tuple)):
        raise ConfigError('%s 는 [x, y] 목록이어야 한다: %r' % (name, value))
    return [_xy(v, '%s[%d]' % (name, i)) for i, v in enumerate(value)]


def normalize(raw):
    """들어온 설정을 검사하고 기본값을 채운다. 잘못된 값은 ConfigError."""
    cfg = new_config()
    raw = raw or {}

    if raw.get('name'):
        name = str(raw['name']).strip()
        if not _NAME_OK.match(name):
            raise ConfigError('이름에 쓸 수 없는 문자가 있다: %r' % name)
        cfg['name'] = name
    cfg['map'] = str(raw.get('map') or cfg['map'])
    mode = _pick(raw, 'mode', cfg['mode'])
    if mode not in MODES:
        raise ConfigError('모르는 운용 모드다: %r' % mode)
    cfg['mode'] = mode
    cfg['seed'] = int(_pick(raw, 'seed', cfg['seed']))
    code = str(_pick(raw, 'patrol_route', cfg['patrol_route']) or '').strip().upper()
    if code and not re.match(r'^[A-Z0-9][A-Z0-9_-]{0,49}$', code):
        raise ConfigError('순찰 경로 번호는 영문 대문자 · 숫자 · _ · - 다 (예: ROUTE_A): %r' % code)
    cfg['patrol_route'] = code
    cfg['avoid_start_m'] = _num(
        _pick(raw, 'avoid_start_m', cfg['avoid_start_m']), 'avoid_start_m', 20.0, 120.0)
    cfg['record'] = bool(_pick(raw, 'record', cfg['record']))
    cfg['capture'] = bool(_pick(raw, 'capture', cfg['capture']))

    route = raw.get('route') or {}
    cfg['route']['start'] = _xy(route.get('start'), 'route.start')
    cfg['route']['goal'] = _xy(route.get('goal'), 'route.goal')
    cfg['route']['vias'] = _xy_list(route.get('vias'), 'route.vias')

    env = raw.get('environment') or {}
    weather = _pick(env, 'weather', cfg['environment']['weather'])
    if weather not in WEATHER_TYPES:
        raise ConfigError('모르는 날씨다: %r' % weather)
    cfg['environment']['weather'] = weather
    cfg['environment']['hour'] = int(_num(
        _pick(env, 'hour', cfg['environment']['hour']), 'environment.hour', 0, 23))

    patrol = raw.get('patrol') or {}
    cfg['patrol']['gap_m'] = _num(
        _pick(patrol, 'gap_m', cfg['patrol']['gap_m']), 'patrol.gap_m', 5.0, 200.0)
    cfg['patrol']['max_speed_kmh'] = _num(
        _pick(patrol, 'max_speed_kmh', cfg['patrol']['max_speed_kmh']),
        'patrol.max_speed_kmh', 10.0, 140.0)
    cfg['patrol']['avoid'] = bool(_pick(patrol, 'avoid', cfg['patrol']['avoid']))

    sus = raw.get('suspect') or {}
    cfg['suspect']['max_velocity_kmh'] = _num(
        _pick(sus, 'max_velocity_kmh', cfg['suspect']['max_velocity_kmh']),
        'suspect.max_velocity_kmh', 10.0, 140.0)
    cfg['suspect']['avoid'] = bool(_pick(sus, 'avoid', cfg['suspect']['avoid']))

    cfg['zones'] = [normalize_zone(z) for z in (raw.get('zones') or [])]
    cfg['npcs'] = [normalize_npc(n) for n in (raw.get('npcs') or [])]
    cfg['escorts'] = [normalize_escort(e) for e in (raw.get('escorts') or [])]
    if len(cfg['escorts']) > MAX_ESCORTS:
        raise ConfigError('동행 차량은 %d 대까지다 (틱 예산, `MAX_ESCORTS`)'
                          % MAX_ESCORTS)
    cfg['signal_plan'] = [normalize_signal_plan(p)
                          for p in (raw.get('signal_plan') or [])]
    cfg['cues'] = [normalize_cue(c) for c in (raw.get('cues') or [])]
    _check_cue_targets(cfg)
    cfg['signal_holds'] = normalize_signal_holds(raw.get('signal_holds'))
    return cfg


def normalize_signal_holds(raw):
    """붙들어 둔 신호 목록을 검사한다. 같은 신호가 둘이면 뒤의 것을 쓴다.

    색 비트가 쓸 수 있는 조합인지는 여기서 보지 않는다 — 그 표는 `signals.ALLOWED_COLORS` 에 있고 거기가 이 모듈을
    import 한다. 걸 때(`SignalControl.set`) 다시 검사해 안 되면 그 신호만 건너뛴다.
    """
    out = {}
    for i, h in enumerate(raw or []):
        if not isinstance(h, dict):
            raise ConfigError('붙든 신호 %d 가 객체가 아니다' % (i + 1))
        lid = str(h.get('id') or '').strip()
        if not lid:
            raise ConfigError('붙든 신호 %d 에 id 가 없다' % (i + 1))
        try:
            color = int(h.get('color'))
        except (TypeError, ValueError):
            raise ConfigError('붙든 신호 %s 의 색이 숫자가 아니다: %r' % (lid, h.get('color')))
        if not 0 < color < 256:
            raise ConfigError('붙든 신호 %s 의 색 비트가 범위 밖이다: %d' % (lid, color))
        out[lid] = {'id': lid, 'color': color, 'sibling': bool(h.get('sibling'))}
    return list(out.values())


def check_cue(cue, npcs, plans, label='큐', zones=None):
    """큐가 가리키는 NPC · 신호 계획 · 주입 구간이 실제로 있는지 본다. zones 가 None 이면 구간은 보지 않는다.

    `normalize_cue` 혼자서는 못 보는 것이다 — 거기서는 목록 전체를 모른다.
    **조용히 넘기면 엉뚱한 차가 움직인다.** NPC 를 지웠는데 큐가 남아 있으면
    인덱스가 밀려 다음 차를 몰고, 화면에는 지운 차가 사라졌을 뿐이라 까닭이
    안 보인다 (`app.remove_npc` 가 큐를 같이 미는 까닭이기도 하다).
    """
    if cue['action'] not in CUE_ACTIONS_NO_TARGET:
        if not 0 <= cue['target'] < len(npcs):
            raise ConfigError('%s 의 대상 NPC 가 없다: %r' % (label, cue['target']))
        if cue['action'] in CUE_ACTIONS_NEED_GOAL and not npcs[cue['target']]['goal']:
            raise ConfigError('%s — %s 은 도착점을 든 차에만 건다'
                              % (label, CUE_ACTIONS[cue['action']]['label']))
    if cue['trigger'] == 'AFTER_SIGNAL' and not 0 <= cue['plan'] < len(plans):
        raise ConfigError('%s 의 신호 계획이 없다: %r' % (label, cue['plan']))
    if (cue['trigger'] == 'AFTER_ZONE' and zones is not None
            and not 0 <= cue['zone'] < len(zones)):
        raise ConfigError('%s 의 주입 구간이 없다: %r' % (label, cue['zone']))
    return cue


def _check_cue_targets(cfg):
    for index, cue in enumerate(cfg['cues']):
        check_cue(cue, cfg['npcs'], cfg['signal_plan'], '큐 %d' % (index + 1), cfg['zones'])


def normalize_zone(raw):
    zone = copy.deepcopy(ZONE_DEFAULTS)
    raw = raw or {}
    kind = raw.get('type', zone['type'])
    if kind not in DISTURBANCE_TYPES:
        raise ConfigError('모르는 이상주행 유형이다: %r' % kind)
    spec = DISTURBANCE_TYPES[kind]

    zone['type'] = kind
    zone['start'] = _xy(raw.get('start'), 'zone.start')
    zone['end'] = _xy(raw.get('end'), 'zone.end')
    zone['interval'] = _num(
        _pick(raw, 'interval', zone['interval']), 'zone.interval', 0.2, 60.0)
    zone['magnitude'] = _num(
        _pick(raw, 'magnitude', spec['magnitude']), 'zone.magnitude', -2.0, 2.0)
    zone['duration'] = _num(
        _pick(raw, 'duration', spec['duration']), 'zone.duration', 0.0, 10.0)
    return zone


def normalize_signal_plan(raw):
    """신호 계획 한 항목을 검사하고 기본값을 채운다.

    색은 `runtime/signals.ALLOWED_COLORS` 에 있는 것만 받는다. 거기 없는 비트를
    보내면 시뮬레이터가 조용히 무시하거나 엉뚱한 현시를 켠다. **여기서 import
    하지 않는다** — `signals` 는 시뮬레이터 모듈을 끌고 오는데 설정 검사는
    시뮬레이터 없이도 돌아야 한다. 대신 색 목록을 여기 둔다.
    """
    plan = copy.deepcopy(SIGNAL_PLAN_DEFAULTS)
    raw = raw or {}

    lights = []
    for item in (raw.get('lights') or []):
        light = copy.deepcopy(SIGNAL_LIGHT_DEFAULTS)
        lid = str((item or {}).get('id') or '').strip()
        if not lid:
            raise ConfigError('신호 id 가 없다')
        light['id'] = lid
        light['red'] = _signal_color(item.get('red'), SIGNAL_RED, lid)
        light['green'] = _signal_color(item.get('green'), SIGNAL_GREEN, lid)
        lights.append(light)
    if not lights:
        raise ConfigError('신호 계획에 신호가 하나도 없다')
    # 같은 신호를 두 번 걸면 나중 것이 앞 것을 덮는다. 조용히 덮이는 것보다
    # 만들 때 끊는 편이 낫다.
    ids = [light['id'] for light in lights]
    if len(set(ids)) != len(ids):
        raise ConfigError('같은 신호가 두 번 있다: %s' % ' '.join(sorted(ids)))
    plan['lights'] = lights

    plan['lead_m'] = _num(
        _pick(raw, 'lead_m', plan['lead_m']), 'signal_plan.lead_m', 5.0, 200.0)
    plan['hold_sec'] = _num(
        _pick(raw, 'hold_sec', plan['hold_sec']), 'signal_plan.hold_sec', 0.5, 120.0)
    plan['max_wait_sec'] = _num(
        _pick(raw, 'max_wait_sec', plan['max_wait_sec']),
        'signal_plan.max_wait_sec', 1.0, 300.0)
    plan['from_stop'] = bool(_pick(raw, 'from_stop', plan['from_stop']))
    plan['timer'] = bool(_pick(raw, 'timer', plan['timer']))
    return plan


def _signal_color(value, fallback, light_id):
    if value is None:
        return fallback
    try:
        bits = int(value)
    except (TypeError, ValueError):
        raise ConfigError('신호 %s 의 색이 숫자가 아니다: %r' % (light_id, value))
    if bits not in SIGNAL_COLOR_BITS:
        raise ConfigError('신호 %s 에 쓸 수 없는 색이다: %s' % (light_id, bits))
    return bits


def normalize_npc(raw):
    npc = copy.deepcopy(NPC_DEFAULTS)
    raw = raw or {}
    kind = raw.get('kind', npc['kind'])
    if kind not in NPC_KINDS:
        raise ConfigError('모르는 NPC 종류다: %r' % kind)
    action = _pick(raw, 'on_arrival', npc['on_arrival'])
    if action not in ARRIVAL_ACTIONS:
        raise ConfigError('모르는 도착 동작이다: %r' % action)

    npc['kind'] = kind
    npc['start'] = _xy(raw.get('start'), 'npc.start')
    npc['goal'] = (_xy(raw.get('goal'), 'npc.goal')
                   if kind in DRIVING_KINDS else None)
    # 경유점은 **도착점과 같이 산다.** 정지 차량에 남겨 두면 갈 데가 없는 차가
    # 길을 들고 있게 되고, 설정만 보고는 그 차가 움직이는지 알 수 없다.
    npc['vias'] = (_xy_list(raw.get('vias'), 'npc.vias')
                   if kind in DRIVING_KINDS and npc['goal'] else [])
    npc['on_arrival'] = action

    # 겉모습. **안 고른 것을 기본값으로 메우지 않는다** (`NPC_DEFAULTS` 의 까닭).
    # 화면의 빈 칸은 `null` 로 오므로 None 도 "안 골랐다" 로 읽는다.
    model = raw.get('model')
    if model is not None:
        if model not in NPC_MODELS:
            raise ConfigError('모르는 NPC 차종이다: %r' % (model,))
        npc['model'] = model
    color = raw.get('color')
    if color is not None:
        if color not in NPC_COLORS:
            raise ConfigError('모르는 NPC 색이다: %r' % (color,))
        npc['color'] = color

    # **스냅 결과와 주행 지시를 지운 채 돌려주지 않는다.** 전에는 여기서 빠져
    # 나가서, 설정을 저장했다 불러오면 방위가 사라지고 NPC 가 0도(동쪽)를 보고
    # 스폰됐다 — 그 방향으로 내장 AI 가 출발한다.
    if raw.get('heading') is not None:
        npc['heading'] = float(raw['heading'])
    npc['link'] = raw.get('link') or None
    npc['slot'] = raw.get('slot') or None
    if kind in DRIVING_KINDS:
        links = raw.get('route_links')
        if links:
            if not isinstance(links, (list, tuple)):
                raise ConfigError('npc.route_links 는 링크 id 목록이어야 한다: %r'
                                  % (links,))
            npc['route_links'] = [str(v) for v in links if v]
        speed = raw.get('speed_kmh')
        if speed is not None:
            npc['speed_kmh'] = _num(speed, 'npc.speed_kmh', 5.0, 120.0)
    return npc


def normalize_cue(raw):
    """차량 큐 한 항목을 검사하고 기본값을 채운다.

    **트리거마다 필요한 칸이 다르다.** 쓰이지 않는 칸은 None 으로 비워서 돌려준다
    — 화면에서 트리거를 바꿔 가며 고르는 동안 남은 값이 설정에 실려 나가면,
    저장된 큐만 보고는 무엇으로 발동하는지 읽을 수 없게 된다.
    """
    cue = copy.deepcopy(CUE_DEFAULTS)
    raw = raw or {}

    trigger = _pick(raw, 'trigger', cue['trigger'])
    if trigger not in CUE_TRIGGERS:
        raise ConfigError('모르는 큐 트리거다: %r' % (trigger,))
    action = _pick(raw, 'action', cue['action'])
    if action not in CUE_ACTIONS:
        raise ConfigError('모르는 큐 동작이다: %r' % (action,))
    cue['trigger'] = trigger
    cue['action'] = action

    target = raw.get('target')
    if action in CUE_ACTIONS_NO_TARGET:
        cue['target'] = None            # SUSPECT 에 거는 동작 — 남은 NPC 번호를 싣지 않는다(머리말의 까닭)
    elif target is None:
        raise ConfigError('큐에 대상 NPC 가 없다')
    else:
        try:
            cue['target'] = int(target)
        except (TypeError, ValueError):
            raise ConfigError('큐 대상은 NPC 번호여야 한다: %r' % (target,))
        if cue['target'] < 0:
            raise ConfigError('큐 대상이 음수다: %d' % cue['target'])

    cue['delay_sec'] = _num(
        _pick(raw, 'delay_sec', cue['delay_sec']), 'cue.delay_sec', 0.0, 120.0)

    if trigger == 'AT_S':
        cue['s'] = _num(raw.get('s'), 'cue.s', 0.0, 100000.0)
    elif trigger == 'AFTER_SIGNAL':
        plan = raw.get('plan')
        if plan is None:
            raise ConfigError('큐에 신호 계획 번호가 없다')
        try:
            cue['plan'] = int(plan)
        except (TypeError, ValueError):
            raise ConfigError('신호 계획 번호가 숫자가 아니다: %r' % (plan,))
        if cue['plan'] < 0:
            raise ConfigError('신호 계획 번호가 음수다: %d' % cue['plan'])
    elif trigger == 'EXTERNAL':
        name = raw.get('name')
        if name not in EXTERNAL_NAMES:
            raise ConfigError('모르는 외부 신호다: %r' % (name,))
        cue['name'] = name
    elif trigger == 'AFTER_ZONE':
        zone = raw.get('zone')
        if zone is None:
            raise ConfigError('큐에 주입 구간 번호가 없다')
        try:
            cue['zone'] = int(zone)
        except (TypeError, ValueError):
            raise ConfigError('주입 구간 번호가 숫자가 아니다: %r' % (zone,))
        if cue['zone'] < 0:
            raise ConfigError('주입 구간 번호가 음수다: %d' % cue['zone'])

    speed = raw.get('speed_kmh')
    if speed is not None:
        cue['speed_kmh'] = _num(speed, 'cue.speed_kmh', 5.0, 120.0)
    if action == 'SPEED' and cue['speed_kmh'] is None:
        raise ConfigError('속도 변경 큐에는 속도가 필요하다')
    return cue


# ── 저장 · 불러오기 ────────────────────────────────────────
def _safe_name(name):
    if not _NAME_OK.match(name or ''):
        raise ConfigError('이름에 쓸 수 없는 문자가 있다: %r' % name)
    # 경로 구분자와 상위 디렉터리 표기는 이름 규칙에서 이미 막히지만,
    # 저장 경로를 만들기 전에 한 번 더 확인한다.
    if os.path.sep in name or '/' in name or '..' in name:
        raise ConfigError('이름에 경로를 넣을 수 없다: %r' % name)
    return name


class PresetStore:
    """시나리오 설정 파일 보관소. 기본은 패키지의 presets/ 다."""

    def __init__(self, directory):
        self.dir = directory
        os.makedirs(self.dir, exist_ok=True)

    def path(self, name):
        return os.path.join(self.dir, _safe_name(name) + '.json')

    def list(self):
        out = []
        for entry in sorted(os.listdir(self.dir)):
            if not entry.endswith('.json'):
                continue
            full = os.path.join(self.dir, entry)
            out.append({
                'name': entry[:-5],
                'saved': time.strftime('%Y-%m-%d %H:%M',
                                       time.localtime(os.path.getmtime(full))),
                'size': os.path.getsize(full),
            })
        return out

    def save(self, name, cfg):
        cfg = normalize(cfg)
        cfg['name'] = _safe_name(name)
        cfg['saved_at'] = time.strftime('%Y-%m-%dT%H:%M:%S')
        with io.open(self.path(name), 'w', encoding='utf-8') as f:
            json.dump(cfg, f, ensure_ascii=False, indent=2)
        return cfg

    def load(self, name):
        path = self.path(name)
        if not os.path.exists(path):
            raise ConfigError('저장된 설정이 없다: %s' % name)
        with io.open(path, encoding='utf-8') as f:
            return normalize(json.load(f))

    def delete(self, name):
        path = self.path(name)
        if os.path.exists(path):
            os.remove(path)
            return True
        return False
