# -*- coding: utf-8 -*-
"""대량 수집의 **변동 요소** — 무엇을 고정하고 무엇을 흔드는가.

유형이 정한 것(옆 차선 · 직선 · 회전)은 100회 동안 같고, 나머지는 매번 조금씩
달라야 한다. 그러지 않으면 100 세트가 사실상 한 세트다. 반대로 특정 요소를
고정하고 싶을 때도 있다 — "날씨는 맑음으로 고정하고 위치와 속도만 흔든다".

    고정(fixed)  값 하나를 100회 동안 그대로 쓴다
    변동(vary)   범위 또는 선택지 안에서 run 마다 뽑는다

## 뽑기는 seed 에서 나온다

`seed` 는 지금까지 설정에 저장만 되고 아무것도 흔들지 않았다
(`docs/RUN_ARTIFACT.md` — "seed 는 실제로 무언가를 흔들어야 한다"). 여기서
처음 실효화된다.

**run 마다 독립된 난수원을 파생한다.** 배치 난수원 하나로 순서대로 뽑으면
3번째 run 만 다시 돌릴 수 없다 — 앞의 두 번을 같은 순서로 다시 뽑아야 같은
값이 나오기 때문이다. `seed:index` 로 파생하면 run 하나를 단독으로 재현할 수
있고, 그 문자열을 `meta.json` 에 남긴다.
"""
from __future__ import annotations

import copy
import random

from . import config as cfgmod
from . import traffic

# 요소 종류
CHOICE = 'choice'
INT_RANGE = 'int_range'
FLOAT_RANGE = 'float_range'
CATALOG = 'catalog'        # 유형이 만든 위치 후보 목록에서 뽑는다

MODE_FIXED = 'fixed'
MODE_VARY = 'vary'
MODES = (MODE_FIXED, MODE_VARY)

# ── 요소 목록 ──────────────────────────────────────────────
#
# 유형은 이 중 무엇을 쓸지만 고른다 (`runtime/kinds.py`). 요소를 여기 한 곳에
# 모아 두면 유형이 늘어도 관리 페이지가 같은 표를 그린다.
#
# `default` 는 변동 범위의 기본값이다. **범위를 좁게 잡지 않는다** — 데이터가
# 한 점에 몰리면 흔드는 뜻이 없다. 다만 실측으로 절벽이 확인된 값은 그 위에서만
# 흔든다 (`avoid_start_m` 45 m 아래는 기동이 성립하지 않는다 — config.py 참고).
#
# `nullable` 은 **비워 두는 것이 뜻인** 요소다. 이상주행의 크기·지속·간격이
# 그렇다 — 값을 적지 않으면 주입 유형이 정한 기본값을 쓴다. 0 을 적는 것과는
# 다르다. 화면은 `null_hint` 를 빈 칸의 안내 문구로 적는다.
FACTORS = {
    'location': {
        'label': '맵 상 위치',
        'kind': CATALOG,
        'doc': '유형 조건을 만족하는 구간 중에서 뽑는다. 고정하면 같은 곳만 반복한다.',
    },
    'drive_m': {
        'label': '주행 거리',
        'kind': FLOAT_RANGE,
        'lo': 60.0, 'hi': 1200.0, 'unit': 'm',
        'default': [180.0, 400.0],
        'doc': '이만큼 달린다. 후보가 짧으면 앞으로 길을 이어 늘린다.',
    },
    'suspect_kmh': {
        'label': 'SUSPECT 목표 속도',
        'kind': FLOAT_RANGE,
        'lo': 10.0, 'hi': 100.0, 'unit': 'km/h',
        'default': [30.0, 50.0],
        'doc': '참값 AD 의 프로파일 상한. 실제 속도는 곡률이 더 낮출 수 있다.',
    },
    'gap_m': {
        'label': 'PATROL 추적 간격',
        'kind': FLOAT_RANGE,
        'lo': 8.0, 'hi': 100.0, 'unit': 'm',
        'default': [18.0, 35.0],
        'doc': '카메라에 담기는 구도가 이 값으로 갈린다. 흔들면 거리 다양성이 생긴다.',
    },
    'weather': {
        'label': '날씨',
        'kind': CHOICE,
        'choices': list(cfgmod.WEATHER_TYPES),
        'labels': dict(cfgmod.WEATHER_TYPES),
        'doc': '변동으로 두면 선택지 중에서 뽑는다. 선택지를 좁혀 둘 수도 있다.',
    },
    'hour': {
        'label': '시간대',
        'kind': INT_RANGE,
        'lo': 0, 'hi': 23, 'unit': '시',
        'default': [19, 23],
        'doc': '명세는 야간 기준이고 SC-00 만 주간이다. 기본 범위를 야간으로 둔다.',
    },
    'lane_side': {
        'label': 'SUSPECT 차선',
        'kind': CHOICE,
        'choices': ['SAME', 'RIGHT_1', 'LEFT_1'],
        'labels': {'SAME': '같은 차선', 'RIGHT_1': '1칸 우측', 'LEFT_1': '1칸 좌측'},
        'doc': 'PATROL 기준이다. 이 값이 유형의 정체성이므로 보통 고정한다.',
    },
    'road_shape': {
        'label': '도로 형상',
        'kind': CHOICE,
        'choices': ['ANY', 'STRAIGHT_ONLY'],
        'labels': {'ANY': '직선·곡선 모두', 'STRAIGHT_ONLY': '직선 도로만'},
        'doc': ('기본은 직선·곡선을 가리지 않는다. `직선 도로만` 으로 두면 곧은 '
                '구간에서만 뽑고 늘릴 때도 곧은 길만 잇는다 — 직선 주행 유형과 '
                '같은 잣대다. **변동으로 두면 직선 후보만 남는다** — 후보 목록은 '
                '배치마다 한 번 만들어서, 넓게 두면 `직선 도로만` 인 run 이 굽은 '
                '자리에서 뽑힌다.'),
    },
    'lane_change_side': {
        'label': '차선 변경 방향',
        'kind': CHOICE,
        'choices': ['LEFT', 'RIGHT'],
        'labels': {'LEFT': '좌측으로', 'RIGHT': '우측으로'},
        'doc': ('SUSPECT 가 어느 쪽으로 바꾸는가. `SUSPECT 차선` 과 묶여 도착 '
                '차선이 정해진다 — 1칸 우측에서 좌측으로 바꾸면 PATROL 차선 '
                '앞으로 끼어든다.'),
    },
    'change_at_m': {
        'label': '차선 변경 시작 거리',
        'kind': FLOAT_RANGE,
        'lo': 10.0, 'hi': 200.0, 'unit': 'm',
        'default': [25.0, 60.0],
        'doc': 'SUSPECT 가 출발해 이만큼 곧게 달린 뒤 차선을 바꾸기 시작한다.',
    },
    'turn_side': {
        'label': '회전 방향',
        'kind': CHOICE,
        'choices': ['LEFT', 'RIGHT'],
        'labels': {'LEFT': '좌회전', 'RIGHT': '우회전'},
        'doc': '맵에 그 방향 후보가 없으면 시작 전에 알린다.',
    },
    'npc_count': {
        'label': '주변 NPC 대수',
        'kind': INT_RANGE,
        'lo': 0, 'hi': traffic.MAX_NPCS, 'unit': '대',
        'default': [0, 3],
        'doc': ('SUSPECT·PATROL 의 앞·뒤·옆에 주행 NPC 를 놓아 주변 트래픽을 '
                '흉내낸다. 자리는 %d개이고 맵에 옆 차선이 없으면 그만큼 덜 선다.'
                % traffic.MAX_NPCS),
    },
    'npc_variety': {
        'label': '주변 NPC 겉모습',
        'kind': CHOICE,
        'choices': ['MIXED', 'UNIFORM'],
        'labels': {'MIXED': 'NPC 마다 섞는다', 'UNIFORM': '한 가지로 통일'},
        'doc': ('섞으면 차종 %d종과 색 %d가지에서 NPC 마다 뽑는다 '
                '(`config.NPC_MODELS` · `NPC_COLORS`) — 100 run 이 전부 같은 '
                '파란 세단이면 트래픽이 아니라 같은 차의 복제다. 통일하면 '
                '지금까지의 배치와 같은 차가 선다. **뽑기도 시드에서 나오므로** '
                '같은 시드면 같은 차들이다. 빨강은 SUSPECT 와 같은 색이라 '
                '뽑기에서 뺀다.'
                % (len(traffic.MIX_MODELS), len(traffic.MIX_COLORS))),
    },
    'npc_speed_kmh': {
        'label': '주변 NPC 속도',
        'kind': FLOAT_RANGE,
        'lo': 10.0, 'hi': 100.0, 'unit': 'km/h',
        'nullable': True,
        'null_hint': 'SUSPECT 목표 속도',
        'default': [30.0, 50.0],
        'doc': ('주변 트래픽의 **기준** 속도다. 비우면 그 run 의 SUSPECT 목표 '
                '속도를 기준으로 쓴다 — 지금까지의 배치가 그랬다. SUSPECT 를 '
                '흔들면서 트래픽은 한 속도로 두고 싶을 때 건다. '
                '자리마다 배수가 붙어 앞차는 기준의 1.00~1.20배, 뒤차는 '
                '0.80~1.00배, 옆차는 0.80~1.20배로 갈린다 '
                '(`runtime/traffic.py` 의 `SPEED_SCALE`) — 앞차가 더 느리면 '
                'SUSPECT 가 따라잡아 들이받고 뒤차가 더 빠르면 PATROL 을 밀기 '
                '때문이다. 상한 100 은 배수를 곱해도 NPC 속도 한계(120 km/h)를 '
                '넘지 않는 값이다.'),
    },
    'disturbance': {
        'label': '이상주행 주입',
        'kind': CHOICE,
        'choices': list(cfgmod.DISTURBANCE_TYPES),
        'labels': {k: v['label'] for k, v in cfgmod.DISTURBANCE_TYPES.items()},
        'doc': '기본은 없음(정상 주행)이다. 유형별 정상 데이터를 모으는 것이 먼저다.',
    },
    # ── 주입 세기 · 지속 · 간격 ──
    #
    # 수동 실행의 세 칸(`크기 · 지속 초 · 반복 간격 초`)과 같은 값이고 범위도
    # 같다 (`config.normalize_zone`) — 대량 수집만 다른 잣대를 쓰면 같은
    # 이상주행이 수동이냐 배치냐로 갈린다.
    #
    # 세 요소 모두 **비울 수 있다** (`nullable`). 비우면 주입 유형이 정한
    # 기본값을 쓴다 — 유형마다 다른 세기(급제동 0.7 · 사이드브레이크 1.0)를
    # 그대로 쓰고 싶을 때다. 기본은 아래 `DEFAULT_SETTINGS` 의 값이다.
    'disturbance_magnitude': {
        'label': '이상주행 크기',
        'kind': FLOAT_RANGE,
        'lo': -2.0, 'hi': 2.0, 'step': 0.05,
        'nullable': True,
        'null_hint': '유형 기본값',
        'default': [0.1, 0.5],
        'doc': ('주입 입력의 크기다 — 사행이면 조향, 급제동이면 제동 입력에 '
                '실린다. 비우면 유형 기본값(사행 0.5 · 급제동 0.7 · 급가속 '
                '0.8 · 사이드브레이크 1.0)을 쓴다. **사행은 부호를 번갈아 '
                '쏘므로** (`runtime/zones.py`) 음수로 두어도 방향이 아니라 '
                '크기만 바뀐다.'),
    },
    'disturbance_duration': {
        'label': '이상주행 지속',
        'kind': FLOAT_RANGE,
        'lo': 0.0, 'hi': 10.0, 'unit': '초', 'step': 0.1,
        'nullable': True,
        'null_hint': '유형 기본값',
        'default': [0.4, 1.2],
        'doc': ('펄스 한 발이 이만큼 유지된다. 비우면 유형 기본값(0.6~0.8초)을 '
                '쓴다. 끄는 enum 이 없어 해제는 이 시간의 만료뿐이다.'),
    },
    'disturbance_interval': {
        'label': '이상주행 반복 간격',
        'kind': FLOAT_RANGE,
        'lo': 0.2, 'hi': 60.0, 'unit': '초', 'step': 0.1,
        'nullable': True,
        'null_hint': '유형 기본값',
        'default': [1.0, 4.0],
        'doc': ('구간 안에서 이 간격으로 한 발씩 쏜다. 비우면 3초다 '
                '(`config.ZONE_DEFAULTS`). 배치의 구간은 경로 전체를 덮으므로 '
                '**주입이 얼마나 잦은가를 정하는 것이 이 값**이다.'),
    },
}

# 요소마다의 기본 설정. 고정이 기본인 것은 "유형의 정체성" 이거나 "보통 안
# 흔드는 것" 이다.
DEFAULT_SETTINGS = {
    'location': {'mode': MODE_VARY},
    'drive_m': {'mode': MODE_VARY},
    'suspect_kmh': {'mode': MODE_VARY},
    'gap_m': {'mode': MODE_VARY},
    'weather': {'mode': MODE_FIXED, 'value': 'WEATHER_TYPE_SUNNY'},
    'hour': {'mode': MODE_FIXED, 'value': 14},
    'lane_side': {'mode': MODE_FIXED, 'value': 'RIGHT_1'},
    # **지금까지의 배치와 같은 기본값이다.** 직선·곡선을 가리지 않던 유형에
    # 조용히 직선만 남으면 걸어 둔 사람의 데이터가 달라진다.
    'road_shape': {'mode': MODE_FIXED, 'value': 'ANY'},
    # 유형의 정체성이라 고정이 기본이다 (`lane_side` 와 같은 까닭).
    'lane_change_side': {'mode': MODE_FIXED, 'value': 'RIGHT'},
    'turn_side': {'mode': MODE_FIXED, 'value': 'RIGHT'},
    'disturbance': {'mode': MODE_FIXED, 'value': 'NONE'},
    # **주입 유형의 기본값보다 약하고 잦다.** 유형 표의 값(사행 0.5 · 0.8초 ·
    # 3초 간격)은 한 발이 크고 뜸해서 주입 순간만 튀고 그 사이는 정상 주행과
    # 같다. 대량 수집은 "이상주행 구간" 을 통째로 모으는 것이라 약한 입력을
    # 자주 거는 쪽이 맞다.
    #
    # 유형마다 다른 세기를 그대로 쓰려면 칸을 **비운다** (`nullable`).
    'disturbance_magnitude': {'mode': MODE_FIXED, 'value': 0.1},
    'disturbance_duration': {'mode': MODE_FIXED, 'value': 0.6},
    'disturbance_interval': {'mode': MODE_FIXED, 'value': 1.5},
    # **0대가 기본이다.** 지금까지의 배치가 NPC 없이 돌았으므로, 걸지 않은
    # 사람에게 조용히 트래픽이 생기면 안 된다.
    'npc_count': {'mode': MODE_FIXED, 'value': 0},
    # **섞는 것이 기본이다.** `npc_count` 와 달리 이것은 대수를 이미 건 사람에게만
    # 뜻이 있고, 그 사람이 원한 것은 주변 트래픽이지 같은 차 여러 대가 아니다.
    # 지금까지와 같은 그림이 필요하면 `한 가지로 통일` 로 둔다.
    'npc_variety': {'mode': MODE_FIXED, 'value': 'MIXED'},
    # **비우는 것이 기본이다.** 지금까지의 배치는 SUSPECT 목표 속도에서 NPC
    # 속도를 냈으므로, 걸지 않은 사람의 트래픽이 조용히 달라지면 안 된다.
    'npc_speed_kmh': {'mode': MODE_FIXED, 'value': None},
}


def spec(key):
    if key not in FACTORS:
        raise cfgmod.ConfigError('모르는 변동 요소다: %r' % (key,))
    return FACTORS[key]


def default_setting(key, defaults=None):
    """요소 하나의 기본 설정. `defaults` 는 **유형이 덮어쓴 것**이다.

    같은 요소라도 유형에 따라 기본이 다르다 — `SUSPECT 차선` 은 옆 차선 주행의
    정체성이라 `1칸 우측` 이 기본이지만, 차선 변경에서는 시작 차선일 뿐이라
    `같은 차선` 에서 시작하는 것이 예사다 (`kinds.CollectionKind.FACTOR_DEFAULTS`).
    """
    given = (defaults or {}).get(key)
    out = copy.deepcopy(given or DEFAULT_SETTINGS.get(key) or {'mode': MODE_VARY})
    sp = spec(key)
    out.setdefault('mode', MODE_VARY)
    if out['mode'] == MODE_VARY and sp['kind'] in (INT_RANGE, FLOAT_RANGE):
        out.setdefault('range', list(sp['default']))
    if out['mode'] == MODE_FIXED and 'value' not in out:
        out['value'] = _first_value(sp)
    return out


def _first_value(sp):
    # 비울 수 있는 요소는 **빈 값이 곧 뜻**이다 (`nullable` — "유형 기본값").
    if sp.get('nullable'):
        return None
    if sp['kind'] == CHOICE:
        return sp['choices'][0]
    if sp['kind'] in (INT_RANGE, FLOAT_RANGE):
        return sp['default'][0]
    return None


def normalize_setting(key, raw, defaults=None):
    """요소 설정 하나를 검사하고 기본값을 채운다. 잘못된 값은 ConfigError.

    **비어 있는 칸을 조용히 기본값으로 바꾸지 않는다** — 고정을 골랐는데 값이
    없으면 그 자리에서 알린다. 관리 페이지가 빈 칸을 `null` 로 보내므로
    `config._pick` 과 같은 이유로 None 도 "없음" 으로 읽는다.
    """
    sp = spec(key)
    raw = raw or {}
    mode = raw.get('mode') or MODE_VARY
    if mode not in MODES:
        raise cfgmod.ConfigError('%s — 모르는 모드다: %r' % (sp['label'], mode))
    out = {'mode': mode}

    if mode == MODE_FIXED:
        # 비울 수 있는 요소는 **빈 칸과 안 보낸 것이 다르다.** 빈 칸(`null`)은
        # "유형 기본값으로 쏴라" 는 뜻이라 기본값으로 메우면 그 뜻이 사라진다.
        # 키가 아예 없는 것은 화면이 그 칸을 그리지도 않은 것이므로 기본값이다.
        if 'value' in raw and sp.get('nullable'):
            value = raw['value']
        else:
            value = raw.get('value')
            if value is None:
                value = default_setting(key, defaults).get('value')
        out['value'] = _check_value(key, sp, value)
        return out

    # 변동 — 범위 또는 선택지
    if sp['kind'] in (INT_RANGE, FLOAT_RANGE):
        rng = raw.get('range') or sp['default']
        if not isinstance(rng, (list, tuple)) or len(rng) != 2:
            raise cfgmod.ConfigError('%s — 범위는 [최소, 최대] 여야 한다: %r'
                                     % (sp['label'], rng))
        lo = _check_value(key, sp, rng[0])
        hi = _check_value(key, sp, rng[1])
        if lo > hi:
            raise cfgmod.ConfigError('%s — 범위가 뒤집혔다: %s ~ %s'
                                     % (sp['label'], lo, hi))
        out['range'] = [lo, hi]
    elif sp['kind'] == CHOICE:
        picks = raw.get('choices') or list(sp['choices'])
        bad = [p for p in picks if p not in sp['choices']]
        if bad:
            raise cfgmod.ConfigError('%s — 모르는 선택지다: %s'
                                     % (sp['label'], ' · '.join(map(str, bad))))
        if not picks:
            raise cfgmod.ConfigError('%s — 뽑을 선택지가 없다' % sp['label'])
        out['choices'] = list(picks)
    return out


def _check_value(key, sp, value):
    # 빈 값을 허용하는 요소는 None 을 그대로 둔다 — 값을 정하는 것은 주입
    # 유형이다 (`config.normalize_zone` 이 유형 기본값으로 채운다). 변동으로
    # 두면 범위의 양 끝이 여기 오므로 None 이 오지 않는다.
    if value is None and sp.get('nullable'):
        return None
    if sp['kind'] == CHOICE:
        if value not in sp['choices']:
            raise cfgmod.ConfigError('%s — 모르는 값이다: %r' % (sp['label'], value))
        return value
    if sp['kind'] == INT_RANGE:
        try:
            out = int(value)
        except (TypeError, ValueError):
            raise cfgmod.ConfigError('%s — 정수여야 한다: %r' % (sp['label'], value))
        if not (sp['lo'] <= out <= sp['hi']):
            raise cfgmod.ConfigError('%s — %s ~ %s 범위여야 한다: %s'
                                     % (sp['label'], sp['lo'], sp['hi'], out))
        return out
    if sp['kind'] == FLOAT_RANGE:
        try:
            out = float(value)
        except (TypeError, ValueError):
            raise cfgmod.ConfigError('%s — 숫자여야 한다: %r' % (sp['label'], value))
        if not (sp['lo'] <= out <= sp['hi']):
            raise cfgmod.ConfigError('%s — %g ~ %g 범위여야 한다: %g'
                                     % (sp['label'], sp['lo'], sp['hi'], out))
        return out
    # CATALOG — 값의 뜻은 유형이 정한다. 여기서는 손대지 않는다.
    return value


def normalize_settings(keys, raw, defaults=None):
    """유형이 쓰는 요소만 남겨 정규화한다. 모르는 키는 버린다."""
    raw = raw or {}
    out = {}
    for key in keys:
        given = raw.get(key)
        out[key] = (normalize_setting(key, given, defaults) if given
                    else default_setting(key, defaults))
    return out


def run_random(seed, index):
    """run 하나의 난수원. **배치 난수원을 순서대로 쓰지 않는다.**

    순서대로 쓰면 3번째 run 을 단독으로 다시 돌릴 수 없다. `seed:index` 로
    파생하면 그 run 만 재현된다 — 그 문자열이 `meta.json` 의 `run_seed` 다.
    """
    return random.Random(run_seed(seed, index))


def run_seed(seed, index):
    return '%s:%d' % (seed, int(index))


def sample(key, setting, rng, catalog=None, defaults=None):
    """요소 하나를 뽑는다. 고정이면 그 값, 변동이면 난수로."""
    sp = spec(key)
    setting = setting or default_setting(key, defaults)
    if sp['kind'] == CATALOG:
        return _sample_catalog(key, sp, setting, rng, catalog)
    if setting['mode'] == MODE_FIXED:
        return setting['value']
    if sp['kind'] == CHOICE:
        return rng.choice(setting.get('choices') or sp['choices'])
    lo, hi = setting.get('range') or sp['default']
    if sp['kind'] == INT_RANGE:
        return rng.randint(int(lo), int(hi))
    return round(rng.uniform(float(lo), float(hi)), 2)


def _sample_catalog(key, sp, setting, rng, catalog):
    if not catalog:
        raise cfgmod.ConfigError(
            '%s — 이 맵에서 조건을 만족하는 구간을 찾지 못했다' % sp['label'])
    if setting['mode'] == MODE_FIXED:
        value = setting.get('value')
        # 고정은 후보 목록의 번호로 받는다. 맵이 바뀌면 뜻이 달라지므로
        # 범위를 벗어나면 조용히 되돌리지 않고 알린다.
        try:
            index = int(value)
        except (TypeError, ValueError):
            raise cfgmod.ConfigError('%s — 후보 번호여야 한다: %r'
                                     % (sp['label'], value))
        if not (0 <= index < len(catalog)):
            raise cfgmod.ConfigError('%s — 후보 %d개 중 %d번은 없다'
                                     % (sp['label'], len(catalog), index))
        return catalog[index]
    return catalog[rng.randrange(len(catalog))]


def resolve(keys, settings, rng, catalog=None, defaults=None):
    """유형이 쓰는 요소 전체를 뽑는다. {요소: 값}."""
    return {key: sample(key, (settings or {}).get(key), rng,
                        catalog=catalog if spec(key)['kind'] == CATALOG else None,
                        defaults=defaults)
            for key in keys}


def describe(keys, defaults=None):
    """관리 페이지에 보낼 요소 설명. JSON 으로 그대로 나간다."""
    out = {}
    for key in keys:
        sp = dict(spec(key))
        sp['default_setting'] = default_setting(key, defaults)
        out[key] = sp
    return out
