# -*- coding: utf-8 -*-
"""시나리오 설정 검증 · 저장 · 불러오기 테스트.

    cd ros2/eagleeye_scenario && python -m pytest test/test_config.py -v
"""
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.runtime import config as cfgmod  # noqa: E402


def test_defaults_are_valid():
    cfg = cfgmod.normalize(cfgmod.new_config())
    assert cfg['map'] == 'R_KR_PG_KIAPI'
    assert cfg['zones'] == []
    assert cfg['patrol']['gap_m'] == 25.0


@pytest.mark.parametrize('patch,message', [
    ({'environment': {'hour': 24}}, '0 ~ 23'),
    ({'environment': {'hour': -1}}, '0 ~ 23'),
    ({'environment': {'weather': 'WEATHER_TYPE_TORNADO'}}, '모르는 날씨'),
    ({'patrol': {'gap_m': 2}}, '5 ~ 200'),
    ({'patrol': {'gap_m': 'abc'}}, '숫자'),
    ({'suspect': {'max_velocity_kmh': 500}}, '10 ~ 140'),
    ({'route': {'start': [1, 2, 3]}}, '\\[x, y\\]'),
    ({'name': '../../etc/passwd'}, '쓸 수 없는 문자'),
])
def test_bad_values_are_rejected(patch, message):
    base = cfgmod.new_config()
    base.update(patch)
    with pytest.raises(cfgmod.ConfigError, match=message):
        cfgmod.normalize(base)


def test_route_vias_default_to_empty():
    """경유점이 없는 설정은 지금까지처럼 두 점 경로다."""
    cfg = cfgmod.normalize(cfgmod.new_config())
    assert cfg['route']['vias'] == []
    # 예전에 저장해 둔 프리셋에는 `vias` 키가 아예 없다
    old = cfgmod.new_config()
    old['route'] = {'start': [1.0, 2.0], 'goal': [3.0, 4.0]}
    assert cfgmod.normalize(old)['route']['vias'] == []


def test_modes():
    """운용 모드는 둘뿐이고, 갈리는 것은 PATROL 을 누가 모는가 하나다."""
    assert set(cfgmod.MODES) == {cfgmod.MODE_COLLECT, cfgmod.MODE_DEMO}
    assert cfgmod.normalize({'mode': 'DEMO'})['mode'] == 'DEMO'
    with pytest.raises(cfgmod.ConfigError, match='모르는 운용 모드'):
        cfgmod.normalize({'mode': 'RACING'})


def test_partial_update_keeps_untouched_values():
    """부분 갱신에서 None 은 '바꾸지 말라' 다.

    그대로 덮어쓰면 뒤이은 normalize 가 공장 기본값으로 채워, 사용자가 방금 바꾼
    설정이 조용히 되돌아간다 — 모드를 DEMO 로 두고 {"mode": null} 을 보내면
    COLLECT 가 됐다.
    """
    from eagleeye_scenario.runtime.app import _deep_merge

    base = {'mode': 'DEMO', 'patrol': {'gap_m': 42.0, 'max_speed_kmh': 80.0}}
    assert _deep_merge(base, {'mode': None})['mode'] == 'DEMO'
    assert _deep_merge(base, {'patrol': {'gap_m': None}})['patrol']['gap_m'] == 42.0
    merged = _deep_merge(base, {'patrol': {'gap_m': 10.0}})
    assert merged['patrol']['gap_m'] == 10.0
    assert merged['patrol']['max_speed_kmh'] == 80.0
    assert merged['mode'] == 'DEMO'


def test_zone_defaults_come_from_type():
    zone = cfgmod.normalize_zone({'type': 'HARD_BRAKE', 'start': [1.0, 2.0]})
    spec = cfgmod.DISTURBANCE_TYPES['HARD_BRAKE']
    assert zone['magnitude'] == spec['magnitude']
    assert zone['duration'] == spec['duration']


def test_explicit_null_means_default():
    """관리 페이지의 빈 입력칸은 null 로 나간다. 기본값으로 받아야 한다.

    `dict.get(key, default)` 는 키가 있고 값이 None 이면 None 을 돌려준다.
    그대로 두면 사용자가 건드린 적도 없는 칸 때문에
    "zone.interval 는 숫자여야 한다: None" 이 뜬다.
    """
    zone = cfgmod.normalize_zone({
        'start': [1.0, 2.0], 'end': [3.0, 4.0], 'type': 'SWERVE',
        'magnitude': None, 'duration': None, 'interval': None,
    })
    spec = cfgmod.DISTURBANCE_TYPES['SWERVE']
    assert zone['interval'] == cfgmod.ZONE_DEFAULTS['interval']
    assert zone['magnitude'] == spec['magnitude']
    assert zone['duration'] == spec['duration']


def test_explicit_null_in_config_means_default():
    """설정 쪽도 같다. 어느 칸이 비어 와도 기본값으로 떨어져야 한다."""
    cfg = cfgmod.normalize({
        'seed': None, 'record': None,
        'environment': {'weather': None, 'hour': None},
        'patrol': {'gap_m': None, 'max_speed_kmh': None},
        'suspect': {'max_velocity_kmh': None, 'reaction_delay_s': None,
                    'overshoot_gain': None},
    })
    assert cfg['seed'] == cfgmod.DEFAULTS['seed']
    assert cfg['environment'] == cfgmod.DEFAULTS['environment']
    assert cfg['patrol'] == cfgmod.DEFAULTS['patrol']
    assert cfg['suspect'] == cfgmod.DEFAULTS['suspect']


def test_zone_type_must_be_known():
    with pytest.raises(cfgmod.ConfigError, match='모르는 이상주행 유형'):
        cfgmod.normalize_zone({'type': 'DRUNK', 'start': [0.0, 0.0]})


def test_every_type_has_a_situation_except_none():
    """NONE 만 situation 이 없다. 나머지는 gRPC 로 나갈 수 있어야 한다."""
    for name, spec in cfgmod.DISTURBANCE_TYPES.items():
        if name == 'NONE':
            assert spec['situation'] is None
        else:
            assert spec['situation'].startswith('DISTURBANCE_LOCATION_')


def test_swerve_alternates():
    """조향 외란은 부호를 번갈아야 사행이 된다. 한쪽으로만 주면 이탈이다."""
    assert cfgmod.DISTURBANCE_TYPES['SWERVE']['alternating'] is True
    assert cfgmod.DISTURBANCE_TYPES['HARD_BRAKE']['alternating'] is False


def test_preset_round_trip(tmp_path):
    store = cfgmod.PresetStore(str(tmp_path))
    cfg = cfgmod.new_config()
    cfg['route'] = {'start': [1.0, 2.0], 'goal': [3.0, 4.0],
                    'vias': [[5.0, 6.0], [7.0, 8.0]]}
    cfg['environment'] = {'weather': 'WEATHER_TYPE_SNOWY', 'hour': 3}
    cfg['zones'] = [cfgmod.normalize_zone(
        {'type': 'SWERVE', 'start': [1.0, 2.0], 'end': [3.0, 4.0]})]

    store.save('야간 눈길', cfg)
    assert [p['name'] for p in store.list()] == ['야간 눈길']

    back = store.load('야간 눈길')
    assert back['environment'] == {'weather': 'WEATHER_TYPE_SNOWY', 'hour': 3}
    assert back['route']['start'] == [1.0, 2.0]
    # 경유점도 같이 돌아온다 — 없으면 불러온 경로가 두 점짜리로 바뀐다
    assert back['route']['vias'] == [[5.0, 6.0], [7.0, 8.0]]
    assert len(back['zones']) == 1
    assert back['zones'][0]['type'] == 'SWERVE'

    assert store.delete('야간 눈길') is True
    assert store.list() == []


def test_preset_name_cannot_escape_the_directory(tmp_path):
    store = cfgmod.PresetStore(str(tmp_path))
    for bad in ('../escape', 'sub/dir', '..'):
        with pytest.raises(cfgmod.ConfigError):
            store.save(bad, cfgmod.new_config())


def test_preset_load_missing(tmp_path):
    store = cfgmod.PresetStore(str(tmp_path))
    with pytest.raises(cfgmod.ConfigError, match='저장된 설정이 없다'):
        store.load('없는것')
