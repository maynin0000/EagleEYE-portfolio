# -*- coding: utf-8 -*-
"""시뮬레이터가 준 액터 상태를 참값 AD 가 쓰는 형태로 옮기는 부분.

시뮬레이터도 ROS 도 필요 없다. 실제 응답 모양은 0단계 실측(2026-09-15)에서 받은
것을 그대로 옮겼다.

    cd ros2/eagleeye_scenario && python -m pytest test/test_sim_objects.py -v
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.sim.client import (UNKNOWN_OBJECT_TYPE, link_of,  # noqa: E402
                                          speed_kmh, type_of, xy_of)


def state(kind='OBJECT_TYPE_VEHICLE', x=10.0, y=-20.0, kmh=28.5, link='A219AR140001'):
    """GetAllActorsState 응답 한 건. 실측에서 온 모양 그대로다."""
    out = {
        'actor_info': {'id': {'value': '1'}, 'object_type': kind},
        'transform': {'location': {'x': x, 'y': y, 'z': 0.0},
                      'rotation': {'x': 0.0, 'y': 0.0, 'z': -47.1}},
        'velocity': {'x': kmh, 'y': 0.0, 'z': 0.0},
    }
    if link is not None:
        out['vehicle_state'] = {'current_link_info': {'id': {'value': link},
                                                      'waypoint_idx': 12}}
    return out


# ── 종류 ───────────────────────────────────────────────────
def test_each_kind_maps_to_the_ad_convention():
    """0 = 사람 · 1, 2 = 차량. ACC 가 이 값으로 정지 거리를 고른다."""
    assert type_of(state('OBJECT_TYPE_PEDESTRIAN')) == 0
    assert type_of(state('OBJECT_TYPE_VEHICLE')) == 1
    assert type_of(state('OBJECT_TYPE_OBSTACLE')) == 2


def test_obstacle_is_not_dropped():
    """장애물을 ACC 가 무시하는 값(3 초과)으로 넘기면 안 된다.

    `check_object` 는 0 · 1 · 2 · 3 외에는 `continue` 로 건너뛴다. 그러면
    도로 위 고장차 앞에서 감속을 아예 하지 않는다.
    """
    assert type_of(state('OBJECT_TYPE_OBSTACLE')) in (0, 1, 2, 3)


def test_unknown_kind_falls_back_to_vehicle():
    """모르는 종류를 무시하면 그 앞에서 안 선다. 차량으로 보는 편이 안전하다."""
    assert type_of(state('OBJECT_TYPE_SPAWN_POINT')) == UNKNOWN_OBJECT_TYPE
    assert type_of({}) == UNKNOWN_OBJECT_TYPE
    assert type_of(state(None)) == UNKNOWN_OBJECT_TYPE


# ── 링크 ───────────────────────────────────────────────────
def test_link_is_read_when_present():
    assert link_of(state(link='A219AR140001')) == 'A219AR140001'


def test_link_is_blank_when_absent():
    """NPC 나 로딩 직후에는 링크 정보가 없다. 기록이 깨지면 안 된다."""
    assert link_of(state(link=None)) == ''
    assert link_of({}) == ''


# ── 단위 ───────────────────────────────────────────────────
def test_velocity_is_already_kmh():
    """`ActorState.velocity` 는 km/h 다. 3.6 을 곱하면 안 된다 (실측)."""
    assert speed_kmh(state(kmh=28.5)) == 28.5


def test_position_is_read_from_transform():
    assert xy_of(state(x=948.1, y=-1045.8)) == (948.1, -1045.8)
