# -*- coding: utf-8 -*-
"""센서 부착 — 요청 본문을 **MORAI 디스크립터와 직접 대조**한다.

`AddSensorParam` 의 필드는 `vehicle_id` 인데 코드가 `actor_info` 를 보내고 있었다.
다른 Actor RPC 는 거의 다 `actor_info` 라 눈으로는 안 보인다. 틀린 이름은
시뮬레이터에 닿기도 전에 직렬화 단계에서 깨지는데, 그 예외를 `soft()` 가 삼켜
**"센서 부착 실패" 만 남고 원인이 사라졌다.** 그래서 센서가 한 번도 붙지 않았고,
MORAI GUI 가 구성 파일에서 읽어 들인 센서를 보여 주는 동안에는 그 사실이 가려져
있었다.

디스크립터는 레포 안 파일이라 **시뮬레이터 없이** 확인된다.
"""
from __future__ import annotations

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.sim import world as W                        # noqa: E402
from eagleeye_scenario.sim.client import (SENSOR, default_tester_dir)  # noqa: E402


def load_catalog():
    base = default_tester_dir()
    if not base:
        return None
    desc = os.path.join(base, 'descriptors', 'morai.desc')
    if not os.path.isfile(desc):
        return None
    if base not in sys.path:
        sys.path.insert(0, base)
    try:
        import catalog
    except ImportError:
        return None
    return catalog.load_descriptor_set(desc)


class FakeSim:
    """`SimClient.actor()` 만 흉내 낸다. 네트워크는 쓰지 않는다."""

    key = 'eagleeye-scenario'

    def actor(self, vid):
        return {'id': {'value': str(vid)}, 'object_type': 'OBJECT_TYPE_VEHICLE',
                'client_key': self.key}


SPEC = {'type': 'SENSOR_TYPE_GPS', 'unique_id': 2, 'period': 0.1,
        'position': [1.368, 0.03, 1.214], 'rotation': [0.0, 0.0, 0.0],
        'udp': {'destinationPort': 9094, 'hostPort': 10094}}


class Request(unittest.TestCase):

    def test_필드_이름이_vehicle_id_다(self):
        body = W.add_sensor_request(FakeSim(), '0', SPEC)
        self.assertIn('vehicle_id', body)
        self.assertNotIn('actor_info', body, 'AddSensor 만 이름이 다르다')
        self.assertEqual(sorted(body), ['sensor_type', 'transform', 'vehicle_id'])

    def test_디스크립터가_실제로_받아_준다(self):
        cat = load_catalog()
        if cat is None:
            self.skipTest('morai.desc 를 찾지 못했다')
        from google.protobuf import json_format

        method = cat.method(SENSOR + 'AddSensor')
        cls = cat.message_class(method['input_type'])
        body = W.add_sensor_request(FakeSim(), '0', SPEC)
        # 틀린 이름이면 여기서 ParseError 가 난다 — 예전 코드가 그랬다
        json_format.ParseDict(body, cls())

    def test_옛_이름은_거부된다(self):
        """회귀 방지 — `actor_info` 로 되돌리면 이 시험이 먼저 잡는다."""
        cat = load_catalog()
        if cat is None:
            self.skipTest('morai.desc 를 찾지 못했다')
        from google.protobuf import json_format
        from google.protobuf.json_format import ParseError

        method = cat.method(SENSOR + 'AddSensor')
        cls = cat.message_class(method['input_type'])
        body = W.add_sensor_request(FakeSim(), '0', SPEC)
        body['actor_info'] = body.pop('vehicle_id')
        with self.assertRaises(ParseError):
            json_format.ParseDict(body, cls())

    def test_위치와_자세를_그대로_싣는다(self):
        body = W.add_sensor_request(FakeSim(), '0', SPEC)
        loc = body['transform']['location']
        self.assertAlmostEqual(loc['x'], 1.368)
        self.assertAlmostEqual(loc['z'], 1.214)
        self.assertEqual(body['sensor_type'], 'SENSOR_TYPE_GPS')
        self.assertEqual(body['vehicle_id']['id']['value'], '0')


class OtherRpcs(unittest.TestCase):
    """나머지 RPC 도 같은 실수가 없는지 한 번에 본다."""

    # (메서드, 최상위 키) — 코드가 실제로 보내는 것
    EXPECTED = {
        'morai_sim_api.actor.Actor/ControlVehicle': 'actor_info',
        'morai_sim_api.actor.Actor/SetAI': 'actor_info',
        'morai_sim_api.actor.Actor/SetTransform': 'actor_info',
        'morai_sim_api.actor.Actor/SetVehicleGear': 'actor_info',
        'morai_sim_api.actor.Actor/SetVehicleDisturbance': 'actor_info',
        'morai_sim_api.actor.Actor/SetVehicleDestination': 'actor_info',
        # 최상위 이름은 맞았는데 **안쪽 종류가 틀려** 한 번도 안 나간 RPC 다.
        # 본문 전체는 `test/test_npc_route.py` 가 디스크립터와 대조한다.
        'morai_sim_api.actor.Actor/SetVehicleRoute': 'actor_info',
        'morai_sim_api.actor.Actor/SpawnVehicle': 'spawn_info',
        'morai_sim_api.sensor.Sensor/AddSensor': 'vehicle_id',
    }

    def test_보내는_키가_디스크립터에_있다(self):
        cat = load_catalog()
        if cat is None:
            self.skipTest('morai.desc 를 찾지 못했다')
        for full, key in self.EXPECTED.items():
            cls = cat.message_class(cat.method(full)['input_type'])
            names = [f.name for f in cls.DESCRIPTOR.fields]
            self.assertIn(key, names, '%s 가 %s 를 안 받는다 — %s' % (full, key, names))

    def test_actor_를_그대로_넣는_RPC(self):
        """`DestroyActor`·`GetVehicleSpec`·`GetSensorInfos` 는 ObjectInfo 자체를 받는다."""
        cat = load_catalog()
        if cat is None:
            self.skipTest('morai.desc 를 찾지 못했다')
        from google.protobuf import json_format
        for full in ('morai_sim_api.actor.Actor/DestroyActor',
                     'morai_sim_api.actor.Actor/GetVehicleSpec',
                     'morai_sim_api.sensor.Sensor/GetSensorInfos'):
            cls = cat.message_class(cat.method(full)['input_type'])
            json_format.ParseDict(FakeSim().actor('0'), cls())


if __name__ == '__main__':
    unittest.main()
