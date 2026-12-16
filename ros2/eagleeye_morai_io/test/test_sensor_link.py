# -*- coding: utf-8 -*-
"""센서 브리지 연결 판정 (S15P21A205-197).

여기서 지키는 것은 하나다 — **붙어 있는 차의 제어를 깎지 않는다.** `SetVehicleNetwork`
를 부르는 경로(RELINK)는 주소가 실제로 다를 때만 나와야 한다.
"""

import unittest

from eagleeye_morai_io import sensor_link
from eagleeye_morai_io.sensor_link import NONE, RELINK, RELOAD, NetRow


def rows(bridge_ip='192.168.50.2', port='9090', control_ip=None):
    """센서 3줄 + 제어 2줄. 제어 주소를 따로 줄 수 있다."""
    control_ip = bridge_ip if control_ip is None else control_ip
    return [NetRow(770, '/Ego_topic', bridge_ip, port),
            NetRow(772, '/Object_topic', bridge_ip, port),
            NetRow(776, '/lamps', bridge_ip, port),
            NetRow(771, '/ctrl_cmd', control_ip, port),
            NetRow(2817, '/ghost_ctrl_cmd', control_ip, port)]


class DecideTest(unittest.TestCase):

    def test_붙어_있고_센서도_오면_아무것도_안_한다(self):
        got = sensor_link.decide(rows(), '192.168.50.2', '9090', sensor_fresh=True)
        self.assertEqual(NONE, got.action)
        self.assertFalse(got.sets_network)

    def test_센서_주소가_다르면_다시_건다(self):
        got = sensor_link.decide(rows('127.0.0.1'), '192.168.50.2', '9090', sensor_fresh=False)
        self.assertEqual(RELINK, got.action)
        self.assertTrue(got.sets_network)
        self.assertIn('127.0.0.1', got.reason)

    def test_포트만_달라도_다시_건다(self):
        got = sensor_link.decide(rows(port='9091'), '192.168.50.2', '9090', sensor_fresh=True)
        self.assertEqual(RELINK, got.action)

    def test_주소는_맞는데_센서가_없으면_파일만_다시_건다(self):
        got = sensor_link.decide(rows(), '192.168.50.2', '9090', sensor_fresh=False)
        self.assertEqual(RELOAD, got.action)
        # 제어를 건드리지 않는 경로여야 한다 — 이것이 이 분기의 존재 이유다.
        self.assertFalse(got.sets_network)

    def test_제어_주소만_달라도_다시_걸지_않는다(self):
        """gRPC 로는 못 고치는 자리다. 넣으면 영원히 RELINK 가 걸린다(177 §1.11)."""
        got = sensor_link.decide(rows(control_ip='127.0.0.1'), '192.168.50.2', '9090',
                                 sensor_fresh=True)
        self.assertEqual(NONE, got.action)
        self.assertEqual((771, 2817), got.control_stuck)

    def test_설정을_못_읽으면_아무것도_안_한다(self):
        """빈 목록을 '주소가 다르다' 로 읽으면 멀쩡한 차의 제어를 깎는다."""
        for empty in ([], None):
            got = sensor_link.decide(empty, '192.168.50.2', '9090', sensor_fresh=False)
            self.assertEqual(NONE, got.action)

    def test_포트는_숫자로_줘도_같게_본다(self):
        got = sensor_link.decide(rows(port='9090'), '192.168.50.2', 9090, sensor_fresh=True)
        self.assertEqual(NONE, got.action)


class RowsFromSettingTest(unittest.TestCase):
    """protobuf 응답 모양만 흉내 낸다 — vendor 없이 돌아야 한다."""

    class Kinds:
        NAMES = {1: 'NETWORK_ITEM_TYPE_HOST_IP', 3: 'NETWORK_ITEM_TYPE_BRIDGE_IP',
                 6: 'NETWORK_ITEM_TYPE_BRIDGE_PORT', 8: 'NETWORK_ITEM_TYPE_MESSAGE_TOPIC'}

        @classmethod
        def Name(cls, value):                       # noqa: N802 — protobuf 쪽 이름이다
            if value not in cls.NAMES:
                raise ValueError(value)
            return cls.NAMES[value]

    class Item:
        def __init__(self, type_, value):
            self.type = type_
            self.value = value

    class Proto:
        def __init__(self, protocol, items):
            self.protocol = protocol
            self.items = items

    class Setting:
        def __init__(self, items):
            self.items = items

    def test_필드를_옮긴다(self):
        setting = self.Setting([self.Proto(771, [
            self.Item(3, '127.0.0.1'), self.Item(6, '9090'),
            self.Item(8, '/ctrl_cmd'),
            self.Item(99, '모르는 항목')])])       # 모르는 종류는 건너뛴다
        got = sensor_link.rows_from_setting(setting, self.Kinds)
        self.assertEqual(1, len(got))
        self.assertEqual(NetRow(771, '/ctrl_cmd', '127.0.0.1', '9090'), got[0])
        self.assertTrue(got[0].is_control)

    def test_빈_응답은_빈_목록(self):
        self.assertEqual([], sensor_link.rows_from_setting(self.Setting([]), self.Kinds))


class LocalIpTest(unittest.TestCase):

    def test_주소가_없으면_기본값(self):
        self.assertEqual('127.0.0.1', sensor_link.local_ip_for('', default='127.0.0.1'))

    def test_로컬_시뮬이면_로컬_주소를_돌려준다(self):
        # 패킷을 보내지 않는 UDP connect 라 시뮬레이터가 없어도 된다.
        self.assertTrue(sensor_link.local_ip_for('127.0.0.1:7789').startswith('127.'))


if __name__ == '__main__':
    unittest.main()
