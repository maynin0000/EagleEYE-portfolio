# -*- coding: utf-8 -*-
"""차량 채널 — 연결 없이 확인할 수 있는 것만 (S15P21A205-199).

`python-socketio` 도 백엔드도 없이 돈다. 여기서 지키는 것은 **관제 쪽 사정으로 주행 노드가
영향을 받지 않는 것**이다.
"""

import unittest

from eagleeye_comm.channel import COMMAND_TYPE, ERROR_TYPE, VehicleChannel


class ReceiveTest(unittest.TestCase):

    def setUp(self):
        self.got = []
        self.channel = VehicleChannel('http://localhost:3000', 'token',
                                      on_command=self.got.append)

    def test_명령만_넘긴다(self):
        self.channel._receive({'type': COMMAND_TYPE, 'data': {'command_type': 'START_PATROL'}})
        self.assertEqual(1, len(self.got))
        self.assertEqual(1, self.channel.received)

    def test_명령이_아니면_안_넘긴다(self):
        for other in ({'type': 'monitoring.snapshot'}, {'type': ERROR_TYPE, 'data': {'code': 'X'}},
                      {'no_type': 1}, 'not a dict', None, []):
            self.channel._receive(other)
        self.assertEqual([], self.got)
        self.assertEqual(0, self.channel.received)

    def test_콜백이_터져도_수신_스레드가_살아_있다(self):
        """여기서 예외가 나가면 socketio 수신 스레드가 죽는다 — 연결은 붙어 있는데 명령만
        조용히 안 오는 상태가 된다. 가장 찾기 어려운 고장이다."""
        def 터진다(_raw):
            raise RuntimeError('일부러')

        channel = VehicleChannel('http://localhost:3000', 'token', on_command=터진다)
        channel._receive({'type': COMMAND_TYPE, 'data': {}})     # 예외가 올라오면 실패다
        self.assertIn('RuntimeError', channel.last_error)

    def test_콜백이_없어도_받는다(self):
        channel = VehicleChannel('http://localhost:3000', 'token')
        channel._receive({'type': COMMAND_TYPE, 'data': {}})
        self.assertEqual(1, channel.received)


class SendTest(unittest.TestCase):

    def test_끊겨_있으면_버리고_센다(self):
        """끊긴 동안 쌓아 두면 붙는 순간 지난 위치가 관제 화면에 줄지어 찍힌다."""
        channel = VehicleChannel('http://localhost:3000', 'token')
        self.assertFalse(channel.send({'type': 'vehicle.heartbeat'}))
        self.assertEqual(1, channel.dropped)
        self.assertEqual(0, channel.sent)

    def test_붙기_전에는_connected_가_거짓(self):
        channel = VehicleChannel('http://localhost:3000', 'token')
        self.assertFalse(channel.connected)


class MissingModuleTest(unittest.TestCase):

    def test_socketio_가_없으면_start_가_False_다(self):
        """모듈이 없어도 노드는 떠야 한다 — 관제 연동만 꺼지고 주행은 그대로다."""
        channel = VehicleChannel('http://localhost:3000', 'token')
        channel._module = None
        self.assertFalse(channel.start())
        self.assertFalse(channel.available)
        self.assertFalse(channel.connected)

    def test_붙지_않은_채_stop_해도_조용하다(self):
        channel = VehicleChannel('http://localhost:3000', 'token')
        channel.stop()          # 예외가 올라오면 실패다


if __name__ == '__main__':
    unittest.main()
