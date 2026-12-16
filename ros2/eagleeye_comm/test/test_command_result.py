# -*- coding: utf-8 -*-
"""명령 결과 판정 (S15P21A205-200).

지키는 것 — **메시지를 받은 것만으로 COMPLETED 를 보내지 않는다.** 판단 노드의 상태가
기대한 대로 바뀌어야 성공이고, 제한 시간 안에 안 바뀌면 실패다(백엔드 요구 §11).
"""

import unittest

from eagleeye_comm import command_result, payload
from eagleeye_comm.command_result import COMPLETED, FAILED, CommandWatch


class WatchTest(unittest.TestCase):

    def setUp(self):
        self.watch = CommandWatch()

    def test_상태가_바뀌어야_완료다(self):
        self.assertIsNone(self.watch.start('c1', 'START_PATROL', now=0.0))
        self.assertEqual(1, len(self.watch))
        # 아직 순찰 전이면 아무것도 끝나지 않는다
        self.assertEqual([], self.watch.on_status(payload.IDLE, now=1.0))
        done = self.watch.on_status(payload.PATROLLING, now=2.0)
        self.assertEqual([('c1', COMPLETED, None)], [tuple(d) for d in done])
        self.assertEqual(0, len(self.watch))

    def test_제한_시간이_지나면_실패다(self):
        self.watch.start('c1', 'START_PATROL', now=0.0)
        self.assertEqual([], self.watch.on_tick(now=29.9))
        late = self.watch.on_tick(now=30.0)
        self.assertEqual([('c1', FAILED, command_result.REASON_TIMEOUT)],
                         [tuple(x) for x in late])

    def test_복귀는_두_상태를_다_받는다(self):
        """쫓다 복귀하면 RETURNING 을 거치지만, 이미 경로 위면 곧장 PATROLLING 이다."""
        self.watch.start('c1', 'RETURN_TO_PATROL', now=0.0)
        self.assertEqual(1, len(self.watch.on_status(payload.RETURNING, now=1.0)))
        self.watch.start('c2', 'RETURN_TO_PATROL', now=0.0)
        self.assertEqual(1, len(self.watch.on_status(payload.PATROLLING, now=1.0)))

    def test_복귀는_90초를_준다(self):
        self.watch.start('c1', 'RETURN_TO_PATROL', now=0.0)
        self.assertEqual([], self.watch.on_tick(now=89.0))
        self.assertEqual(1, len(self.watch.on_tick(now=90.0)))

    def test_정지는_IDLE_을_본다(self):
        self.watch.start('c1', 'STOP_PATROLLING', now=0.0)
        self.assertEqual([], self.watch.on_status(payload.PATROLLING, now=1.0))
        self.assertEqual(1, len(self.watch.on_status(payload.IDLE, now=2.0)))

    def test_모르는_명령은_그_자리에서_실패다(self):
        got = self.watch.start('c1', 'DO_SOMETHING', now=0.0)
        self.assertEqual((('c1'), FAILED, command_result.REASON_UNKNOWN), tuple(got))
        self.assertEqual(0, len(self.watch))

    def test_번호_없는_명령은_지켜보지_않는다(self):
        """시험 도구가 번호 없이 낼 수 있다 — 보고할 곳이 없다."""
        self.assertIsNone(self.watch.start('', 'START_PATROL', now=0.0))
        self.assertEqual(0, len(self.watch))

    def test_여러_명령이_같은_상태로_끝날_수_있다(self):
        self.watch.start('c1', 'START_PATROL', now=0.0)
        self.watch.start('c2', 'START_PATROL', now=0.0)
        self.assertEqual(2, len(self.watch.on_status(payload.PATROLLING, now=1.0)))

    def test_끝난_명령은_다시_안_끝난다(self):
        self.watch.start('c1', 'START_PATROL', now=0.0)
        self.watch.on_status(payload.PATROLLING, now=1.0)
        self.assertEqual([], self.watch.on_status(payload.PATROLLING, now=2.0))
        self.assertEqual([], self.watch.on_tick(now=999.0))


class BodyTest(unittest.TestCase):

    def test_성공_본문(self):
        body = command_result.result_body(
            command_result.Result('c1', COMPLETED, None))
        self.assertEqual({'result', 'occurred_at', 'reason'}, set(body))
        self.assertEqual(COMPLETED, body['result'])
        self.assertIsNone(body['reason'])
        self.assertIn('T', body['occurred_at'])         # ISO 8601

    def test_실패_본문에는_사유가_있다(self):
        body = command_result.result_body(
            command_result.Result('c1', FAILED, 'MORAI_NOT_CONNECTED'))
        self.assertEqual('MORAI_NOT_CONNECTED', body['reason'])

    def test_경로(self):
        self.assertEqual('/api/v1/internal/vehicle-commands/abc/result',
                         command_result.result_path('abc'))


if __name__ == '__main__':
    unittest.main()
