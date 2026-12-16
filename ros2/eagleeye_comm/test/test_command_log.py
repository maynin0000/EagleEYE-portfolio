# -*- coding: utf-8 -*-
"""관제 명령 멱등 (S15P21A205-199).

지키는 것 하나 — **같은 명령을 두 번 실행하지 않는다.** 백엔드는 재연결 때마다 PENDING
명령을 다시 보낸다(명세 14 §9.4). 그대로 흘리면 복귀한 차가 또 복귀한다.
"""

import os
import tempfile
import unittest

from eagleeye_comm.command_log import CommandLog


class AcceptTest(unittest.TestCase):

    def setUp(self):
        self.log = CommandLog(':memory:')

    def tearDown(self):
        self.log.close()

    def test_처음_받은_명령은_넘긴다(self):
        self.assertTrue(self.log.accept('cmd-1', 'START_PATROL'))

    def test_같은_번호는_두_번째부터_막는다(self):
        self.log.accept('cmd-1', 'STOP_PATROLLING')
        self.assertFalse(self.log.accept('cmd-1', 'STOP_PATROLLING'))
        self.assertFalse(self.log.accept('cmd-1', 'STOP_PATROLLING'))

    def test_재전송_횟수를_센다(self):
        self.log.accept('cmd-1', 'START_PATROL')
        self.log.accept('cmd-1', 'START_PATROL')
        self.assertEqual(2, self.log.seen('cmd-1').count)

    def test_다른_번호는_따로_본다(self):
        self.assertTrue(self.log.accept('cmd-1', 'START_PATROL'))
        self.assertTrue(self.log.accept('cmd-2', 'RETURN_TO_PATROL'))

    def test_번호가_없으면_막지_않는다(self):
        """시험 도구 · 관리 패널이 번호 없이 낼 수 있다 — 사람이 누른 것을 삼키면 안 된다."""
        self.assertTrue(self.log.accept('', 'START_PATROL'))
        self.assertTrue(self.log.accept('', 'START_PATROL'))
        self.assertTrue(self.log.accept(None, 'START_PATROL'))

    def test_모르는_번호는_seen_이_None(self):
        self.assertIsNone(self.log.seen('없는-번호'))
        self.assertIsNone(self.log.seen(''))


class ResultTest(unittest.TestCase):

    def setUp(self):
        self.log = CommandLog(':memory:')

    def tearDown(self):
        self.log.close()

    def test_결과를_남기고_다시_읽는다(self):
        self.log.accept('cmd-1', 'START_PATROL')
        self.log.finish('cmd-1', 'COMPLETED')
        known = self.log.seen('cmd-1')
        self.assertEqual('COMPLETED', known.result)
        self.assertIsNone(known.reason)

    def test_실패_사유도_남는다(self):
        self.log.accept('cmd-1', 'START_PATROL')
        self.log.finish('cmd-1', 'FAILED', '경로가 없다')
        self.assertEqual('경로가 없다', self.log.seen('cmd-1').reason)

    def test_결과를_못_남긴_명령을_모은다(self):
        self.log.accept('cmd-1', 'START_PATROL')
        self.log.accept('cmd-2', 'RETURN_TO_PATROL')
        self.log.finish('cmd-1', 'COMPLETED')
        pending = self.log.pending()
        self.assertEqual(['cmd-2'], [p.command_id for p in pending])


class FileTest(unittest.TestCase):

    def test_프로세스가_죽어도_남는다(self):
        """재기동 직후가 재전송과 가장 자주 겹친다 — 메모리에만 두면 전부 새 명령이 된다."""
        folder = tempfile.mkdtemp()
        path = os.path.join(folder, 'nested', 'commands.sqlite3')
        first = CommandLog(path)
        self.assertTrue(first.accept('cmd-1', 'START_PATROL'))
        first.finish('cmd-1', 'COMPLETED')
        first.close()

        again = CommandLog(path)                    # 노드를 다시 띄운 셈
        self.assertFalse(again.accept('cmd-1', 'START_PATROL'))
        self.assertEqual('COMPLETED', again.seen('cmd-1').result)
        again.close()

    def test_물결표를_푼다(self):
        """comm.yaml 은 `~/.local/state/...` 을 준다. 안 풀면 **작업 폴더 밑에 리터럴 `~` 폴더**가
        생겨(2026-09-24 `ros2/~/` 발견) 어디서 띄웠느냐에 따라 기록이 갈린다 — 그러면 재전송을
        전부 새 명령으로 읽어 이미 복귀한 차가 또 복귀한다.

        진짜 홈을 건드리지 않도록 HOME 을 임시 폴더로 바꿔 놓고 본다."""
        home = tempfile.mkdtemp()
        keys = ('HOME', 'USERPROFILE', 'HOMEDRIVE', 'HOMEPATH')
        saved = {k: os.environ.get(k) for k in keys}
        cwd = os.getcwd()
        work = tempfile.mkdtemp()
        try:
            os.environ['HOME'] = home
            os.environ['USERPROFILE'] = home
            os.environ.pop('HOMEDRIVE', None)
            os.environ.pop('HOMEPATH', None)
            os.chdir(work)                          # 리터럴 `~` 가 생기면 여기 생긴다
            log = CommandLog('~/.local/state/eagleeye/commands.sqlite3')
            try:
                self.assertFalse(log.path.startswith('~'), log.path)
                self.assertTrue(log.path.startswith(home), log.path)
                self.assertTrue(os.path.isfile(log.path), '풀린 경로에 파일이 생겨야 한다')
                # 그리고 작업 폴더에는 아무것도 안 생겨야 한다 — 이게 원래 증상이었다.
                self.assertFalse(os.path.exists(os.path.join(work, '~')),
                                 '작업 폴더에 리터럴 ~ 폴더가 생겼다')
            finally:
                log.close()
        finally:
            os.chdir(cwd)
            for k, v in saved.items():
                if v is None:
                    os.environ.pop(k, None)
                else:
                    os.environ[k] = v

    def test_절대경로는_그대로_둔다(self):
        folder = tempfile.mkdtemp()
        path = os.path.join(folder, 'commands.sqlite3')
        log = CommandLog(path)
        try:
            self.assertEqual(log.path, path)
        finally:
            log.close()

    def test_메모리_표시는_경로로_바뀌지_않는다(self):
        log = CommandLog(':memory:')
        try:
            self.assertEqual(log.path, ':memory:')
        finally:
            log.close()


if __name__ == '__main__':
    unittest.main()
