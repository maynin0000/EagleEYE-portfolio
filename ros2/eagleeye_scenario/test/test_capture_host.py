# -*- coding: utf-8 -*-
"""캡처를 어느 OS 에서 돌릴지 — WSL2 NAT 때문에 갈린다.

MORAI 센서의 destinationIP 는 `127.0.0.1` 이고, WSL2 NAT 모드에서는 그 주소가
WSL 에 닿지 않는다. 실측 (2026-09-16) —

    Windows -> 127.0.0.1      -> WSL 수신  0 / 20
    Windows -> 172.20.144.241 -> WSL 수신 20 / 20

그래서 WSL 에서는 캡처만 Windows 프로세스로 띄운다. 실제 WSL 에서 잰 A/B —

    Windows 캡처 : 120 / 120 패킷
    WSL 캡처     :   0 / 120 패킷

여기서는 그 **판단**을 확인한다. WSL 이 없는 곳에서도 돌아야 하므로 환경 감지를
갈아 끼운다.
"""
from __future__ import annotations

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.runtime import runner as runner_mod          # noqa: E402

WIN_PYTHON = '/mnt/c/Users/SSAFY/AppData/Local/Programs/Python/Python312/python.exe'
WSL_PARENT = '/mnt/c/repo/ros2/eagleeye_scenario'
WSL_RUN = '/mnt/c/repo/ros2/runs/20260916-125615-scenario'
WIN_PARENT = r'C:\repo\ros2\eagleeye_scenario'
WIN_RUN = r'C:\repo\ros2\runs\20260916-125615-scenario'


class Host(unittest.TestCase):

    def setUp(self):
        self.saved = {name: getattr(runner_mod, name)
                      for name in ('is_wsl', 'find_windows_python',
                                   'to_windows_path')}
        self.logs = []

        class FakeSim:
            def soft(self, *a, **k):
                return None

        self.run = runner_mod.ScenarioRunner(FakeSim())
        self.run.log = self.logs.append

    def tearDown(self):
        for name, value in self.saved.items():
            setattr(runner_mod, name, value)

    def patch(self, *, wsl, python=WIN_PYTHON, translate=True):
        runner_mod.is_wsl = lambda: wsl
        runner_mod.find_windows_python = lambda: python
        runner_mod.to_windows_path = (
            (lambda p: p.replace('/mnt/c', 'C:').replace('/', '\\'))
            if translate else (lambda p: None))

    def test_WSL_이_아니면_그대로_돈다(self):
        self.patch(wsl=False)
        python, parent, run_arg, where = self.run._capture_host('/repo/pkg', '/repo/run')
        self.assertEqual(python, sys.executable)
        self.assertEqual(parent, '/repo/pkg')
        self.assertEqual(run_arg, '/repo/run')
        self.assertEqual(where, '이 호스트')
        self.assertEqual(self.logs, [], '경고할 일이 없다')

    def test_WSL_이면_Windows_python_이고_out_만_Windows_경로다(self):
        """**cwd 는 WSL 경로, `--out` 은 Windows 경로다.**

        `Popen(cwd=)` 는 WSL 쪽이 exec 전에 chdir 하므로 WSL 경로여야 하고,
        `--out` 은 Windows 프로세스가 직접 여는 값이라 Windows 경로여야 한다.
        둘을 같이 바꾸면 chdir 이 실패한다.
        """
        self.patch(wsl=True)
        python, cwd, run_arg, where = self.run._capture_host(WSL_PARENT, WSL_RUN)
        self.assertEqual(python, WIN_PYTHON)
        self.assertEqual(cwd, WSL_PARENT, 'cwd 는 WSL 쪽이 쓴다')
        self.assertEqual(run_arg, WIN_RUN)
        self.assertEqual(where, 'Windows')
        self.assertNotIn('/mnt/', run_arg, 'Windows python 은 /mnt/c/... 를 못 연다')

    def test_PYTHONPATH_에_기대지_않는다(self):
        """WSL 은 환경변수를 Windows 프로세스로 넘기지 않는다.

        실측 2026-09-16 — `PYTHONPATH` 를 넣어 띄웠더니 자식이 본 값은 `None`
        이었고 임포트에 실패해 **returncode 1 로 죽었다**. 구분자도 갈린다
        (WSL `:` · Windows `;`). 그래서 `-m` 이 cwd 를 sys.path 에 넣는 성질을
        쓴다. cwd 가 패키지의 **부모**여야 한다.
        """
        self.patch(wsl=True)
        _python, cwd, _run, _where = self.run._capture_host(WSL_PARENT, WSL_RUN)
        self.assertTrue(cwd.endswith('eagleeye_scenario'),
                        'cwd 가 패키지의 부모여야 -m 이 먹는다: %s' % cwd)

    def test_Windows_python_이_없으면_떨어지되_이유를_말한다(self):
        self.patch(wsl=True, python=None)
        python, parent, run_arg, where = self.run._capture_host(WSL_PARENT, WSL_RUN)
        self.assertEqual(python, sys.executable, 'WSL python 으로 떨어져야 한다')
        self.assertEqual(parent, WSL_PARENT)
        self.assertEqual(run_arg, WSL_RUN)
        self.assertIn('센서 못 받음', where)
        # 조용히 빈 데이터를 남기면 안 된다 — 원인과 대처가 로그에 있어야 한다
        self.assertEqual(len(self.logs), 1)
        self.assertIn('127.0.0.1', self.logs[0])
        self.assertIn(runner_mod.ENV_WIN_PYTHON, self.logs[0])

    def test_경로_변환이_안_되면_떨어지되_이유를_말한다(self):
        self.patch(wsl=True, translate=False)
        python, _parent, run_arg, where = self.run._capture_host(WSL_PARENT, WSL_RUN)
        self.assertEqual(python, sys.executable)
        self.assertEqual(run_arg, WSL_RUN)
        self.assertIn('센서 못 받음', where)
        self.assertEqual(len(self.logs), 1)
        self.assertIn(WSL_RUN, self.logs[0])


class Detect(unittest.TestCase):
    """`paths` 쪽 감지. 이 호스트가 무엇이든 형식은 지켜야 한다."""

    def test_is_wsl_은_불리언이다(self):
        from eagleeye_scenario.paths import is_wsl
        self.assertIn(is_wsl(), (True, False))

    def test_WSL_이_아니면_경로를_건드리지_않는다(self):
        from eagleeye_scenario.paths import is_wsl, to_windows_path
        if is_wsl():
            self.skipTest('WSL 에서는 실제 변환이 일어난다')
        self.assertEqual(to_windows_path('/tmp/x'), '/tmp/x')

    def test_스토어_스텁은_python_이_아니다(self):
        # where.exe 가 먼저 돌려주는 WindowsApps\python.exe 는 실행하면 스토어
        # 창만 뜬다. 그것을 골라 버리면 캡처가 조용히 안 뜬다.
        from eagleeye_scenario.paths import _STORE_STUB
        stub = r'C:\Users\x\AppData\Local\Microsoft\WindowsApps\python.exe'
        self.assertIn(_STORE_STUB, stub.lower())

    def test_환경변수로_지정할_수_있다(self):
        from eagleeye_scenario import paths
        old = os.environ.get(paths.ENV_WIN_PYTHON)
        os.environ[paths.ENV_WIN_PYTHON] = '/없는/python.exe'
        try:
            # 없는 경로면 None 이라 폴백으로 간다 — 엉뚱한 것을 쓰지 않는다
            self.assertIsNone(paths.find_windows_python())
        finally:
            if old is None:
                os.environ.pop(paths.ENV_WIN_PYTHON, None)
            else:
                os.environ[paths.ENV_WIN_PYTHON] = old


if __name__ == '__main__':
    unittest.main()
