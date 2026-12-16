# -*- coding: utf-8 -*-
"""센서가 모자라면 시뮬레이션을 다시 시작한다 — 그게 유일하게 되는 경로다.

2026-09-16 실측으로 갈린 것 (sensor id 가 근거다)

    GUI 센서 구성에서 생성 : id 4 · 1 · 2 · 3 · 5   → UDP 나온다
    AddSensor 로 생성      : id 0 · 1 · 2 · 3 · 4   → **0 패킷**

`AddSensor` 요청에는 id 필드가 없으니(`vehicle_id` · `sensor_type` · `transform`)
앞의 것을 만들 수 없다. 그래서 센서를 되살리는 수단은 `Simulation/Start` 뿐이다.

전에는 PATROL 만 보고 맵 로드를 건너뛰어서, **센서가 사라진 채 54초를 달리고 GT 만
남기는 일**이 났다. 여기서 그 판단을 고정한다.
"""
from __future__ import annotations

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.runtime import config as cfgmod               # noqa: E402
from eagleeye_scenario.runtime import runner as runner_mod           # noqa: E402
from eagleeye_scenario.sim import world as W                         # noqa: E402

POINTS = [(0.0, 0.0), (10.0, 0.0), (20.0, 0.0)]
ALL = list(W.CAPTURE_TYPES)


class FakeSim:
    def soft(self, *a, **k):
        return None

    def states(self, *a, **k):
        return {}


class Gate(unittest.TestCase):

    def setUp(self):
        self.saved = {n: getattr(W, n) for n in ('start_simulation', 'resume',
                                                 'attached_types')}
        self.started = []
        self.resumed = []
        W.start_simulation = lambda *a, **k: self.started.append(k.get('map_name', a[1] if len(a) > 1 else None))
        W.resume = lambda sim, log=None: self.resumed.append(True)

        self.logs = []
        self.run = runner_mod.ScenarioRunner(FakeSim())
        self.run.log = self.logs.append
        self.run.patrol_id = '0'

    def tearDown(self):
        for name, value in self.saved.items():
            setattr(W, name, value)

    def arrange(self, *, patrol, attached, started_map='R_KR_PG_KIAPI'):
        self.run.resolve_patrol = lambda: ('0' if patrol else None)
        W.attached_types = lambda sim, vid: list(attached)
        self.run.started_map = started_map

    def config(self, mode=cfgmod.MODE_COLLECT, map_name='R_KR_PG_KIAPI'):
        return {'mode': mode, 'map': map_name}

    def go(self, map_name='R_KR_PG_KIAPI'):
        self.run._ensure_simulation(map_name, POINTS, self.config(map_name=map_name))

    # ── 건너뛰는 경우 ──────────────────────────────────────
    def test_센서가_다_있으면_맵을_다시_안_읽는다(self):
        self.arrange(patrol=True, attached=ALL)
        self.go()
        self.assertEqual(self.started, [], '맵 로딩은 1~3분이다. 함부로 하면 안 된다')
        self.assertEqual(len(self.resumed), 1, 'Resume 은 건너뛸 때도 불러야 한다')

    def test_시연_모드는_센서를_따지지_않는다(self):
        # PATROL 을 센서 기반 AD 스택이 몬다. 센서 캡처가 목적이 아니다.
        self.arrange(patrol=True, attached=[])
        self.run._ensure_simulation(
            'R_KR_PG_KIAPI', POINTS, self.config(mode=cfgmod.MODE_DEMO))
        self.assertEqual(self.started, [])

    # ── 다시 시작하는 경우 ─────────────────────────────────
    def test_센서가_없으면_다시_시작한다(self):
        self.arrange(patrol=True, attached=[])
        self.go()
        self.assertEqual(len(self.started), 1, '센서를 되살릴 다른 수단이 없다')
        why = [m for m in self.logs if '새로 시작' in m]
        self.assertTrue(why and '센서' in why[0], self.logs)

    def test_일부만_있어도_다시_시작한다(self):
        # 반쯤 붙은 상태를 온전한 것으로 보면 그 run 은 센서가 비어 나온다
        self.arrange(patrol=True, attached=['SENSOR_TYPE_GPS'])
        self.go()
        self.assertEqual(len(self.started), 1)
        why = [m for m in self.logs if '새로 시작' in m][0]
        self.assertIn('CAMERA', why, '무엇이 모자란지 말해야 한다')

    def test_PATROL_이_없으면_다시_시작한다(self):
        self.arrange(patrol=False, attached=ALL)
        self.go()
        self.assertEqual(len(self.started), 1)
        self.assertIn('차량이 없다', [m for m in self.logs if '새로 시작' in m][0])

    def test_맵이_바뀌면_다시_시작한다(self):
        self.arrange(patrol=True, attached=ALL, started_map='R_KR_PG_KATRI')
        self.go('R_KR_PG_KIAPI')
        self.assertEqual(len(self.started), 1)
        self.assertIn('맵이', [m for m in self.logs if '새로 시작' in m][0])

    # ── 구성 파일을 못 읽을 때 ─────────────────────────────
    def test_구성_파일이_없으면_센서로_판단하지_않는다(self):
        # 파일이 없다고 맵을 다시 읽어 봤자 나아지지 않는다
        saved = W.default_sensor_file
        W.default_sensor_file = lambda: None
        try:
            self.arrange(patrol=True, attached=[])
            self.go()
            self.assertEqual(self.started, [])
        finally:
            W.default_sensor_file = saved


class Report(unittest.TestCase):
    """센서가 없으면 **사람이 할 일**을 알려 줘야 한다. 막지는 않는다."""

    def setUp(self):
        self.saved = W.attached_types
        self.logs = []
        self.run = runner_mod.ScenarioRunner(FakeSim())
        self.run.log = self.logs.append
        self.run.patrol_id = '0'
        self.run.resolve_patrol = lambda: '0'

    def tearDown(self):
        W.attached_types = self.saved

    def test_다_있으면_개수만_남긴다(self):
        W.attached_types = lambda sim, vid: ALL
        self.run._report_sensors()
        self.assertEqual(len(self.logs), 1)
        self.assertIn('확인', self.logs[0])

    def test_없으면_GUI_에서_할_일을_말한다(self):
        W.attached_types = lambda sim, vid: []
        self.run._report_sensors()
        text = self.logs[0]
        self.assertIn('MORAI', text)
        self.assertIn('sensor_revise.json', text)
        self.assertIn('GT', text, '이대로 달리면 무엇이 남는지도 말해야 한다')


if __name__ == '__main__':
    unittest.main()
