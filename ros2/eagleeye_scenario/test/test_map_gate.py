# -*- coding: utf-8 -*-
"""떠 있는 맵이 설정과 같은지 가린다 — 모르는 것을 맞다고 보지 않는다.

사용자 보고 2026-09-17: **관리 페이지에서 맵을 바꾸고 '시작' 을 눌러도 MORAI 의
맵이 바뀌지 않았다.** 노드를 새로 띄운 뒤 첫 시작이 늘 그랬다 —

    map_ok = self.started_map is None or self.started_map == map_name
             ^^^^^^^^^^^^^^^^^^^^^^^^ 우리가 띄운 기억이 없으면 "맞다"

시뮬레이터에 차가 있으면(사람이 직접 띄웠거나 노드를 다시 띄웠거나) 그 조건이
참이 되어 맵 로드를 건너뛰었다. 경로만 새 맵 것으로 바뀌어, 이전 맵에서 엉뚱한
좌표로 달린 run 이 남았다.

현재 맵을 묻는 RPC 는 없지만, **차가 밟고 있는 MGeo 링크 id** 는 상태에 같이
온다 (`ActorState.vehicle_state.current_link_info` — `gt.csv` 의 `sus_link` 가
그 값이다. 실측: `runs/20260917-131943-batch-turn` 의 `A219AR140014`). 링크 id 는
맵마다 다르므로 그것으로 가린다.
"""
from __future__ import annotations

import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.runtime import config as cfgmod               # noqa: E402
from eagleeye_scenario.runtime import runner as runner_mod           # noqa: E402
from eagleeye_scenario.sim import world as W                         # noqa: E402
from eagleeye_scenario.sim.client import SimError                    # noqa: E402

POINTS = [(0.0, 0.0), (10.0, 0.0), (20.0, 0.0)]
KIAPI = 'R_KR_PG_KIAPI'
KATRI = 'R_KR_PG_KATRI'

# KIAPI 의 실제 링크 id 꼴이다. 맵마다 접두어가 다르다.
KIAPI_LINK = 'A219AR140014'
OTHER_LINK = 'A119BS010001'


class FakeGraph:
    def __init__(self, map_name=KIAPI, links=(KIAPI_LINK,)):
        self.map_name = map_name
        self.links = {lid: {} for lid in links}


class FakeSim:
    """차량 상태만 흉내낸다. `link` 가 None 이면 링크 정보가 안 오는 경우다."""

    def __init__(self, cars=None):
        self.cars = dict(cars or {})

    def soft(self, *a, **k):
        return None

    def states(self, *a, **k):
        out = {}
        for vid, link in self.cars.items():
            state = {'actor_info': {'id': {'value': vid}}, 'vehicle_state': {}}
            if link:
                state['vehicle_state']['current_link_info'] = {'id': {'value': link}}
            out[vid] = state
        return out


class MapGate(unittest.TestCase):

    def setUp(self):
        self.saved = {n: getattr(W, n) for n in ('start_simulation', 'resume',
                                                 'stop_simulation',
                                                 'attached_types',
                                                 'default_sensor_file')}
        self.started = []
        self.stopped = []
        self.resumed = []
        W.stop_simulation = lambda sim, log=None: self.stopped.append(True)
        W.resume = lambda sim, log=None: self.resumed.append(True)
        # 센서는 이 시험의 관심사가 아니다. 판단에서 빼 둔다.
        W.default_sensor_file = lambda: None
        W.attached_types = lambda sim, vid: list(W.CAPTURE_TYPES)

        self.logs = []

    def tearDown(self):
        for name, value in self.saved.items():
            setattr(W, name, value)

    def arrange(self, *, cars, graph=None, started_map=None, patrol=True,
                start_works=True):
        sim = FakeSim(cars)

        # Start 가 먹으면 맵이 바뀌고 차가 새 맵의 링크를 밟는다. 그것으로
        # "정말 바뀌었는지" 확인하는 것이 이 관문이다.
        def start(*a, **k):
            self.started.append(k.get('map_name', a[1] if len(a) > 1 else None))
            if start_works:
                sim.cars = {'0': KIAPI_LINK}

        W.start_simulation = start
        self.run = runner_mod.ScenarioRunner(sim)
        self.run.log = self.logs.append
        self.run.patrol_id = '0'
        self.run.resolve_patrol = lambda: ('0' if patrol else None)
        self.run.started_map = started_map
        self.run.graph = FakeGraph() if graph is None else graph
        return self.run

    def go(self, map_name=KIAPI):
        self.run._ensure_simulation(
            map_name, POINTS, {'mode': cfgmod.MODE_COLLECT, 'map': map_name})

    def why(self):
        return [m for m in self.logs if '새로 시작' in m]

    # ── 링크로 가린다 ──────────────────────────────────────
    def test_차가_그_맵의_링크를_밟고_있으면_건너뛴다(self):
        # 사람이 직접 띄운 맵이어도 확인만 되면 1~3분을 아낀다
        self.arrange(cars={'0': KIAPI_LINK})
        self.go()
        self.assertEqual(self.started, [], '맞는 맵이 떠 있으면 다시 읽지 않는다')
        self.assertEqual(len(self.resumed), 1)
        self.assertTrue([m for m in self.logs if '링크로 확인' in m], self.logs)

    def test_차가_다른_맵의_링크를_밟고_있으면_다시_시작한다(self):
        # 이것이 사용자가 본 결함이다. 전에는 그대로 달렸다
        self.arrange(cars={'0': OTHER_LINK, 'npc_1': OTHER_LINK})
        self.go()
        self.assertEqual(self.started, [KIAPI])
        self.assertIn('떠 있는 맵이 %s 가 아니다' % KIAPI, self.why()[0])
        self.assertTrue([m for m in self.logs if OTHER_LINK in m],
                        '어느 링크를 보고 그렇게 판단했는지 남겨야 한다')

    def test_링크_정보가_안_오면_다시_시작한다(self):
        # **모르는 것을 맞다고 보면 안 된다.** 1~3분이 아까워도 엉뚱한 맵에서
        # 달린 run 보다는 낫다
        self.arrange(cars={'0': None})
        self.go()
        self.assertEqual(self.started, [KIAPI])
        self.assertIn('확인할 수 없다', self.why()[0])

    def test_MGeo_가_다른_맵_것이면_가리지_않는다(self):
        self.arrange(cars={'0': KIAPI_LINK}, graph=FakeGraph(map_name=KATRI))
        self.go()
        self.assertEqual(self.started, [KIAPI])
        self.assertIn('확인할 수 없다', self.why()[0])

    def test_우리가_띄운_맵은_기억으로_안다(self):
        # 링크를 못 읽어도 우리가 띄운 것은 안다. 그때는 묻지 않는다
        self.arrange(cars={'0': None}, started_map=KIAPI)
        self.go()
        self.assertEqual(self.started, [])
        self.assertEqual(len(self.resumed), 1)

    # ── Start 로 안 바뀌면 내렸다 올린다 ──────────────────
    def test_맵이_안_바뀌면_내렸다_올린다(self):
        self.arrange(cars={'0': OTHER_LINK}, start_works=False)
        with self.assertRaises(SimError) as caught:
            self.go()
        self.assertEqual(self.started, [KIAPI, KIAPI], 'Stop 뒤에 한 번 더 올린다')
        self.assertEqual(len(self.stopped), 1)
        self.assertIn('바뀌지 않았다', str(caught.exception))
        self.assertIsNone(self.run.started_map,
                          '안 바뀐 것을 띄웠다고 기억하면 다음 run 도 건너뛴다')

    def test_바뀌었으면_내리지_않는다(self):
        self.arrange(cars={'0': OTHER_LINK})
        self.go()
        self.assertEqual(self.started, [KIAPI])
        self.assertEqual(self.stopped, [])
        self.assertEqual(self.run.started_map, KIAPI)


if __name__ == '__main__':
    unittest.main()
