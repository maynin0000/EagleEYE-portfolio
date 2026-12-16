# -*- coding: utf-8 -*-
"""레포 자료 찾기 — **실행 위치가 어디든 같은 답이 나와야 한다.**

이 패키지는 소스·colcon 빌드·colcon 설치 세 곳에서 실행되고, 레포가 ROS
워크스페이스(`eagleeye_ws/src/<레포>/`) 아래에 놓이기도 한다. 예전에는 "위로
8번 올라가며 찾는다" 였는데 설치 공간에서 정확히 8번이라 한계값에 딱 걸쳤고,
워크스페이스 아래에서는 닿지 못했다 — 증상이 "MGeo 디렉터리를 찾지 못했다" 다.
"""
from __future__ import annotations

import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.mgeo.graph import (                            # noqa: E402
    ENV_MGEO_DIR, LinkGraph, MGeoError, default_mgeo_dir)
from eagleeye_scenario.paths import (                                 # noqa: E402
    ancestors, find_upwards, searched_places)
from eagleeye_scenario.sim.client import default_tester_dir           # noqa: E402
from eagleeye_scenario.sim.world import default_sensor_file           # noqa: E402

# 이 패키지가 실제로 실행되는 배치들. 마지막 둘이 예전에 깨지던 것이다.
LAYOUTS = {
    '소스': 'ros2/eagleeye_scenario/eagleeye_scenario/mgeo/graph.py',
    'colcon 빌드': 'ros2/build/eagleeye_scenario/build/lib/eagleeye_scenario/mgeo/graph.py',
    'colcon 설치': ('ros2/install/eagleeye_scenario/lib/python3.10/'
                    'site-packages/eagleeye_scenario/mgeo/graph.py'),
    'ws/src 설치': ('eagleeye_ws/src/S15P21A205/ros2/install/eagleeye_scenario/'
                    'lib/python3.10/site-packages/eagleeye_scenario/mgeo/graph.py'),
    '아주 깊은 곳': ('a/b/c/d/e/f/g/h/i/j/k/l/eagleeye_scenario/mgeo/graph.py'),
}


class FindUpwards(unittest.TestCase):

    def test_레포_자료를_실제로_찾는다(self):
        for got, what in ((default_mgeo_dir(), 'MGeoData'),
                          (default_sensor_file(), 'sensor_revise.json'),
                          (default_tester_dir(), 'morai-grpc-tester')):
            self.assertIsNotNone(got, '%s 를 못 찾았다' % what)
            self.assertTrue(os.path.exists(got), '%s: %s' % (what, got))

    def test_어느_배치에서도_찾는다(self):
        with tempfile.TemporaryDirectory() as root:
            os.makedirs(os.path.join(root, 'morai', 'MGeoData'))
            for label, rel in LAYOUTS.items():
                fake = os.path.join(root, *rel.split('/'))
                os.makedirs(os.path.dirname(fake), exist_ok=True)
                with open(fake, 'w', encoding='utf-8') as f:
                    f.write('# 자리만 차지한다\n')
                got = find_upwards('morai', 'MGeoData', start=fake)
                self.assertIsNotNone(got, '%s 에서 못 찾았다' % label)
                self.assertEqual(os.path.realpath(got),
                                 os.path.realpath(
                                     os.path.join(root, 'morai', 'MGeoData')),
                                 '%s 에서 엉뚱한 것을 잡았다' % label)

    def test_없으면_None_이고_무한루프가_아니다(self):
        with tempfile.TemporaryDirectory() as root:
            deep = os.path.join(root, *(['x'] * 12))
            os.makedirs(deep)
            self.assertIsNone(
                find_upwards('없는디렉터리_zzz', start=os.path.join(deep, 'f.py')))

    def test_조상을_루트까지_한_번씩만_준다(self):
        with tempfile.TemporaryDirectory() as root:
            deep = os.path.join(root, 'a', 'b', 'c')
            os.makedirs(deep)
            seen = list(ancestors(deep))
            self.assertEqual(len(seen), len(set(seen)), '같은 곳을 두 번 본다')
            self.assertEqual(os.path.realpath(seen[0]), os.path.realpath(deep))
            self.assertGreater(len(seen), 3)


class ErrorMessage(unittest.TestCase):
    """못 찾았을 때 **다음 수를 알려 줘야 한다.** 실행 위치마다 찾는 곳이 다르다."""

    def test_찾아본_곳을_보여_준다(self):
        places = searched_places('morai', 'MGeoData', start=__file__)
        self.assertGreater(len(places), 3)
        self.assertTrue(all(p.endswith(os.path.join('morai', 'MGeoData'))
                            for p in places))
        self.assertEqual(len(places), len(set(places)))

    def test_환경변수가_잘못되면_그렇게_말한다(self):
        with tempfile.TemporaryDirectory() as tmp:
            missing = os.path.join(tmp, '없는곳')
            old = os.environ.get(ENV_MGEO_DIR)
            os.environ[ENV_MGEO_DIR] = missing
            try:
                with self.assertRaises(MGeoError) as cm:
                    LinkGraph()
                text = str(cm.exception)
                self.assertIn(missing, text)
                self.assertIn(ENV_MGEO_DIR, text)
            finally:
                if old is None:
                    os.environ.pop(ENV_MGEO_DIR, None)
                else:
                    os.environ[ENV_MGEO_DIR] = old

    def test_맵이_없으면_있는_맵을_알려_준다(self):
        base = default_mgeo_dir()
        self.assertIsNotNone(base)
        with self.assertRaises(MGeoError) as cm:
            LinkGraph(map_name='없는맵_zzz', mgeo_dir=base)
        text = str(cm.exception)
        self.assertIn('없는맵_zzz', text)
        self.assertIn('R_KR_PG_KIAPI', text, '있는 맵 목록을 안 보여 준다')


if __name__ == '__main__':
    unittest.main()
