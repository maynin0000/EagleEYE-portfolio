# -*- coding: utf-8 -*-
"""맵 좌표 트랙 → 차선 기준 관측값 (S15P21A205-205).

지키는 것 — **부호 규약이 AI 계약과 같다**(차선 진행 방향 기준 왼쪽 +)와 **모르는 값을
0 으로 내지 않는다**. 0 을 그대로 내면 AI 가 "차선 한가운데를 정확히 따라간다" 로 읽는다.
"""

import collections
import math
import unittest

from eagleeye_decision.lane_feature import curvature, of_track, wrap_pi

# LanePoint 에서 이 모듈이 보는 필드만 흉내 낸다.
Lane = collections.namedtuple('Lane', 'link s lateral heading left_half right_half')


def lane(lateral=0.0, heading=0.0, left=1.75, right=1.75, link='L1', s=10.0):
    return Lane(link, s, lateral, heading, left, right)


class ConvertTest(unittest.TestCase):

    def test_차선을_따라가면_종속도만_있다(self):
        f = of_track(7, 0.0, 0.0, 10.0, 0.0, lane(heading=0.0))
        self.assertAlmostEqual(10.0, f.speed_long_mps, places=6)
        self.assertAlmostEqual(0.0, f.speed_lat_mps, places=6)
        self.assertAlmostEqual(0.0, f.heading_error_rad, places=6)
        self.assertTrue(f.lane_valid and f.speed_valid)

    def test_왼쪽이_양수다(self):
        """AI 계약과 같은 부호 — 어긋나면 지그재그 방향이 뒤집힌다."""
        f = of_track(7, 0.0, 0.0, 10.0, 0.0, lane(lateral=1.2))
        self.assertGreater(f.lateral_m, 0.0)
        # 차선은 동쪽, 차는 북동쪽 → 왼쪽으로 가는 중이라 횡속도가 +
        f2 = of_track(7, 0.0, 0.0, 7.07, 7.07, lane(heading=0.0))
        self.assertGreater(f2.speed_lat_mps, 0.0)
        self.assertGreater(f2.heading_error_rad, 0.0)

    def test_오른쪽으로_가면_횡속도가_음수(self):
        f = of_track(7, 0.0, 0.0, 7.07, -7.07, lane(heading=0.0))
        self.assertLess(f.speed_lat_mps, 0.0)

    def test_차선_방향이_기울어도_분해한다(self):
        """차선이 북쪽(90°)이고 차도 북쪽이면 종속도만."""
        f = of_track(7, 0.0, 0.0, 0.0, 10.0, lane(heading=math.pi / 2))
        self.assertAlmostEqual(10.0, f.speed_long_mps, places=5)
        self.assertAlmostEqual(0.0, f.speed_lat_mps, places=5)

    def test_뒤로_가면_종속도가_음수(self):
        f = of_track(7, 0.0, 0.0, -10.0, 0.0, lane(heading=0.0))
        self.assertAlmostEqual(-10.0, f.speed_long_mps, places=5)

    def test_링크를_못_찾으면_유효하지_않다(self):
        f = of_track(7, 0.0, 0.0, 10.0, 0.0, None)
        self.assertFalse(f.lane_valid or f.speed_valid or f.curvature_valid)
        self.assertEqual('', f.lane_id)
        self.assertEqual(0.0, f.lateral_m)

    def test_속도를_못_믿으면_표시한다(self):
        f = of_track(7, 0.0, 0.0, 10.0, 0.0, lane(), speed_known=False)
        self.assertTrue(f.lane_valid)
        self.assertFalse(f.speed_valid)

    def test_서_있으면_속도를_믿지_않는다(self):
        f = of_track(7, 0.0, 0.0, 0.0, 0.0, lane())
        self.assertFalse(f.speed_valid)
        self.assertAlmostEqual(0.0, f.heading_error_rad)

    def test_차로_폭이_없으면_0_이고_lane_valid_는_유지(self):
        f = of_track(7, 0.0, 0.0, 10.0, 0.0, lane(left=None, right=None))
        self.assertTrue(f.lane_valid)
        self.assertEqual(0.0, f.left_half_m)


class CurvatureTest(unittest.TestCase):

    def test_일직선은_0(self):
        self.assertAlmostEqual(0.0, curvature((0, 0), (10, 0), (20, 0)))

    def test_왼쪽으로_굽으면_양수(self):
        self.assertGreater(curvature((0, 0), (10, 1), (20, 4)), 0.0)

    def test_오른쪽으로_굽으면_음수(self):
        self.assertLess(curvature((0, 0), (10, -1), (20, -4)), 0.0)

    def test_반지름_100_원은_0_01(self):
        r = 100.0
        pts = [(r * math.sin(a), r - r * math.cos(a)) for a in (-0.1, 0.0, 0.1)]
        self.assertAlmostEqual(1.0 / r, curvature(*pts), places=4)

    def test_겹친_점은_0(self):
        self.assertEqual(0.0, curvature((0, 0), (0, 0), (10, 0)))

    def test_곡률을_주면_유효_표시(self):
        f = of_track(7, 0.0, 0.0, 10.0, 0.0, lane(),
                     curve_points=((0, 0), (10, 1), (20, 4)))
        self.assertTrue(f.curvature_valid)
        self.assertGreater(f.curvature_1pm, 0.0)


class WrapTest(unittest.TestCase):

    def test_각을_접는다(self):
        self.assertAlmostEqual(0.0, wrap_pi(2 * math.pi))
        self.assertAlmostEqual(-math.pi / 2, wrap_pi(1.5 * math.pi), places=6)


if __name__ == '__main__':
    unittest.main()
