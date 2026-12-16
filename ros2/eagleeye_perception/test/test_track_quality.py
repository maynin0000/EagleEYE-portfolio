# -*- coding: utf-8 -*-
"""트랙 상태 품질 표시 — `quality_flags()` (S15P21A205-231).

AI 판별 노드가 **유효하다고 표시된 트랙만** 피처로 쓰기 때문에(eagleeye_anomaly 의
`stream_adapter.build_observation`), 여기서 거짓을 내면 AI 가 우리 트랙을 통째로 버리거나
반대로 쓰레기 속도를 먹는다. 그래서 경계값을 못으로 박아 둔다.
"""

import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from eagleeye_perception.perception.track import (      # noqa: E402
    HEADING_VALID_SPEED_MPS, VELOCITY_VALID_CONFIDENCE, Track, quality_flags)


class TestQualityFlags(unittest.TestCase):

    def test_처음_본_트랙은_속도가_무효다(self):
        """추적기가 짝을 못 맞춘 프레임 — vx·vy 가 0 이고 confidence 0.4 다."""
        t = Track(0.0, 0.0, vx=0.0, vy=0.0, confidence=0.4)
        velocity, heading, reason = quality_flags(t)
        self.assertFalse(velocity)
        self.assertFalse(heading)
        self.assertEqual(reason, 'VELOCITY_NOT_ESTABLISHED')

    def test_짝지은_트랙은_서_있어도_속도가_유효다(self):
        """confidence 0.9 는 '이전 프레임과 짝지었다' 는 뜻 — 속도 0 도 관측된 0 이다."""
        t = Track(0.0, 0.0, vx=0.0, vy=0.0, confidence=VELOCITY_VALID_CONFIDENCE)
        velocity, heading, reason = quality_flags(t)
        self.assertTrue(velocity)
        self.assertFalse(heading)                       # 서 있으면 heading 은 0 rad — 의미 없다
        self.assertEqual(reason, 'HEADING_UNRELIABLE_AT_LOW_SPEED')

    def test_신뢰도가_낮아도_속도가_있으면_유효다(self):
        """fuse() 가 LiDAR 속도를 옮겨 실은 레이더 트랙 — confidence 는 0.4 인 채 속도는 진짜다."""
        t = Track(0.0, 0.0, vx=3.0, vy=0.0, confidence=0.4)
        velocity, heading, reason = quality_flags(t)
        self.assertTrue(velocity)
        self.assertTrue(heading)
        self.assertEqual(reason, '')

    def test_헤딩_문턱_경계(self):
        """문턱 '초과' 여야 유효다 — 딱 걸친 값은 무효."""
        for speed, expected in ((HEADING_VALID_SPEED_MPS, False),
                                (HEADING_VALID_SPEED_MPS + 0.01, True)):
            t = Track(0.0, 0.0, vx=speed, vy=0.0, confidence=0.9)
            _, heading, _ = quality_flags(t)
            self.assertEqual(heading, expected, f'{speed} m/s 에서 heading_valid={expected} 이어야 한다')

    def test_헤딩이_유효하면_속도도_유효하다(self):
        """헤딩은 속도 파생이다 — 속도가 무효인데 헤딩만 유효할 수는 없다."""
        for confidence in (0.0, 0.4, 0.9, 1.0):
            for vx in (0.0, 0.3, 5.0, -5.0):
                velocity, heading, _ = quality_flags(Track(0.0, 0.0, vx=vx, confidence=confidence))
                if heading:
                    self.assertTrue(velocity, f'confidence={confidence} vx={vx}')

    def test_유효할_때만_사유가_빈다(self):
        for confidence in (0.0, 0.4, 0.9):
            for vx in (0.0, 0.3, 5.0):
                velocity, heading, reason = quality_flags(
                    Track(0.0, 0.0, vx=vx, confidence=confidence))
                self.assertEqual(bool(reason), not (velocity and heading),
                                 f'confidence={confidence} vx={vx} → {reason!r}')

    def test_문턱은_인자로_바꿀_수_있다(self):
        t = Track(0.0, 0.0, vx=1.0, confidence=0.4)
        _, heading, _ = quality_flags(t, heading_speed_mps=2.0)
        self.assertFalse(heading)


if __name__ == '__main__':
    unittest.main()
