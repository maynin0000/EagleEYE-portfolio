# -*- coding: utf-8 -*-
"""추적 중 주행 공격성 (S15P21A205-204).

**추적하는 동안에는 가장 공격적으로 몬다** — 대상을 놓치지 않는 것이 먼저다. 여기서 말하는 추적은
판단 TRACKING · HANDOVER 다 — 관찰 · 보고는 FOLLOW 지령이 나가도 순찰 쪽이라 올리지 않는다
(2026-09-22, 제어 README 「모드별 차간」). 여기서는 `_apply_tracking_level` 의 판단만 본다(ROS 없이).
노드 인스턴스 대신 같은 필드를 가진 자리표를 쓴다 — 제어 노드를 띄우려면 MGeo · 인지 · 판단이 다 있어야 한다.
"""

import unittest

from eagleeye_control.control_node import ControlNode
from eagleeye_control.driving import aggressiveness


class Stub:
    """`_apply_tracking_level` 이 건드리는 것만 가진 자리표."""

    def __init__(self, level=3, tracking_level=5):
        self.aggressiveness = level
        self.tracking_level = tracking_level
        self.tracking_boost = False
        self.maneuver = aggressiveness.profile(level)
        self.level_events = []

    def _now(self):
        return 0.0

    apply = ControlNode._apply_tracking_level


class TrackingLevelTest(unittest.TestCase):

    def test_추적에_들어가면_가장_공격적으로_올린다(self):
        node = Stub(level=1, tracking_level=5)
        node.apply(True)
        self.assertTrue(node.tracking_boost)
        self.assertEqual(aggressiveness.profile(5), node.maneuver)

    def test_추적에서_나오면_되돌린다(self):
        node = Stub(level=1, tracking_level=5)
        node.apply(True)
        node.apply(False)
        self.assertFalse(node.tracking_boost)
        self.assertEqual(aggressiveness.profile(1), node.maneuver)

    def test_1단계와_5단계의_기동_여유가_실제로_다르다(self):
        """이 차이가 이 기능의 전부다 — 옆 차로를 50 m 요구하느냐 20 m 로 끝내느냐.

        차간은 2026-09-22 부터 공격성이 정하지 않는다 — 판단 상태(순찰 15 m · 추적 5 m)가 정한다.
        공격성이 남긴 것은 추월 · 차선 변경 · 회피 여유뿐이다.
        """
        self.assertAlmostEqual(50.0, aggressiveness.profile(1).lane_front_gap_m)
        self.assertAlmostEqual(20.0, aggressiveness.profile(5).lane_front_gap_m)

    def test_설정_단계보다_낮추지_않는다(self):
        """사람이 5 로 두고 달리는데 추적이 4 로 내리면 오히려 소극적이 된다."""
        node = Stub(level=5, tracking_level=4)
        node.apply(True)
        self.assertFalse(node.tracking_boost)
        self.assertEqual(aggressiveness.profile(5), node.maneuver)

    def test_0_이면_끈다(self):
        node = Stub(level=2, tracking_level=0)
        node.apply(True)
        self.assertFalse(node.tracking_boost)
        self.assertEqual([], node.level_events)

    def test_같은_상태를_되풀이해도_전환은_한_번(self):
        """상태 줄이 30 Hz 로 같은 전환을 찍으면 안 된다."""
        node = Stub(level=1, tracking_level=5)
        for _ in range(10):
            node.apply(True)
        self.assertEqual(1, len(node.level_events))

    def test_전환_기록에_이전과_이후가_남는다(self):
        node = Stub(level=2, tracking_level=5)
        node.apply(True)
        _, before, after = node.level_events[0]
        self.assertEqual((2, 5), (before, after))
        node.apply(False)
        _, before, after = node.level_events[1]
        self.assertEqual((5, 2), (before, after))


if __name__ == '__main__':
    unittest.main()
