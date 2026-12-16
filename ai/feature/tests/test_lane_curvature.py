"""차선 중심선 곡률 계산 규칙을 검증합니다."""

import math
import sys
import unittest
from pathlib import Path


sys.path.insert(0, str(Path(__file__).parents[1]))

from runtime.lane_curvature_calculator import LaneCurvatureCalculator


def make_arc(lane_id, radius, start_angle, end_angle, count=101):
    points = []
    for index in range(count):
        ratio = index / (count - 1)
        angle = start_angle + ratio * (end_angle - start_angle)
        points.append([radius * math.cos(angle), radius * math.sin(angle)])
    return {"idx": lane_id, "points": points}


class LaneCurvatureTest(unittest.TestCase):
    def calculate_at(self, link, x, y):
        calculator = LaneCurvatureCalculator([link], sample_interval_m=1.0)
        return calculator.calculate({
            "timestamp_ns": 1,
            "tracking_id": 1,
            "position_x": x,
            "position_y": y,
            "lane_id": link["idx"],
            "valid": True,
            "confidence": "HIGH",
        })

    def test_straight_lane_is_near_zero(self):
        result = self.calculate_at(
            {"idx": "STRAIGHT", "points": [[0, 0], [50, 0], [100, 0]]},
            50,
            0,
        )
        self.assertAlmostEqual(result["curvature_per_m"], 0.0, places=6)

    def test_left_arc_radius_50_is_positive_point_zero_two(self):
        result = self.calculate_at(make_arc("LEFT", 50, 0, math.pi / 2), 35.36, 35.36)
        self.assertAlmostEqual(result["curvature_per_m"], 0.02, delta=0.001)

    def test_right_arc_radius_50_is_negative(self):
        result = self.calculate_at(make_arc("RIGHT", 50, 0, -math.pi / 2), 35.36, -35.36)
        self.assertAlmostEqual(result["curvature_per_m"], -0.02, delta=0.001)

    def test_heading_wrap_does_not_create_curvature_spike(self):
        link = make_arc("WRAP", 50, math.radians(170), math.radians(190))
        result = self.calculate_at(link, -50, 0)
        self.assertAlmostEqual(result["curvature_per_m"], 0.02, delta=0.001)

    def test_duplicate_points_are_removed(self):
        result = self.calculate_at(
            {"idx": "DUP", "points": [[0, 0], [0, 0], [5, 0], [10, 0]]},
            5,
            0,
        )
        self.assertTrue(result["valid"])
        self.assertAlmostEqual(result["curvature_per_m"], 0.0)

    def test_lane_with_too_few_points_is_invalid(self):
        result = self.calculate_at(
            {"idx": "SHORT", "points": [[0, 0], [10, 0]]},
            5,
            0,
        )
        self.assertFalse(result["valid"])
        self.assertEqual(result["reason"], "NOT_ENOUGH_POINTS")


if __name__ == "__main__":
    unittest.main()
