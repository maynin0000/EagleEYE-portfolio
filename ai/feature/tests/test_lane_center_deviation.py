"""차선 중심 편차 계산의 핵심 규칙을 검증합니다."""

import sys
import unittest
from pathlib import Path


sys.path.insert(0, str(Path(__file__).parents[1]))

from runtime.lane_center_deviation_calculator import LaneCenterDeviationCalculator


class LaneCenterDeviationTest(unittest.TestCase):
    def setUp(self):
        links = [{
            "idx": "LANE-1",
            "points": [[0, 0], [0, 0], [10, 0]],
            "width_start": 3.6,
            "width_end": 3.6,
        }]
        self.calculator = LaneCenterDeviationCalculator(links)
        self.observation = {
            "timestamp_ns": 1,
            "tracking_id": 1,
            "position_x": 5.0,
            "position_y": 0.0,
            "heading_rad": 0.0,
            "lane_id": "LANE-1",
            "valid": True,
            "confidence": "HIGH",
            "reason": None,
        }

    def test_center_is_zero(self):
        result = self.calculator.calculate(self.observation)
        self.assertAlmostEqual(result["deviation_m"], 0.0)
        self.assertAlmostEqual(result["normalized_deviation"], 0.0)

    def test_left_is_positive_and_normalized_by_half_width(self):
        observation = {**self.observation, "position_y": 0.9}
        result = self.calculator.calculate(observation)
        self.assertAlmostEqual(result["deviation_m"], 0.9)
        self.assertAlmostEqual(result["normalized_deviation"], 0.5)

    def test_right_is_negative(self):
        observation = {**self.observation, "position_y": -0.9}
        result = self.calculator.calculate(observation)
        self.assertAlmostEqual(result["deviation_m"], -0.9)
        self.assertAlmostEqual(result["normalized_deviation"], -0.5)

    def test_vehicle_heading_does_not_reverse_lane_direction(self):
        observation = {
            **self.observation,
            "position_y": 0.9,
            "heading_rad": 3.141592653589793,
        }
        result = self.calculator.calculate(observation)
        self.assertAlmostEqual(result["tangent_x"], 1.0)
        self.assertAlmostEqual(result["tangent_y"], 0.0)
        self.assertAlmostEqual(result["deviation_m"], 0.9)

    def test_unknown_lane_is_invalid(self):
        observation = {**self.observation, "lane_id": "UNKNOWN"}
        result = self.calculator.calculate(observation)
        self.assertFalse(result["valid"])
        self.assertEqual(result["reason"], "LANE_NOT_FOUND")

    def test_low_confidence_is_invalid(self):
        observation = {**self.observation, "confidence": "LOW"}
        result = self.calculator.calculate(observation)
        self.assertFalse(result["valid"])
        self.assertEqual(result["reason"], "LOW_CONFIDENCE")

    def test_lane_without_segment_is_invalid(self):
        calculator = LaneCenterDeviationCalculator([{
            "idx": "EMPTY",
            "points": [[0, 0], [0, 0]],
            "width_start": 3.6,
            "width_end": 3.6,
        }])
        result = calculator.calculate({**self.observation, "lane_id": "EMPTY"})
        self.assertFalse(result["valid"])
        self.assertEqual(result["reason"], "LANE_SEGMENT_MISSING")

    def test_zero_lane_width_is_invalid(self):
        calculator = LaneCenterDeviationCalculator([{
            "idx": "ZERO-WIDTH",
            "points": [[0, 0], [10, 0]],
            "width_start": 0,
            "width_end": 0,
        }])
        result = calculator.calculate({**self.observation, "lane_id": "ZERO-WIDTH"})
        self.assertFalse(result["valid"])
        self.assertEqual(result["reason"], "INVALID_LANE_WIDTH")


if __name__ == "__main__":
    unittest.main()
