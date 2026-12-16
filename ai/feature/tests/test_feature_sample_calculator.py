"""7개 피처의 단일 샘플 통합 규칙을 검증합니다."""

import unittest
from pathlib import Path
import sys


sys.path.insert(0, str(Path(__file__).parents[1]))

from runtime.feature_sample_calculator import FEATURE_NAMES, FeatureSampleCalculator


class FeatureSampleCalculatorTest(unittest.TestCase):
    def setUp(self):
        links = [{
            "idx": "LANE-1",
            "points": [[0, 0], [10, 0], [20, 0]],
            "width_start": 4.0,
            "width_end": 4.0,
        }]
        self.calculator = FeatureSampleCalculator(links)

    @staticmethod
    def observation(timestamp_ns, tracking_id=1, position_x=1.0):
        return {
            "timestamp_ns": timestamp_ns,
            "tracking_id": tracking_id,
            "position_x": position_x,
            "position_y": 1.0,
            "heading_rad": 0.0,
            "ego_heading_rad": 0.0,
            "speed_mps": 5.0,
            "lane_id": "LANE-1",
            "valid": True,
            "confidence": "HIGH",
            "reason": None,
        }

    def test_feature_order_and_values_are_fixed(self):
        self.calculator.calculate(self.observation(1_000_000_000, position_x=1.0))
        self.calculator.calculate(self.observation(1_200_000_000, position_x=2.0))
        result = self.calculator.calculate(
            self.observation(1_400_000_000, position_x=3.0)
        )

        self.assertEqual(result["feature_names"], list(FEATURE_NAMES))
        self.assertEqual(
            result["values"],
            [result["features"][name] for name in FEATURE_NAMES],
        )
        self.assertEqual(len(result["values"]), 7)
        self.assertEqual(result["valid_mask"], [True] * 7)
        self.assertTrue(result["valid"])
        self.assertAlmostEqual(result["features"]["d"], 1.0)
        self.assertAlmostEqual(result["features"]["v_long"], 5.0)
        self.assertAlmostEqual(result["features"]["v_lat"], 0.0)
        self.assertAlmostEqual(result["features"]["a_long"], 0.0)
        self.assertAlmostEqual(result["features"]["a_lat"], 0.0)
        self.assertAlmostEqual(result["features"]["heading_error"], 0.0)
        self.assertAlmostEqual(result["features"]["lane_curvature"], 0.0)

    def test_initial_motion_history_is_marked_invalid(self):
        result = self.calculator.calculate(self.observation(1_000_000_000))

        self.assertEqual(
            result["valid_mask"],
            [True, False, False, False, False, True, True],
        )
        self.assertFalse(result["valid"])
        self.assertEqual(
            result["reasons"]["v_long"],
            "VELOCITY_HISTORY_INSUFFICIENT",
        )

    def test_motion_history_is_isolated_by_tracking_id(self):
        for index in range(3):
            self.calculator.calculate(
                self.observation(
                    1_000_000_000 + index * 200_000_000,
                    tracking_id=1,
                    position_x=1.0 + index,
                )
            )

        other = self.calculator.calculate(
            self.observation(
                1_000_000_000,
                tracking_id=2,
                position_x=5.0,
            )
        )
        self.assertIsNone(other["features"]["v_long"])
        self.assertFalse(other["valid_mask"][1])


if __name__ == "__main__":
    unittest.main()
