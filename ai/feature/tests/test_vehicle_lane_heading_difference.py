"""차량·차선 방향 차이 계산 규칙을 검증합니다."""

import math
import sys
import unittest
from pathlib import Path


sys.path.insert(0, str(Path(__file__).parents[1]))

from runtime.vehicle_lane_heading_difference_calculator import (
    VehicleLaneHeadingDifferenceCalculator,
)


class VehicleLaneHeadingDifferenceTest(unittest.TestCase):
    def setUp(self):
        self.calculator = VehicleLaneHeadingDifferenceCalculator()
        self.observation = {
            "timestamp_ns": 1,
            "tracking_id": 7,
            "lane_id": "LANE-1",
            "heading_rad": 0.0,
            "ego_heading_rad": 0.0,
            "speed_mps": 1.0,
            "valid": True,
            "confidence": "HIGH",
            "reason": None,
        }
        self.lane_feature = {
            "lane_id": "LANE-1",
            "tangent_x": 1.0,
            "tangent_y": 0.0,
            "valid": True,
            "reason": None,
        }

    def calculate_degrees(self, vehicle_degrees, lane_degrees):
        observation = {
            **self.observation,
            "heading_rad": math.radians(vehicle_degrees),
        }
        lane_feature = {
            **self.lane_feature,
            "tangent_x": math.cos(math.radians(lane_degrees)),
            "tangent_y": math.sin(math.radians(lane_degrees)),
        }
        return self.calculator.calculate(observation, lane_feature)

    def test_same_direction_is_zero(self):
        result = self.calculate_degrees(30, 30)
        self.assertAlmostEqual(result["heading_difference_rad"], 0.0)

    def test_five_degrees_left_is_negative(self):
        result = self.calculate_degrees(35, 30)
        self.assertAlmostEqual(
            result["heading_difference_rad"], math.radians(-5)
        )

    def test_angle_wraps_across_boundary(self):
        result = self.calculate_degrees(-179, 179)
        self.assertAlmostEqual(
            result["heading_difference_rad"], math.radians(-2)
        )

    def test_opposite_map_tangent_is_aligned_to_vehicle_forward(self):
        result = self.calculate_degrees(180, 0)
        self.assertAlmostEqual(result["heading_difference_rad"], 0.0)
        self.assertTrue(result["lane_direction_reversed"])

    def test_result_stays_between_minus_and_plus_ninety_degrees(self):
        left = self.calculate_degrees(100, 0)
        right = self.calculate_degrees(-100, 0)
        self.assertAlmostEqual(left["heading_difference_rad"], math.radians(80))
        self.assertAlmostEqual(right["heading_difference_rad"], math.radians(-80))

    def test_left_is_negative_and_right_is_positive(self):
        left = self.calculate_degrees(20, 0)
        right = self.calculate_degrees(-20, 0)
        self.assertAlmostEqual(left["heading_difference_rad"], math.radians(-20))
        self.assertAlmostEqual(right["heading_difference_rad"], math.radians(20))

    def test_missing_vehicle_heading_is_invalid(self):
        observation = {**self.observation, "heading_rad": None}
        result = self.calculator.calculate(observation, self.lane_feature)
        self.assertFalse(result["valid"])
        self.assertEqual(result["reason"], "VEHICLE_HEADING_MISSING")

    def test_missing_ego_heading_is_invalid(self):
        observation = {**self.observation, "ego_heading_rad": None}
        result = self.calculator.calculate(observation, self.lane_feature)
        self.assertFalse(result["valid"])
        self.assertEqual(result["reason"], "EGO_HEADING_MISSING")

    def test_low_speed_is_invalid(self):
        observation = {**self.observation, "speed_mps": 0.49}
        result = self.calculator.calculate(observation, self.lane_feature)
        self.assertFalse(result["valid"])
        self.assertEqual(result["reason"], "LOW_SPEED")

    def test_speed_hysteresis_prevents_boundary_toggling(self):
        stopped = self.calculator.calculate(
            {**self.observation, "speed_mps": 0.4}, self.lane_feature
        )
        middle_while_stopped = self.calculator.calculate(
            {**self.observation, "speed_mps": 0.7}, self.lane_feature
        )
        resumed = self.calculator.calculate(
            {**self.observation, "speed_mps": 0.8}, self.lane_feature
        )
        middle_while_active = self.calculator.calculate(
            {**self.observation, "speed_mps": 0.7}, self.lane_feature
        )
        stopped_again = self.calculator.calculate(
            {**self.observation, "speed_mps": 0.49}, self.lane_feature
        )
        self.assertFalse(stopped["valid"])
        self.assertFalse(middle_while_stopped["valid"])
        self.assertTrue(resumed["valid"])
        self.assertTrue(middle_while_active["valid"])
        self.assertFalse(stopped_again["valid"])

    def test_vehicle_and_lane_are_relative_to_ego_forward(self):
        observation = {
            **self.observation,
            "ego_heading_rad": math.radians(30),
            "heading_rad": math.radians(40),
        }
        lane_feature = {
            **self.lane_feature,
            "tangent_x": math.cos(math.radians(35)),
            "tangent_y": math.sin(math.radians(35)),
        }
        result = self.calculator.calculate(observation, lane_feature)
        self.assertAlmostEqual(result["ego_heading_rad"], 0.0)
        self.assertAlmostEqual(result["vehicle_heading_rad"], math.radians(-10))
        self.assertAlmostEqual(result["lane_heading_rad"], math.radians(-5))
        self.assertAlmostEqual(result["heading_difference_rad"], math.radians(-5))

    def test_invalid_lane_direction_is_not_replaced_with_zero(self):
        lane_feature = {
            **self.lane_feature,
            "tangent_x": 0.0,
            "tangent_y": 0.0,
        }
        result = self.calculator.calculate(self.observation, lane_feature)
        self.assertFalse(result["valid"])
        self.assertIsNone(result["heading_difference_rad"])


if __name__ == "__main__":
    unittest.main()
