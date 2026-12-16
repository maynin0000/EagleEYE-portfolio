import math
import json
import tempfile
import unittest
from pathlib import Path

from eagleeye_ai.fusion_mapping import (
    MotionHeadingEstimator,
    MotionHeadingPolicy,
    load_motion_heading_config,
)


class MotionHeadingEstimatorTest(unittest.TestCase):
    def test_uses_hysteresis_around_low_speed(self):
        estimator = MotionHeadingEstimator(MotionHeadingPolicy(activation_confirmations=1))
        self.assertFalse(estimator.update(0, 0.7, 0.0).valid)
        self.assertTrue(estimator.update(100_000_000, 0.9, 0.0).valid)
        self.assertTrue(estimator.update(200_000_000, 0.6, 0.0).valid)
        stopped = estimator.update(300_000_000, 0.4, 0.0)
        self.assertFalse(stopped.valid)
        self.assertEqual(stopped.reason, "LOW_SPEED")

    def test_rejects_one_frame_direction_reversal(self):
        estimator = MotionHeadingEstimator(MotionHeadingPolicy(activation_confirmations=1))
        first = estimator.update(0, 5.0, 0.0)
        reversed_heading = estimator.update(200_000_000, -5.0, 0.0)
        recovered = estimator.update(400_000_000, 5.0, 0.0)
        self.assertEqual(first.heading_rad, 0.0)
        self.assertEqual(reversed_heading.heading_rad, 0.0)
        self.assertEqual(reversed_heading.source, "HELD_VELOCITY_DIRECTION")
        self.assertEqual(reversed_heading.reason, "TURN_RATE_OUTLIER_REJECTED")
        self.assertEqual(recovered.source, "VELOCITY_DIRECTION")

    def test_accepts_gradual_turn_across_angle_wrap(self):
        policy = MotionHeadingPolicy(
            maximum_turn_rate_radps=2.0,
            turn_rate_margin_rad=0.2,
            activation_confirmations=1,
        )
        estimator = MotionHeadingEstimator(policy)
        estimator.update(0, math.cos(math.radians(175)), math.sin(math.radians(175)))
        result = estimator.update(
            100_000_000,
            math.cos(math.radians(-175)),
            math.sin(math.radians(-175)),
        )
        self.assertTrue(result.valid)
        self.assertAlmostEqual(result.heading_rad, math.radians(-175))

    def test_persistent_turn_expires_held_heading_and_recovers(self):
        estimator = MotionHeadingEstimator(MotionHeadingPolicy(activation_confirmations=1))
        estimator.update(0, 5.0, 0.0)
        outputs = [estimator.update(step * 200_000_000, 0.0, -5.0) for step in range(1, 7)]
        self.assertTrue(all(row.source == "HELD_VELOCITY_DIRECTION" for row in outputs[:3]))
        self.assertTrue(all(not row.valid and row.heading_rad is None for row in outputs[3:5]))
        self.assertTrue(all(row.reason == "HEADING_RECOVERY_PENDING" for row in outputs[3:5]))
        self.assertTrue(outputs[5].valid)
        self.assertAlmostEqual(outputs[5].heading_rad, -math.pi / 2)

    def test_recovery_requires_consistent_candidates(self):
        estimator = MotionHeadingEstimator(MotionHeadingPolicy(activation_confirmations=1))
        estimator.update(0, 5.0, 0.0)
        for step in range(1, 4):
            estimator.update(step * 200_000_000, 0.0, 5.0)
        candidates = [(0.0, 5.0), (0.0, -5.0), (0.0, 5.0), (0.0, 5.0), (0.0, 5.0)]
        outputs = [estimator.update((step + 4) * 200_000_000, *velocity) for step, velocity in enumerate(candidates)]
        self.assertTrue(all(not row.valid for row in outputs[:4]))
        self.assertAlmostEqual(outputs[-1].heading_rad, math.pi / 2)

    def test_stopped_vehicle_restarts_without_stale_turn_gate(self):
        estimator = MotionHeadingEstimator(MotionHeadingPolicy(activation_confirmations=2))
        estimator.update(0, 5.0, 0.0)
        estimator.update(200_000_000, 5.0, 0.0)
        self.assertFalse(estimator.update(400_000_000, 0.1, 0.0).valid)
        self.assertFalse(estimator.update(600_000_000, -5.0, 0.0).valid)
        restarted = estimator.update(800_000_000, -5.0, 0.0)
        self.assertTrue(restarted.valid)
        self.assertAlmostEqual(abs(restarted.heading_rad), math.pi)

    def test_missing_velocity_is_not_replaced_with_zero_heading(self):
        result = MotionHeadingEstimator().update(0, None, None)
        self.assertFalse(result.valid)
        self.assertIsNone(result.heading_rad)
        self.assertEqual(result.reason, "VELOCITY_UNAVAILABLE")

    def test_resets_after_long_gap(self):
        estimator = MotionHeadingEstimator(MotionHeadingPolicy(activation_confirmations=1))
        estimator.update(0, 5.0, 0.0)
        result = estimator.update(1_000_000_000, -5.0, 0.0)
        self.assertAlmostEqual(abs(result.heading_rad), math.pi)

    def test_requires_sustained_speed_before_activation(self):
        estimator = MotionHeadingEstimator(MotionHeadingPolicy(activation_confirmations=3))
        self.assertEqual(estimator.update(0, 1.0, 0.0).reason, "HEADING_ACTIVATION_PENDING")
        self.assertEqual(estimator.update(100_000_000, 1.0, 0.0).reason, "HEADING_ACTIVATION_PENDING")
        self.assertTrue(estimator.update(200_000_000, 1.0, 0.0).valid)

    def test_loads_versioned_policy(self):
        document = {
            "motion_heading_config_version": "test-v1",
            "policy": {
                "activation_speed_mps": 1.0,
                "deactivation_speed_mps": 0.7,
                "maximum_turn_rate_radps": 1.5,
                "turn_rate_margin_rad": 0.1,
                "maximum_gap_seconds": 0.5,
                "activation_confirmations": 2,
            },
        }
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config.json"
            path.write_text(json.dumps(document), encoding="utf-8")
            config = load_motion_heading_config(path)
        self.assertEqual(config.version, "test-v1")
        self.assertEqual(config.policy.activation_confirmations, 2)

    def test_active_config_has_bounded_hold_and_recovery(self):
        config = load_motion_heading_config(
            Path(__file__).resolve().parents[3] / "configs/fusion_mapping/motion_heading.json"
        )
        self.assertEqual(config.version, "morai-motion-heading-v1.1.0")
        self.assertEqual(config.policy.maximum_heading_hold_seconds, 0.6)
        self.assertEqual(config.policy.recovery_confirmations, 3)


if __name__ == "__main__":
    unittest.main()
