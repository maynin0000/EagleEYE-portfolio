import math
import unittest

from eagleeye_ai.evaluation.dynamic_response import DynamicStateSample, summarize_dynamic_response


class DynamicResponseTest(unittest.TestCase):
    def test_reports_positive_speed_lag_and_preserved_change_gain(self):
        samples = []
        speeds = [0.0, 0.0, 1.0, 2.0, 3.0, 4.0, 4.0]
        delayed = [0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 4.0]
        for index, (gt_speed, estimate_speed) in enumerate(zip(speeds, delayed)):
            samples.append(
                DynamicStateSample(
                    timestamp_ns=index * 100_000_000,
                    gt_speed_mps=gt_speed,
                    estimated_speed_mps=estimate_speed,
                    gt_heading_rad=0.0,
                    estimated_heading_rad=0.0,
                    gt_acceleration_mps2=1.0,
                    gt_yaw_rate_radps=0.0,
                )
            )

        result = summarize_dynamic_response(samples, lag_step_ms=100, max_lag_ms=300)

        self.assertEqual(result["speed"]["lag_ms"], 100)
        self.assertAlmostEqual(result["speed"]["lag_adjusted_mae"], 0.0)
        self.assertGreater(result["speed"]["change_gain"], 0.7)

    def test_wraps_heading_error_across_pi(self):
        samples = []
        headings = [3.05, 3.10, -3.13, -3.08]
        for index, heading in enumerate(headings):
            samples.append(
                DynamicStateSample(
                    timestamp_ns=index * 100_000_000,
                    gt_speed_mps=5.0,
                    estimated_speed_mps=5.0,
                    gt_heading_rad=heading,
                    estimated_heading_rad=heading + 0.02,
                    gt_acceleration_mps2=0.0,
                    gt_yaw_rate_radps=0.2,
                )
            )

        result = summarize_dynamic_response(samples, lag_step_ms=100, max_lag_ms=0)

        self.assertAlmostEqual(result["heading"]["zero_lag_mae_deg"], math.degrees(0.02))

    def test_requires_strictly_increasing_timestamps(self):
        sample = DynamicStateSample(1, 1.0, 1.0, 0.0, 0.0, 1.0, 0.0)
        with self.assertRaisesRegex(ValueError, "strictly increasing"):
            summarize_dynamic_response([sample, sample])


if __name__ == "__main__":
    unittest.main()
