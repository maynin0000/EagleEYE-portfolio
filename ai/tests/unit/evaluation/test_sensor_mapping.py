import math
import unittest

from eagleeye_ai.evaluation import (
    EstimatedMapping,
    GroundTruthMapping,
    interpolate_ground_truth,
    match_and_measure,
    summarize_mapping_errors,
)


def estimate(timestamp, track_id=1, x=10.0):
    return EstimatedMapping(timestamp, track_id, x, 0.0, x, 0.0, 2.0, 0.0)


def truth(timestamp, x=10.0, heading=0.0):
    return GroundTruthMapping(timestamp, x, 0.0, x, 0.0, 2.0, 0.0, heading)


class SensorMappingEvaluationTest(unittest.TestCase):
    def test_linearly_interpolates_position_and_velocity_at_estimate_time(self):
        before = GroundTruthMapping(100, 0, 2, 10, 20, 2, 4, 0)
        after = GroundTruthMapping(300, 4, 6, 14, 28, 6, 8, 1)

        result = interpolate_ground_truth([before, after], 150)

        self.assertEqual(result.value.timestamp_ns, 150)
        self.assertEqual(result.value.relative_x, 1)
        self.assertEqual(result.value.relative_y, 3)
        self.assertEqual(result.value.position_x, 11)
        self.assertEqual(result.value.position_y, 22)
        self.assertEqual(result.value.velocity_x, 3)
        self.assertEqual(result.value.velocity_y, 5)
        self.assertEqual(result.nearest_source_timestamp_ns, 100)
        self.assertEqual(result.nearest_source_delta_ns, -50)
        self.assertEqual(result.source_span_ns, 200)

    def test_circularly_interpolates_heading_across_pi_boundary(self):
        result = interpolate_ground_truth(
            [truth(100, heading=math.radians(179)), truth(300, heading=math.radians(-179))],
            200,
        )

        self.assertAlmostEqual(abs(result.value.heading_rad), math.pi)

    def test_does_not_extrapolate_or_cross_large_gt_gap(self):
        rows = [truth(100), truth(500)]
        self.assertIsNone(interpolate_ground_truth(rows, 50))
        self.assertIsNone(interpolate_ground_truth(rows, 600))
        self.assertIsNone(interpolate_ground_truth(rows, 300, max_interpolation_span_ns=300))

    def test_rejects_duplicate_gt_timestamps(self):
        with self.assertRaisesRegex(ValueError, "must be unique"):
            interpolate_ground_truth([truth(100), truth(100)], 100)

    def test_interpolates_multiple_estimates_from_the_same_gt_interval(self):
        errors = match_and_measure(
            [estimate(150), estimate(250)],
            [truth(100), truth(300)],
            max_timestamp_delta_ns=100,
        )
        self.assertEqual(len(errors), 2)
        self.assertEqual(errors[0].gt_timestamp_ns, 150)
        self.assertEqual(errors[1].gt_timestamp_ns, 250)
        self.assertEqual(errors[0].nearest_gt_delta_ms, -0.00005)

    def test_excludes_timestamp_outside_tolerance(self):
        self.assertEqual(
            match_and_measure([estimate(250)], [truth(100), truth(500)], max_timestamp_delta_ns=100),
            (),
        )

    def test_matches_multiple_objects_at_the_same_timestamp(self):
        estimates = [
            EstimatedMapping(100, 11, 10, 0, 10, 0, 2, 0, "car-a"),
            EstimatedMapping(100, 22, 30, 0, 30, 0, 4, 0, "car-b"),
        ]
        ground_truth = [
            GroundTruthMapping(100, 10, 0, 10, 0, 2, 0, 0, "car-a"),
            GroundTruthMapping(100, 30, 0, 30, 0, 4, 0, 0, "car-b"),
        ]

        errors = match_and_measure(estimates, ground_truth)

        self.assertEqual(len(errors), 2)
        self.assertEqual({row.gt_object_id for row in errors}, {"car-a", "car-b"})
        self.assertTrue(all(row.map_position_error_m == 0 for row in errors))

    def test_requires_object_id_for_multi_object_ground_truth(self):
        ground_truth = [
            GroundTruthMapping(100, 10, 0, 10, 0, 2, 0, 0, "car-a"),
            GroundTruthMapping(100, 30, 0, 30, 0, 4, 0, 0, "car-b"),
        ]

        with self.assertRaisesRegex(ValueError, "gt_object_id is required"):
            match_and_measure([estimate(100)], ground_truth)

    def test_computes_position_speed_and_wrapped_heading_errors(self):
        errors = match_and_measure(
            [EstimatedMapping(100, 1, 3, 4, 3, 4, -2, -0.01)],
            [GroundTruthMapping(100, 0, 0, 0, 0, -1, 0, -math.pi + 0.01)],
        )
        self.assertAlmostEqual(errors[0].relative_position_error_m, 5.0)
        self.assertAlmostEqual(errors[0].map_position_error_m, 5.0)
        self.assertAlmostEqual(errors[0].speed_error_mps, 1.000025, places=5)
        self.assertLess(errors[0].heading_error_rad, 0.02)

    def test_prefers_explicit_stabilized_heading(self):
        errors = match_and_measure(
            [EstimatedMapping(100, 1, 0, 0, 0, 0, -2, 0, heading_rad=0.1)],
            [GroundTruthMapping(100, 0, 0, 0, 0, 2, 0, 0.0)],
        )
        self.assertAlmostEqual(errors[0].heading_error_rad, 0.1)

    def test_keeps_explicitly_invalid_heading_unmeasured(self):
        errors = match_and_measure(
            [EstimatedMapping(100, 1, 0, 0, 0, 0, -2, 0, heading_valid=False)],
            [GroundTruthMapping(100, 0, 0, 0, 0, 2, 0, 0.0)],
        )
        self.assertIsNone(errors[0].heading_error_rad)

    def test_summary_reports_rate_percentiles_and_id_changes(self):
        errors = match_and_measure(
            [estimate(100, 1, 10), estimate(200, 2, 12)],
            [truth(100, 9), truth(200, 10)],
        )
        summary = summarize_mapping_errors(errors, estimate_count=4)
        self.assertEqual(summary["matched_count"], 2)
        self.assertEqual(summary["match_rate"], 0.5)
        self.assertEqual(summary["track_id_changes"], 1)
        self.assertAlmostEqual(summary["map_position_m"]["mae"], 1.5)

    def test_summary_rejects_a_mapping_rate_over_one(self):
        errors = match_and_measure(
            [estimate(100, 1, 10), estimate(200, 2, 12)],
            [truth(100, 9), truth(200, 10)],
        )

        with self.assertRaisesRegex(ValueError, "exceeds expected estimate count"):
            summarize_mapping_errors(errors, estimate_count=1)

    def test_summary_separates_nearest_gt_gap_and_missing_interval(self):
        errors = match_and_measure(
            [estimate(200)],
            [truth(100), truth(300)],
            max_timestamp_delta_ns=100,
        )
        summary = summarize_mapping_errors(
            errors,
            estimate_count=3,
            estimate_timestamps_ns=[100, 200, 300],
        )
        self.assertEqual(summary["nearest_gt_abs_ms"]["mae"], 0.0001)
        self.assertEqual(summary["maximum_missing_count"], 1)
        self.assertEqual(summary["maximum_missing_interval_ms"], 0.0001)


if __name__ == "__main__":
    unittest.main()
