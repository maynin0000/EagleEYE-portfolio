from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path

from eagleeye_ai.evaluation import (
    EstimatedMapping,
    GroundTruthMapping,
    MultiVehicleEvaluationConfig,
    VisibilitySample,
    evaluate_multi_vehicle,
    load_multi_vehicle_evaluation_config,
)

SECOND = 1_000_000_000


def truth(timestamp_ns: int, object_id: str, x: float, speed: float = 2.0):
    return GroundTruthMapping(
        timestamp_ns=timestamp_ns,
        relative_x=x,
        relative_y=0.0,
        position_x=x,
        position_y=0.0,
        velocity_x=speed,
        velocity_y=0.0,
        heading_rad=0.0,
        gt_object_id=object_id,
    )


def estimate(timestamp_ns: int, track_id: int, x: float, speed: float = 2.0):
    return EstimatedMapping(
        timestamp_ns=timestamp_ns,
        track_id=track_id,
        relative_x=x,
        relative_y=0.0,
        position_x=x,
        position_y=0.0,
        velocity_x=speed,
        velocity_y=0.0,
        heading_rad=0.0,
        heading_valid=True,
    )


class MultiVehicleEvaluationTest(unittest.TestCase):
    def test_matches_two_objects_one_to_one_and_reports_per_object_errors(self):
        timestamps = (0, SECOND)
        ground_truth = [
            truth(timestamp, object_id, base + timestamp / SECOND)
            for timestamp in timestamps
            for object_id, base in (("car-a", 0.0), ("car-b", 10.0))
        ]
        estimates = [
            estimate(timestamp, track_id, base + timestamp / SECOND + 0.1)
            for timestamp in timestamps
            for track_id, base in ((9, 10.0), (3, 0.0))
        ]

        result = evaluate_multi_vehicle(
            estimates,
            ground_truth,
            frame_timestamps_ns=timestamps,
        )

        self.assertEqual(result["matched_sample_count"], 4)
        self.assertEqual(result["mapping_rate"], 1.0)
        self.assertEqual(result["gt_vehicle_state_coverage_rate"], 1.0)
        self.assertEqual(result["mapping_rate_basis"], "all_evaluable_gt_object_ticks")
        self.assertEqual(result["fusion_id_switch_count"], 0)
        self.assertEqual(result["identity"]["idf1"], 1.0)
        self.assertEqual(result["objects"]["car-a"]["fusion_track_ids"], [3])
        self.assertEqual(result["objects"]["car-b"]["fusion_track_ids"], [9])
        self.assertAlmostEqual(result["objects"]["car-a"]["map_position_m"]["mae"], 0.1)

    def test_maximizes_assignment_count_before_minimizing_distance(self):
        ground_truth = [truth(0, "car-a", 0.0), truth(0, "car-b", 4.0)]
        estimates = [estimate(0, 1, 0.1), estimate(0, 2, 0.2)]

        result = evaluate_multi_vehicle(
            estimates,
            ground_truth,
            config=MultiVehicleEvaluationConfig(max_assignment_distance_m=5.0),
        )

        self.assertEqual(result["matched_sample_count"], 2)
        self.assertEqual(result["false_track_sample_count"], 0)
        self.assertGreater(result["ambiguous_track_candidate_count"], 0)
        self.assertGreater(result["duplicate_track_candidate_count"], 0)

    def test_counts_switch_and_failed_occlusion_recovery_after_short_gap(self):
        timestamps = tuple(range(4))
        ground_truth = [
            truth(timestamp * SECOND, object_id, base + timestamp)
            for timestamp in timestamps
            for object_id, base in (("car-a", 0.0), ("car-b", 20.0))
        ]
        estimates = []
        for timestamp in timestamps:
            if timestamp != 1:
                estimates.append(
                    estimate(timestamp * SECOND, 10 if timestamp == 0 else 11, float(timestamp))
                )
            estimates.append(estimate(timestamp * SECOND, 20, 20.0 + timestamp))
        visibility = [
            VisibilitySample(timestamp * SECOND, object_id, not (object_id == "car-a" and timestamp == 1))
            for timestamp in timestamps
            for object_id in ("car-a", "car-b")
        ]

        result = evaluate_multi_vehicle(
            estimates,
            ground_truth,
            frame_timestamps_ns=(timestamp * SECOND for timestamp in timestamps),
            visibility_samples=visibility,
        )

        car_a = result["objects"]["car-a"]
        self.assertEqual(car_a["id_switch_count"], 1)
        self.assertEqual(car_a["short_gap_recovery"]["event_count"], 1)
        self.assertEqual(car_a["short_gap_recovery"]["rate"], 0.0)
        self.assertTrue(car_a["occlusion_recovery"]["measured"])
        self.assertEqual(car_a["occlusion_recovery"]["event_count"], 1)
        self.assertEqual(result["observable_mapping_rate"], 1.0)

    def test_reports_fusion_id_transfer_between_gt_objects(self):
        ground_truth = [
            truth(0, "car-a", 0.0),
            truth(0, "car-b", 10.0),
            truth(SECOND, "car-a", 1.0),
            truth(SECOND, "car-b", 11.0),
        ]
        estimates = [
            estimate(0, 1, 0.0),
            estimate(0, 2, 10.0),
            estimate(SECOND, 1, 11.0),
            estimate(SECOND, 2, 1.0),
        ]

        result = evaluate_multi_vehicle(estimates, ground_truth)

        self.assertEqual(result["fusion_id_switch_count"], 2)
        self.assertEqual(result["fusion_id_transfer_count"], 2)
        self.assertEqual(len(result["fusion_id_transfer_events"]), 2)
        self.assertEqual(result["identity"]["idtp"], 2)
        self.assertEqual(result["identity"]["idf1"], 0.5)

    def test_evaluation_region_excludes_unannotated_object_frames(self):
        rows = [truth(t, object_id, base) for t in (0, SECOND)
                for object_id, base in (("a", 0), ("b", 10))]
        result = evaluate_multi_vehicle(
            [estimate(0, 1, 0), estimate(0, 2, 10)], rows,
            frame_timestamps_ns=(0, SECOND),
            evaluable_samples={(0, "a"), (0, "b")},
        )
        self.assertTrue(result["evaluation_region_annotated"])
        self.assertEqual(result["expected_gt_sample_count"], 2)


    def test_reports_five_concurrent_vehicles_without_cross_object_id_changes(self):
        ground_truth = [truth(0, f"car-{index}", index * 10.0) for index in range(5)]
        estimates = [estimate(0, 100 + index, index * 10.0) for index in reversed(range(5))]

        result = evaluate_multi_vehicle(estimates, ground_truth)

        self.assertEqual(result["gt_object_count"], 5)
        self.assertEqual(result["max_concurrent_gt"], 5)
        self.assertEqual(result["max_concurrent_estimates"], 5)
        self.assertEqual(result["fusion_id_switch_count"], 0)
        self.assertEqual(len(result["objects"]), 5)

    def test_rejects_duplicate_gt_timestamp_within_object(self):
        with self.assertRaisesRegex(ValueError, "duplicate GT timestamp"):
            evaluate_multi_vehicle(
                [estimate(0, 1, 0), estimate(0, 2, 10)],
                [truth(0, "car-a", 0), truth(0, "car-a", 1), truth(0, "car-b", 10)],
            )

    def test_loads_versioned_config_and_rejects_unknown_schema(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config.json"
            path.write_text(
                json.dumps(
                    {
                        "schema_version": 1,
                        "evaluation_config_version": "test-v1",
                        "max_assignment_distance_m": 4,
                        "max_timestamp_delta_ms": 100,
                        "max_interpolation_span_ms": 200,
                        "short_gap_max_s": 3,
                    }
                ),
                encoding="utf-8",
            )
            config = load_multi_vehicle_evaluation_config(path)
            self.assertEqual(config.version, "test-v1")
            self.assertEqual(config.max_timestamp_delta_ns, 100_000_000)
            path.write_text('{"schema_version": 2}', encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "unsupported"):
                load_multi_vehicle_evaluation_config(path)


if __name__ == "__main__":
    unittest.main()
