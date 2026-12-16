from __future__ import annotations

import unittest

from eagleeye_ai.evaluation import summarize_detection_associations


class DetectionConditionedAssociationTest(unittest.TestCase):
    def test_counts_only_tracked_camera_vehicles_on_valid_sync_frames(self):
        sync = [
            {"lidar_timestamp_ns": "100", "valid": "True"},
            {"lidar_timestamp_ns": "200", "valid": "False"},
            {"lidar_timestamp_ns": "300", "valid": "True"},
        ]
        associations = [
            {"timestamp_ns": "100", "track_id": "1", "lidar_matched": "True", "reason": ""},
            {"timestamp_ns": "100", "track_id": "2", "lidar_matched": "False", "reason": "LIDAR_CLUSTER_NOT_FOUND"},
            {"timestamp_ns": "200", "track_id": "3", "lidar_matched": "False", "reason": "LIDAR_CLUSTER_NOT_FOUND"},
            {"timestamp_ns": "300", "track_id": "4", "lidar_matched": "True", "reason": ""},
        ]

        result = summarize_detection_associations(associations, sync)

        self.assertEqual(result["detected_vehicle_sample_count"], 3)
        self.assertEqual(result["lidar_matched_sample_count"], 2)
        self.assertAlmostEqual(result["association_rate"], 2 / 3)
        self.assertEqual(result["skipped_unsynchronized_detection_count"], 1)
        self.assertEqual(result["unmatched_reason_counts"], {"LIDAR_CLUSTER_NOT_FOUND": 1})

    def test_no_detection_does_not_pass_as_complete_association(self):
        result = summarize_detection_associations(
            [], [{"lidar_timestamp_ns": "100", "valid": "True"}]
        )
        self.assertIsNone(result["association_rate"])
        self.assertEqual(result["detected_vehicle_sample_count"], 0)

    def test_rejects_duplicate_track_in_one_lidar_frame(self):
        row = {"timestamp_ns": "100", "track_id": "1", "lidar_matched": "True"}
        with self.assertRaisesRegex(ValueError, "duplicate camera track"):
            summarize_detection_associations(
                [row, row], [{"lidar_timestamp_ns": "100", "valid": "True"}]
            )

    def test_rejects_association_without_sync_frame(self):
        with self.assertRaisesRegex(ValueError, "absent from sync frames"):
            summarize_detection_associations(
                [{"timestamp_ns": "200", "track_id": "1", "lidar_matched": "True"}],
                [{"lidar_timestamp_ns": "100", "valid": "True"}],
            )
