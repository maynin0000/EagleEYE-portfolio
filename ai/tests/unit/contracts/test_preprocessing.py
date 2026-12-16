import json
import tempfile
import unittest
from pathlib import Path

from eagleeye_ai.contracts import join_pipeline_rows, write_observations_jsonl


class PreprocessingContractTest(unittest.TestCase):
    def association(self, **overrides):
        row = {
            "timestamp_ns": "100",
            "track_id": "7",
            "center_relative_x": "10.2",
            "center_relative_y": "-0.3",
            "center_confidence": "0.85",
            "lidar_matched": "True",
            "lane_id": "A1",
        }
        row.update(overrides)
        return row

    def state(self, **overrides):
        row = {
            "timestamp_ns": "100",
            "track_id": "2",
            "camera_track_id": "7",
            "fusion_track_id": "2",
            "position_x": "100.0",
            "position_y": "200.0",
            "velocity_x": "3.0",
            "velocity_y": "4.0",
            "velocity_valid": "True",
            "ego_heading_rad": "0.5",
            "tracking_status": "MEASURED",
            "measurement_accepted": "True",
            "measurement_age_ms": "0.0",
            "source_timestamp_ns": "100",
            "position_std_m": "1.0",
            "speed_std_mps": "0.5",
        }
        row.update(overrides)
        return row

    def test_exports_stable_fusion_id_and_per_field_provenance(self):
        item = join_pipeline_rows([self.state()], [self.association()])[0]
        self.assertEqual(item.tracking_id, 2)
        self.assertEqual(item.camera_tracking_id, 7)
        self.assertEqual(item.position_source, "LIDAR_CENTER_MEASUREMENT")
        self.assertAlmostEqual(item.speed_mps, 5.0)
        self.assertTrue(item.heading_valid)
        self.assertEqual(item.heading_source, "VELOCITY_DIRECTION")
        self.assertEqual(item.lane_id, "A1")
        self.assertEqual(item.measurement_timestamp_ns, 100)
        self.assertEqual(item.position_std_m, 1.0)

    def test_missing_values_remain_none_with_field_reasons(self):
        item = join_pipeline_rows(
            [self.state(position_x="", position_y="", velocity_x="", velocity_y="", velocity_valid="False")],
            [],
        )[0]
        self.assertFalse(item.valid)
        self.assertIsNone(item.position_x)
        self.assertIsNone(item.speed_mps)
        self.assertIsNone(item.heading_rad)
        self.assertEqual(item.position_source, "UNAVAILABLE")
        self.assertEqual(item.speed_source, "UNAVAILABLE")
        self.assertEqual(item.heading_reason, "HEADING_UNAVAILABLE")

    def test_low_speed_does_not_publish_false_heading(self):
        item = join_pipeline_rows(
            [self.state(velocity_x="0.2", velocity_y="0.0")],
            [self.association()],
        )[0]
        self.assertTrue(item.speed_valid)
        self.assertFalse(item.heading_valid)
        self.assertIsNone(item.heading_rad)
        self.assertEqual(item.heading_reason, "LOW_SPEED")

    def test_preserves_stabilized_heading_and_provenance(self):
        item = join_pipeline_rows(
            [self.state(
                heading_rad="1.25",
                heading_valid="True",
                heading_source="HELD_VELOCITY_DIRECTION",
                heading_reason="TURN_RATE_OUTLIER_REJECTED",
            )],
            [self.association()],
        )[0]
        self.assertEqual(item.heading_rad, 1.25)
        self.assertEqual(item.heading_source, "HELD_VELOCITY_DIRECTION")
        self.assertEqual(item.heading_reason, "TURN_RATE_OUTLIER_REJECTED")

    def test_explicit_invalid_heading_is_not_recomputed_from_velocity(self):
        item = join_pipeline_rows(
            [self.state(
                heading_rad="",
                heading_valid="False",
                heading_source="UNAVAILABLE",
                heading_reason="HEADING_ACTIVATION_PENDING",
            )],
            [self.association()],
        )[0]
        self.assertIsNone(item.heading_rad)
        self.assertFalse(item.heading_valid)
        self.assertEqual(item.heading_reason, "HEADING_ACTIVATION_PENDING")

    def test_rejects_non_increasing_timestamp_per_fusion_track(self):
        with self.assertRaisesRegex(ValueError, "timestamps must increase"):
            join_pipeline_rows(
                [self.state(), self.state(camera_track_id="8")],
                [self.association(), self.association(track_id="8")],
            )

    def test_zero_fusion_and_lane_ids_are_preserved(self):
        item = join_pipeline_rows(
            [self.state(fusion_track_id=0, lane_id=0)], [self.association(lane_id="A1")],
        )[0]
        self.assertEqual(item.tracking_id, 0)
        self.assertEqual(item.lane_id, "0")

    def test_one_fresh_prediction_is_usable_but_stale_prediction_is_not(self):
        fresh = join_pipeline_rows(
            [self.state(tracking_status="PREDICTED", measurement_accepted="False",
                        measurement_age_ms="300")], [],
        )[0]
        stale = join_pipeline_rows(
            [self.state(tracking_status="PREDICTED", measurement_accepted="False",
                        measurement_age_ms="301")], [],
        )[0]
        self.assertEqual(fresh.confidence, "HIGH")
        self.assertEqual(fresh.position_source, "STATE_FILTER_PREDICTION")
        self.assertEqual(stale.confidence, "LOW")
        self.assertEqual(stale.reason, "STALE_PREDICTION")

    def test_prediction_without_bounded_uncertainty_is_unusable(self):
        item = join_pipeline_rows(
            [self.state(tracking_status="PREDICTED", measurement_accepted="False",
                        measurement_age_ms="250", position_std_m="2.1")], [],
        )[0]
        self.assertEqual(item.confidence, "LOW")
        self.assertEqual(item.reason, "PREDICTION_UNCERTAINTY_UNAVAILABLE_OR_HIGH")

    def test_writes_jsonl_without_nan_or_zero_filling(self):
        item = join_pipeline_rows(
            [self.state(velocity_x="", velocity_y="", velocity_valid="False")],
            [self.association()],
        )[0]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "observations.jsonl"
            write_observations_jsonl(path, [item])
            document = json.loads(path.read_text(encoding="utf-8"))
        self.assertIsNone(document["speed_mps"])
        self.assertFalse(document["speed_valid"])
        self.assertEqual(document["schema_version"], "1.2.0")

    def test_shared_examples_follow_the_runtime_contract(self):
        ai_root = Path(__file__).parents[3]
        path = ai_root / "contracts" / "v1" / "examples" / "preprocessed_observations.jsonl"
        documents = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
        self.assertEqual(len(documents), 2)
        self.assertTrue(all(item["schema_version"] == "1.2.0" for item in documents))
        self.assertTrue(all("measurement_timestamp_ns" in item and "position_std_m" in item
                            for item in documents))
        self.assertFalse(documents[0]["heading_valid"])
        self.assertIsNone(documents[0]["heading_rad"])
        self.assertTrue(documents[1]["heading_valid"])
        self.assertEqual(documents[1]["tracking_id"], documents[0]["tracking_id"])


if __name__ == "__main__":
    unittest.main()
