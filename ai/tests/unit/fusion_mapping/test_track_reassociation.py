import unittest
from pathlib import Path

from eagleeye_ai.fusion_mapping import (
    MapStateTrackReassociator,
    TrackObservation,
    TrackReassociationPolicy,
    load_track_reassociation_config,
    requires_kinematic_reinitialization,
)


def policy(**overrides):
    values = {
        "max_missing_seconds": 3.0,
        "retirement_seconds": 3.0,
        "kinematic_reinitialization_seconds": 1.0,
        "max_prediction_distance_m": 6.0,
        "prediction_distance_growth_mps": 1.0,
        "max_velocity_difference_mps": 8.0,
        "max_heading_difference_rad": 0.8,
        "max_appearance_distance": 0.70,
        "ambiguity_margin": 0.08,
        "position_weight": 0.5,
        "velocity_weight": 0.2,
        "heading_weight": 0.15,
        "appearance_weight": 0.15,
        "same_camera_bonus": 0.2,
    }
    values.update(overrides)
    return TrackReassociationPolicy(**values)


class MapStateTrackReassociatorTest(unittest.TestCase):
    def test_repository_config_is_valid(self):
        config = load_track_reassociation_config(
            Path(__file__).resolve().parents[3] / "configs" / "fusion_mapping" / "track_reassociation.json"
        )

        self.assertEqual(config.version, "morai-track-reassociation-v2.1.0")
        self.assertEqual(config.policy.max_missing_seconds, 3.0)
        self.assertEqual(config.policy.retirement_seconds, 3.0)
        self.assertEqual(config.policy.kinematic_reinitialization_seconds, 1.0)
        self.assertEqual(config.policy.max_appearance_distance, 0.70)

    def test_legacy_one_second_config_remains_loadable(self):
        config = load_track_reassociation_config(
            Path(__file__).resolve().parents[3]
            / "configs"
            / "fusion_mapping"
            / "track_reassociation_v1.json"
        )

        self.assertEqual(config.version, "morai-track-reassociation-v1.0.0")
        self.assertEqual(config.policy.max_missing_seconds, 1.0)
        self.assertEqual(config.policy.prediction_distance_growth_mps, 0.0)

    def test_unlocalized_camera_track_keeps_reserved_fusion_id(self):
        manager = MapStateTrackReassociator(policy())
        reserved = manager.ensure_camera_track(0, 7)

        measured = manager.assign(100_000_000, [TrackObservation(7, 1.0, 2.0)])[0]

        self.assertEqual(measured.fusion_track_id, reserved)
        self.assertFalse(measured.is_new_track)

    def test_changed_camera_id_is_recovered_through_three_seconds(self):
        for gap_seconds in (0.5, 1.0, 2.0, 3.0):
            with self.subTest(gap_seconds=gap_seconds):
                manager = MapStateTrackReassociator(policy())
                first = manager.assign(
                    0,
                    [TrackObservation(10, 0.0, 0.0, velocity_x=2.0, velocity_y=0.0)],
                )[0]

                after_occlusion = manager.assign(
                    round(gap_seconds * 1_000_000_000),
                    [
                        TrackObservation(
                            99,
                            2.0 * gap_seconds,
                            0.0,
                            velocity_x=2.0,
                            velocity_y=0.0,
                        )
                    ],
                )[0]

                self.assertEqual(after_occlusion.fusion_track_id, first.fusion_track_id)
                self.assertTrue(after_occlusion.reassociated)
                self.assertEqual(after_occlusion.previous_camera_track_id, 10)
                self.assertEqual(after_occlusion.reason, "MAP_STATE_REASSOCIATED")
                self.assertEqual(after_occlusion.memory_age_ms, gap_seconds * 1_000)

    def test_position_gate_prevents_forced_reassociation(self):
        manager = MapStateTrackReassociator(policy(max_prediction_distance_m=3.0))
        first = manager.assign(0, [TrackObservation(1, 0.0, 0.0)])[0]

        far = manager.assign(500_000_000, [TrackObservation(2, 20.0, 0.0)])[0]

        self.assertNotEqual(far.fusion_track_id, first.fusion_track_id)
        self.assertTrue(far.is_new_track)
        self.assertEqual(far.reason, "NO_CANDIDATE_NEW_TRACK")

    def test_same_camera_outlier_keeps_identity_without_poisoning_map_memory(self):
        manager = MapStateTrackReassociator(policy())
        first = manager.assign(0, [
            TrackObservation(4, 0.0, 0.0, velocity_x=20.0, velocity_y=0.0,
                             appearance=(1.0, 0.0)),
            TrackObservation(5, 0.0, 10.0, appearance=(0.0, 1.0)),
        ])[0]
        outlier = manager.assign(600_000_000, [
            TrackObservation(4, 25.0, 0.0, appearance=(1.0, 0.0)),
            TrackObservation(5, 0.1, 10.0, appearance=(0.0, 1.0)),
        ])[0]
        recovered = manager.assign(1_500_000_000, [
            TrackObservation(4, 2.0, 0.0, appearance=(1.0, 0.0)),
            TrackObservation(5, 0.2, 10.0, appearance=(0.0, 1.0)),
        ])[0]

        self.assertEqual(outlier.fusion_track_id, first.fusion_track_id)
        self.assertTrue(outlier.measurement_rejected)
        self.assertEqual(outlier.reason, "DIRECT_CAMERA_OUTLIER_IGNORED")
        self.assertEqual(recovered.fusion_track_id, first.fusion_track_id)
        self.assertFalse(recovered.measurement_rejected)
        self.assertEqual(recovered.reason, "CAMERA_ID_RECOVERED_BY_LAST_POSITION")
        self.assertEqual(recovered.memory_age_ms, 1500.0)

    def test_common_mode_position_jump_is_not_suppressed_as_one_outlier(self):
        manager = MapStateTrackReassociator(policy())
        first = manager.assign(0, [
            TrackObservation(4, 0.0, 0.0, appearance=(1.0, 0.0)),
            TrackObservation(5, 0.0, 10.0, appearance=(0.0, 1.0)),
        ])
        jumped = manager.assign(600_000_000, [
            TrackObservation(4, 25.0, 0.0, appearance=(1.0, 0.0)),
            TrackObservation(5, 25.0, 10.0, appearance=(0.0, 1.0)),
        ])
        self.assertTrue(all(item.is_new_track for item in jumped))
        self.assertTrue(all(not item.measurement_rejected for item in jumped))
        self.assertTrue({item.fusion_track_id for item in first}.isdisjoint(
            item.fusion_track_id for item in jumped
        ))

    def test_same_camera_id_with_different_appearance_is_not_forced_to_old_track(self):
        manager = MapStateTrackReassociator(policy())
        first = manager.assign(0, [TrackObservation(4, 0.0, 0.0,
                                                   appearance=(1.0, 0.0))])[0]
        reused = manager.assign(600_000_000, [TrackObservation(4, 25.0, 0.0,
                                                                appearance=(-1.0, 0.0))])[0]
        self.assertNotEqual(reused.fusion_track_id, first.fusion_track_id)
        self.assertFalse(reused.measurement_rejected)

    def test_lane_and_direction_gates_prevent_reassociation(self):
        manager = MapStateTrackReassociator(policy())
        first = manager.assign(
            0,
            [TrackObservation(1, 0.0, 0.0, lane_id="A", heading_rad=0.0)],
        )[0]

        different_lane = manager.assign(
            200_000_000,
            [TrackObservation(2, 0.2, 0.0, lane_id="B", heading_rad=0.0)],
        )[0]

        self.assertNotEqual(different_lane.fusion_track_id, first.fusion_track_id)

        direction_manager = MapStateTrackReassociator(policy())
        direction_first = direction_manager.assign(
            0,
            [TrackObservation(1, 0.0, 0.0, heading_rad=0.0)],
        )[0]
        opposite_direction = direction_manager.assign(
            200_000_000,
            [TrackObservation(2, 0.2, 0.0, heading_rad=3.14)],
        )[0]
        self.assertNotEqual(opposite_direction.fusion_track_id, direction_first.fusion_track_id)

    def test_appearance_gate_prevents_visually_different_match(self):
        manager = MapStateTrackReassociator(policy())
        first = manager.assign(
            0,
            [TrackObservation(1, 0.0, 0.0, appearance=(1.0, 0.0))],
        )[0]

        visually_different = manager.assign(
            200_000_000,
            [TrackObservation(2, 0.1, 0.0, appearance=(-1.0, 0.0))],
        )[0]

        self.assertNotEqual(visually_different.fusion_track_id, first.fusion_track_id)

    def test_same_vehicle_viewpoint_change_with_point_four_distance_is_recovered(self):
        manager = MapStateTrackReassociator(policy())
        first = manager.assign(
            0,
            [TrackObservation(1, 0.0, 0.0, appearance=(1.0, 0.0))],
        )[0]

        recovered = manager.assign(
            1_700_000_000,
            [TrackObservation(2, 0.1, 0.0, appearance=(0.6, 0.8))],
        )[0]

        self.assertEqual(recovered.fusion_track_id, first.fusion_track_id)
        self.assertAlmostEqual(recovered.appearance_distance, 0.4)

    def test_crossing_vehicles_are_assigned_one_to_one(self):
        manager = MapStateTrackReassociator(policy(ambiguity_margin=0.01))
        initial = manager.assign(
            0,
            [
                TrackObservation(1, -2.0, 0.0, velocity_x=2.0, velocity_y=0.0),
                TrackObservation(2, 2.0, 0.0, velocity_x=-2.0, velocity_y=0.0),
            ],
        )
        decisions = manager.assign(
            500_000_000,
            [
                TrackObservation(11, -1.0, 0.0, velocity_x=2.0, velocity_y=0.0),
                TrackObservation(22, 1.0, 0.0, velocity_x=-2.0, velocity_y=0.0),
            ],
        )

        self.assertEqual(decisions[0].fusion_track_id, initial[0].fusion_track_id)
        self.assertEqual(decisions[1].fusion_track_id, initial[1].fusion_track_id)
        self.assertEqual(len({decision.fusion_track_id for decision in decisions}), 2)

    def test_same_position_crossing_uses_appearance_without_id_swap(self):
        manager = MapStateTrackReassociator(policy())
        initial = manager.assign(
            0,
            [
                TrackObservation(1, -3.0, 0.0, 1.0, 0.0, appearance=(1.0, 0.0)),
                TrackObservation(2, 3.0, 0.0, -1.0, 0.0, appearance=(0.0, 1.0)),
            ],
        )

        recovered = manager.assign(
            3_000_000_000,
            [
                TrackObservation(22, 0.0, 0.0, -1.0, 0.0, appearance=(0.0, 1.0)),
                TrackObservation(11, 0.0, 0.0, 1.0, 0.0, appearance=(1.0, 0.0)),
            ],
        )

        self.assertEqual(recovered[0].fusion_track_id, initial[1].fusion_track_id)
        self.assertEqual(recovered[1].fusion_track_id, initial[0].fusion_track_id)
        self.assertEqual({item.memory_age_ms for item in recovered}, {3_000.0})
        self.assertEqual({item.appearance_distance for item in recovered}, {0.0})

    def test_identity_recovery_resets_kinematics_only_after_prediction_horizon(self):
        manager = MapStateTrackReassociator(policy())
        manager.assign(0, [TrackObservation(1, 0.0, 0.0)])
        short_gap = manager.assign(300_000_000, [TrackObservation(2, 0.0, 0.0)])[0]
        long_gap = manager.assign(800_000_000, [TrackObservation(3, 0.0, 0.0)])[0]

        self.assertFalse(requires_kinematic_reinitialization(short_gap, 0.4))
        self.assertTrue(requires_kinematic_reinitialization(long_gap, 0.4))

    def test_ambiguous_candidates_create_new_fusion_track(self):
        manager = MapStateTrackReassociator(policy(ambiguity_margin=0.2))
        initial = manager.assign(
            0,
            [TrackObservation(1, -0.1, 0.0), TrackObservation(2, 0.1, 0.0)],
        )

        ambiguous = manager.assign(100_000_000, [TrackObservation(3, 0.0, 0.0)])[0]

        self.assertNotIn(ambiguous.fusion_track_id, {item.fusion_track_id for item in initial})
        self.assertEqual(ambiguous.reason, "AMBIGUOUS_CANDIDATES_NEW_TRACK")

    def test_track_is_not_reassociated_after_three_second_timeout(self):
        manager = MapStateTrackReassociator(policy())
        first = manager.assign(0, [TrackObservation(1, 0.0, 0.0)])[0]

        late = manager.assign(3_001_000_000, [TrackObservation(2, 0.1, 0.0)])[0]

        self.assertNotEqual(late.fusion_track_id, first.fusion_track_id)

    def test_stable_fusion_id_preserves_external_feature_buffer(self):
        manager = MapStateTrackReassociator(policy())
        first = manager.assign(0, [TrackObservation(4, 0.0, 0.0)])[0]
        feature_buffers = {first.fusion_track_id: ["before-occlusion"]}

        recovered = manager.assign(500_000_000, [TrackObservation(44, 0.2, 0.0)])[0]
        feature_buffers[recovered.fusion_track_id].append("after-occlusion")

        self.assertEqual(feature_buffers[first.fusion_track_id], ["before-occlusion", "after-occlusion"])


if __name__ == "__main__":
    unittest.main()
