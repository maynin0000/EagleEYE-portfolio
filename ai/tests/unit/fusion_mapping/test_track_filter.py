import math
import unittest

from eagleeye_ai.fusion_mapping import (
    ConstantAccelerationTrackFilter,
    ConstantVelocityTrackFilter,
    EgoPose,
    relative_to_map,
)


class TrackFilterTest(unittest.TestCase):
    def test_relative_position_is_rotated_and_translated_to_map(self):
        ego = EgoPose(1, 100.0, 200.0, math.pi / 2)
        x, y = relative_to_map(10.0, 2.0, ego)
        self.assertAlmostEqual(x, 98.0)
        self.assertAlmostEqual(y, 210.0)

    def test_ego_motion_compensation_keeps_stationary_target_fixed(self):
        first = relative_to_map(10.0, 0.0, EgoPose(0, 0.0, 0.0, 0.0))
        second = relative_to_map(9.0, 0.0, EgoPose(1_000_000_000, 1.0, 0.0, 0.0))
        self.assertEqual(first, second)

    def test_filter_estimates_map_velocity_from_position_history(self):
        track = ConstantVelocityTrackFilter(3, measurement_position_std=0.1)
        state = None
        for step in range(11):
            state = track.update(step * 200_000_000, (2.0 * step * 0.2, -step * 0.2))
        self.assertEqual(state.tracking_status, "MEASURED")
        self.assertAlmostEqual(state.velocity_x, 2.0, delta=0.15)
        self.assertAlmostEqual(state.velocity_y, -1.0, delta=0.15)

    def test_first_measurement_does_not_publish_zero_velocity(self):
        state = ConstantVelocityTrackFilter(2).update(0, (10.0, 3.0))

        self.assertEqual(state.tracking_status, "INITIALIZING")
        self.assertIsNone(state.velocity_x)
        self.assertIsNone(state.velocity_y)
        self.assertFalse(state.velocity_valid)

    def test_second_measurement_initializes_velocity(self):
        track = ConstantVelocityTrackFilter(2)
        track.update(0, (10.0, 3.0))

        state = track.update(200_000_000, (12.0, 2.0))

        self.assertTrue(state.velocity_valid)
        self.assertAlmostEqual(state.velocity_x, 10.0)
        self.assertAlmostEqual(state.velocity_y, -5.0)
        self.assertEqual(state.filter_reason, "VELOCITY_INITIALIZED")

    def test_short_missing_measurement_is_predicted_then_becomes_lost(self):
        track = ConstantVelocityTrackFilter(4, max_prediction_gap_seconds=0.2)
        track.update(0, (1.0, 2.0))
        track.update(100_000_000, (1.1, 2.0))
        predicted = track.update(300_000_000, None)
        lost = track.update(500_000_000, None)
        self.assertEqual(predicted.tracking_status, "PREDICTED")
        self.assertIsNotNone(predicted.position_x)
        self.assertEqual(lost.tracking_status, "LOST")
        self.assertIsNone(lost.position_x)

    def test_innovation_gate_rejects_position_spike(self):
        track = ConstantVelocityTrackFilter(
            6,
            measurement_position_std=0.1,
            innovation_gate_threshold=9.21,
        )
        track.update(0, (0.0, 0.0))
        track.update(100_000_000, (0.1, 0.0))

        state = track.update(200_000_000, (100.0, 100.0))

        self.assertFalse(state.measurement_accepted)
        self.assertEqual(state.tracking_status, "PREDICTED")
        self.assertEqual(state.filter_reason, "INNOVATION_REJECTED")
        self.assertGreater(state.innovation_mahalanobis_sq, 9.21)

    def test_constant_acceleration_tracks_quadratic_motion(self):
        track = ConstantAccelerationTrackFilter(7, measurement_position_std=0.05)
        state = None
        for step in range(12):
            time_seconds = step * 0.2
            state = track.update(
                round(time_seconds * 1_000_000_000),
                (0.5 * 2.0 * time_seconds**2, 0.0),
            )
        self.assertTrue(state.velocity_valid)
        self.assertAlmostEqual(state.acceleration_x, 2.0, delta=0.7)

    def test_rejects_non_increasing_track_timestamp(self):
        track = ConstantVelocityTrackFilter(5)
        track.update(100, (0.0, 0.0))
        with self.assertRaisesRegex(ValueError, "strictly increasing"):
            track.update(100, (0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
