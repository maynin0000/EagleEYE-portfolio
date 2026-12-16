import unittest

from eagleeye_ai.fusion_mapping import (
    TimestampedSample,
    TimeSyncPolicy,
    synchronize_to_lidar,
    synchronize_causally_to_lidar,
    causal_latest,
    audit_timestamp_sequence,
    CausalSampleBuffer,
    TimestampedRuntimeSample,
)


class TimeSyncTest(unittest.TestCase):
    def test_selects_nearest_samples_and_prefers_earlier_on_tie(self):
        frames = synchronize_to_lidar(
            lidar_samples=[TimestampedSample(1_000_000_000, "lidar")],
            camera_samples=[
                TimestampedSample(950_000_000, "earlier"),
                TimestampedSample(1_050_000_000, "later"),
            ],
            gps_samples=[TimestampedSample(990_000_000, "gps")],
            imu_samples=[TimestampedSample(1_010_000_000, "imu")],
        )

        frame = frames[0]
        self.assertTrue(frame.valid)
        self.assertEqual(frame.camera.value, "earlier")
        self.assertEqual(frame.camera_delta_ns, -50_000_000)
        self.assertEqual(frame.gps_delta_ns, -10_000_000)
        self.assertEqual(frame.imu_delta_ns, 10_000_000)

    def test_marks_out_of_range_and_missing_samples_without_zero_fill(self):
        frames = synchronize_to_lidar(
            lidar_samples=[TimestampedSample(1_000_000_000, "lidar")],
            camera_samples=[TimestampedSample(1_100_000_001, "camera")],
            gps_samples=[],
            imu_samples=[TimestampedSample(900_000_000, "imu")],
        )

        frame = frames[0]
        self.assertFalse(frame.valid)
        self.assertIsNone(frame.camera)
        self.assertIsNone(frame.gps)
        self.assertEqual(frame.imu.value, "imu")
        self.assertEqual(frame.camera_delta_ns, 100_000_001)
        self.assertIsNone(frame.gps_delta_ns)
        self.assertEqual(
            frame.reasons,
            ("CAMERA_TIMESTAMP_OUT_OF_RANGE", "GPS_TIMESTAMP_OUT_OF_RANGE"),
        )

    def test_policy_boundary_is_inclusive(self):
        policy = TimeSyncPolicy(camera_max_delta_ns=10, gps_max_delta_ns=20, imu_max_delta_ns=10)
        frame = synchronize_to_lidar(
            [TimestampedSample(100, "lidar")],
            [TimestampedSample(110, "camera")],
            [TimestampedSample(80, "gps")],
            [TimestampedSample(90, "imu")],
            policy,
        )[0]

        self.assertTrue(frame.valid)

    def test_rejects_non_monotonic_input(self):
        with self.assertRaisesRegex(ValueError, "Camera timestamps"):
            synchronize_to_lidar(
                [TimestampedSample(100, "lidar")],
                [TimestampedSample(100, "a"), TimestampedSample(100, "b")],
                [],
                [],
            )

    def test_causal_selection_excludes_future_and_late_camera(self):
        lidar = TimestampedSample(1_000, "lidar", 1_030)
        frames = synchronize_causally_to_lidar(
            [lidar],
            [TimestampedSample(970, "arrived", 1_010),
             TimestampedSample(990, "too-late", 1_040),
             TimestampedSample(1_020, "future", 1_025)],
            [TimestampedSample(1_020, "gps", 1_020, "host_receive")],
            [TimestampedSample(1_025, "imu", 1_025, "host_receive")],
        )
        self.assertTrue(frames[0].valid)
        self.assertEqual(frames[0].camera.value, "arrived")
        self.assertEqual(frames[0].camera_delta_ns, -30)
        self.assertEqual(frames[0].gps.value, "gps")

    def test_host_receive_samples_are_not_relabelled_as_acquisition(self):
        frame = synchronize_causally_to_lidar(
            [TimestampedSample(1_000, "lidar", 1_030)],
            [TimestampedSample(990, "camera", 1_000)],
            [TimestampedSample(1_020, "gps", 1_020, "host_receive"),
             TimestampedSample(1_020, "later duplicate", 1_025, "host_receive")],
            [TimestampedSample(1_080, "future imu", 1_080, "host_receive")],
        )[0]
        self.assertEqual(frame.gps.value, "later duplicate")
        self.assertEqual(frame.gps.timestamp_basis, "host_receive")
        self.assertIsNone(frame.imu)
        self.assertIn("IMU_UNAVAILABLE_OR_STALE", frame.reasons)

    def test_causal_lookup_rejects_unknown_receive_time_or_mixed_clocks(self):
        with self.assertRaisesRegex(ValueError, "receive timestamp"):
            causal_latest([TimestampedSample(100, "missing")], 100, 100, 10,
                          timestamp_basis="sensor_acquisition")
        with self.assertRaisesRegex(ValueError, "basis differs"):
            causal_latest([TimestampedSample(100, "wrong", 100, "host_receive")], 100, 100, 10,
                          timestamp_basis="sensor_acquisition")

    def test_clock_audit_preserves_duplicates_reversal_and_jump(self):
        samples = [
            TimestampedSample(100, "a", 100),
            TimestampedSample(100, "duplicate", 100),
            TimestampedSample(90, "reversed", 110),
            TimestampedSample(300, "jump", 90),
        ]
        self.assertEqual(audit_timestamp_sequence(samples, jump_threshold_ns=100), {
            "sample_count": 4,
            "alignment_duplicate_count": 1,
            "alignment_reversal_count": 1,
            "alignment_jump_count": 1,
            "receive_duplicate_count": 1,
            "receive_reversal_count": 1,
            "receive_jump_count": 0,
            "missing_receive_count": 0,
        })
        self.assertEqual([sample.timestamp_ns for sample in samples], [100, 100, 90, 300])

    def test_offline_and_runtime_select_same_arrived_sample(self):
        recorded = [
            TimestampedSample(900, "first", 910),
            TimestampedSample(980, "late", 1_050),
            TimestampedSample(1_020, "future", 990),
        ]
        runtime = CausalSampleBuffer[str](3)
        for sample in recorded:
            runtime.append(TimestampedRuntimeSample(
                sample.timestamp_ns, sample.received_at_ns, sample.value,
            ))
        offline, _ = causal_latest(
            recorded, 1_000, 1_030, 100, timestamp_basis="sensor_acquisition",
        )
        online = runtime.latest_at_or_before(
            1_000, max_age_ns=100, available_by_ns=1_030,
        )
        self.assertEqual(offline.value, online.value)


if __name__ == "__main__":
    unittest.main()
