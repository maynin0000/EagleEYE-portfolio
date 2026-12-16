import unittest
from pathlib import Path

import numpy as np

from eagleeye_ai.detection import BoundingBox, TrackedDetection
from eagleeye_ai.fusion_mapping import (
    LidarAssociationPolicy,
    ProjectedPointCloud,
    associate_lidar_to_tracks,
    load_vehicle_center_calibrations,
)


AI_ROOT = Path(__file__).resolve().parents[3]


def detection(track_id, bbox):
    return TrackedDetection(track_id, 2, "car", 0.9, BoundingBox(*bbox))


class LidarAssociationTest(unittest.TestCase):
    def test_selects_nearest_dense_cluster_and_returns_median_position(self):
        projected = ProjectedPointCloud(
            u=np.array([50, 51, 52, 53, 54, 50, 51, 52, 53, 54]),
            v=np.full(10, 50),
            depth=np.array([10, 10.1, 10.2, 10.1, 10, 30, 30.1, 30.2, 30.1, 30]),
            ego_xyz=np.array([[d, 0.0, 1.0] for d in [10, 10.1, 10.2, 10.1, 10, 30, 30.1, 30.2, 30.1, 30]]),
            source_indices=np.arange(10),
        )
        result = associate_lidar_to_tracks(
            projected,
            (detection(7, (40, 40, 60, 60)),),
            LidarAssociationPolicy(ambiguity_margin=0.0),
        )[0]
        self.assertTrue(result.lidar_matched)
        self.assertAlmostEqual(result.surface_relative_x, 10.1)
        self.assertIsNone(result.center_relative_x)
        self.assertEqual(result.center_reasons, ("CENTER_CALIBRATION_UNAVAILABLE",))
        self.assertEqual(result.point_count, 5)
        self.assertEqual(result.source_indices, (0, 1, 2, 3, 4))

    def test_rejects_near_vertical_structure_and_selects_vehicle_cluster(self):
        pole_x = np.full(8, 10.0)
        pole_y = np.linspace(-0.03, 0.03, 8)
        pole_z = np.linspace(0.3, 1.7, 8)
        vehicle_x = np.linspace(19.8, 20.3, 20)
        vehicle_y = np.linspace(-1.0, 1.0, 20)
        vehicle_z = np.tile(np.array([0.45, 0.75, 1.05, 1.35]), 5)
        projected = ProjectedPointCloud(
            u=np.concatenate((np.linspace(49, 51, 8), np.linspace(41, 59, 20))),
            v=np.concatenate((np.linspace(42, 58, 8), np.linspace(45, 58, 20))),
            depth=np.concatenate((pole_x, vehicle_x)),
            ego_xyz=np.column_stack((
                np.concatenate((pole_x, vehicle_x)),
                np.concatenate((pole_y, vehicle_y)),
                np.concatenate((pole_z, vehicle_z)),
            )),
            source_indices=np.arange(28),
        )

        result = associate_lidar_to_tracks(
            projected, (detection(7, (40, 40, 60, 60)),)
        )[0]

        self.assertTrue(result.lidar_matched)
        self.assertAlmostEqual(result.surface_relative_x, 20.05)
        self.assertEqual(result.point_count, 18)
        self.assertEqual(result.candidate_count, 2)
        self.assertGreater(result.bbox_width_fraction, 0.7)

    def test_reports_rejected_vertical_structure_without_zero_fill(self):
        projected = ProjectedPointCloud(
            u=np.linspace(49, 51, 8),
            v=np.linspace(42, 58, 8),
            depth=np.full(8, 10.0),
            ego_xyz=np.column_stack((
                np.full(8, 10.0),
                np.linspace(-0.03, 0.03, 8),
                np.linspace(0.3, 1.7, 8),
            )),
            source_indices=np.arange(8),
        )

        result = associate_lidar_to_tracks(
            projected, (detection(7, (40, 40, 60, 60)),)
        )[0]

        self.assertFalse(result.lidar_matched)
        self.assertEqual(result.reason, "LIDAR_VERTICAL_STRUCTURE_REJECTED")
        self.assertEqual(result.candidate_count, 1)
        self.assertIsNone(result.surface_relative_x)

    def test_rejects_cropped_pole_segment_with_small_bbox_footprint(self):
        projected = ProjectedPointCloud(
            u=np.linspace(49.0, 51.0, 20),
            v=np.linspace(48.0, 54.0, 20),
            depth=np.full(20, 8.0),
            ego_xyz=np.column_stack((
                np.full(20, 8.0),
                np.linspace(-0.07, 0.07, 20),
                np.linspace(0.5, 0.75, 20),
            )),
            source_indices=np.arange(20),
        )

        result = associate_lidar_to_tracks(
            projected, (detection(7, (40, 40, 60, 60)),)
        )[0]

        self.assertFalse(result.lidar_matched)
        self.assertEqual(result.reason, "LIDAR_VERTICAL_STRUCTURE_REJECTED")

    def test_rejects_two_equally_plausible_depth_clusters_as_ambiguous(self):
        first_x = np.linspace(10.0, 10.4, 10)
        second_x = np.linspace(20.0, 20.4, 10)
        y = np.linspace(-1.0, 1.0, 10)
        z = np.linspace(0.5, 1.2, 10)
        projected = ProjectedPointCloud(
            u=np.concatenate((np.linspace(42, 58, 10), np.linspace(42, 58, 10))),
            v=np.concatenate((np.linspace(45, 58, 10), np.linspace(45, 58, 10))),
            depth=np.concatenate((first_x, second_x)),
            ego_xyz=np.column_stack((
                np.concatenate((first_x, second_x)),
                np.concatenate((y, y)),
                np.concatenate((z, z)),
            )),
            source_indices=np.arange(20),
        )

        result = associate_lidar_to_tracks(
            projected,
            (detection(7, (40, 40, 60, 60)),),
            LidarAssociationPolicy(ambiguity_margin=0.08),
        )[0]

        self.assertFalse(result.lidar_matched)
        self.assertEqual(result.reason, "LIDAR_CLUSTER_AMBIGUOUS")
        self.assertEqual(result.candidate_count, 2)

    def test_prevents_same_points_from_being_assigned_to_two_tracks(self):
        projected = ProjectedPointCloud(
            u=np.array([50, 51, 52, 53, 54]),
            v=np.full(5, 50),
            depth=np.array([10, 10.1, 10.2, 10.1, 10]),
            ego_xyz=np.array([[d, 0.0, 1.0] for d in [10, 10.1, 10.2, 10.1, 10]]),
            source_indices=np.arange(5),
        )
        results = associate_lidar_to_tracks(
            projected,
            (detection(1, (40, 40, 60, 60)), detection(2, (40, 40, 60, 60))),
        )
        self.assertEqual(sum(item.lidar_matched for item in results), 1)
        missing = next(item for item in results if not item.lidar_matched)
        self.assertIsNone(missing.surface_relative_x)
        self.assertEqual(missing.reason, "LIDAR_CLUSTER_ALREADY_ASSIGNED")

    def test_reports_missing_cluster_without_zero_fill(self):
        projected = ProjectedPointCloud(
            u=np.array([], dtype=float),
            v=np.array([], dtype=float),
            depth=np.array([], dtype=float),
            ego_xyz=np.empty((0, 3)),
            source_indices=np.array([], dtype=int),
        )
        result = associate_lidar_to_tracks(projected, (detection(3, (0, 0, 10, 10)),))[0]
        self.assertFalse(result.lidar_matched)
        self.assertIsNone(result.surface_relative_x)
        self.assertIsNone(result.range_std_m)

    def test_keeps_surface_and_calibrated_center_in_separate_fields(self):
        projected = ProjectedPointCloud(
            u=np.array([50, 51, 52, 53, 54]),
            v=np.full(5, 50),
            depth=np.array([10, 10.1, 10.2, 10.1, 10]),
            ego_xyz=np.array([[d, 0.0, 1.0] for d in [10, 10.1, 10.2, 10.1, 10]]),
            source_indices=np.arange(5),
        )
        calibrations = load_vehicle_center_calibrations(
            AI_ROOT / "configs" / "fusion_mapping" / "vehicle_center_calibration.json"
        )

        result = associate_lidar_to_tracks(
            projected,
            (detection(7, (40, 40, 60, 60)),),
            center_calibrations=calibrations,
            vehicle_profile_by_track={7: "2021_Hyundai_G80"},
            vehicle_heading_rad_by_track={7: 0.0},
        )[0]

        self.assertAlmostEqual(result.surface_relative_x, 10.1)
        self.assertAlmostEqual(result.center_relative_x, 10.975756872659012)
        self.assertEqual(result.observation_direction, "REAR")
        self.assertEqual(result.center_reasons, ())
        self.assertEqual(result.center_calibration_version, "morai-center-v1.0.0")


if __name__ == "__main__":
    unittest.main()
