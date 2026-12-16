from __future__ import annotations

import struct
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np


TOOLS_DIR = Path(__file__).resolve().parents[2] / "tools"
sys.path.insert(0, str(TOOLS_DIR / "morai-fusion-tester"))

from morai_fusion_tool import (  # noqa: E402
    associate_bbox_with_lidar,
    split_depth_clusters,
)
from morai_fusion_tool import (  # noqa: E402
    ProjectedPointCloud,
    decode_vlp16_packet,
)
import morai_fusion_tool as MODULE  # noqa: E402


class Vlp16DecodeTests(unittest.TestCase):
    def test_decodes_legacy_packet_distance_and_vertical_angle(self) -> None:
        packet = bytearray(1206)
        for block_index in range(12):
            offset = block_index * 100
            packet[offset : offset + 2] = b"\xff\xee"
            struct.pack_into("<H", packet, offset + 2, block_index * 20)
            for point_index in range(32):
                point_offset = offset + 4 + point_index * 3
                struct.pack_into("<H", packet, point_offset, 5000)
                packet[point_offset + 2] = 100

        points = decode_vlp16_packet(bytes(packet))

        self.assertIsNotNone(points)
        assert points is not None
        self.assertEqual(points.shape, (384, 4))
        self.assertAlmostEqual(float(np.linalg.norm(points[0, :3])), 10.0, places=4)
        self.assertAlmostEqual(float(points[0, 2]), -2.5882, places=3)


class AssociationTests(unittest.TestCase):
    def test_split_depth_clusters_preserves_original_indices(self) -> None:
        ranges = np.array([20.0, 10.1, 20.2, 10.0, 10.2, 20.1])

        clusters = split_depth_clusters(ranges, depth_gap=1.5, min_cluster_points=3)

        self.assertEqual(len(clusters), 2)
        self.assertEqual(set(clusters[0].tolist()), {1, 3, 4})
        self.assertEqual(set(clusters[1].tolist()), {0, 2, 5})

    def test_association_selects_nearest_dense_cluster(self) -> None:
        near_x = np.linspace(9.8, 10.2, 6)
        far_x = np.linspace(24.8, 25.2, 6)
        x = np.concatenate((near_x, far_x))
        vehicle_xyz = np.column_stack((x, np.zeros(12), np.ones(12)))
        projected = ProjectedPointCloud(
            u=np.full(12, 50, dtype=np.int32),
            v=np.full(12, 50, dtype=np.int32),
            ranges=np.linalg.norm(vehicle_xyz, axis=1),
            lidar_xyz=vehicle_xyz.copy(),
            vehicle_xyz=vehicle_xyz,
            reflectivity=np.full(12, 100, dtype=np.float32),
        )

        association = associate_bbox_with_lidar(
            projected,
            (0.0, 0.0, 100.0, 100.0),
            bbox_inset=0.05,
            min_object_height=0.2,
            max_object_height=3.5,
            depth_gap=1.5,
            min_cluster_points=5,
        )

        self.assertIsNotNone(association)
        assert association is not None
        self.assertAlmostEqual(association.x_rel, 10.0, places=2)
        self.assertEqual(association.point_count, 6)

    def test_ground_points_are_rejected(self) -> None:
        vehicle_xyz = np.column_stack((np.full(10, 10.0), np.zeros(10), np.zeros(10)))
        projected = ProjectedPointCloud(
            u=np.full(10, 50, dtype=np.int32),
            v=np.full(10, 50, dtype=np.int32),
            ranges=np.linalg.norm(vehicle_xyz, axis=1),
            lidar_xyz=vehicle_xyz.copy(),
            vehicle_xyz=vehicle_xyz,
            reflectivity=np.full(10, 100, dtype=np.float32),
        )

        association = associate_bbox_with_lidar(
            projected,
            (0.0, 0.0, 100.0, 100.0),
            bbox_inset=0.05,
            min_object_height=0.2,
            max_object_height=3.5,
            depth_gap=1.5,
            min_cluster_points=5,
        )

        self.assertIsNone(association)


class DefaultPathTest(unittest.TestCase):
    def test_tracker_path_is_independent_of_current_directory(self) -> None:
        with patch.object(
            sys,
            "argv",
            ["morai_fusion_tool.py", "recording-session"],
        ):
            args = MODULE.parse_fusion_args()

        expected = (
            Path(MODULE.__file__).resolve().parents[1]
            / "ai"
            / "configs"
            / "botsort_vehicle_reid.yaml"
        )
        self.assertEqual(Path(args.tracker), expected)
        self.assertTrue(Path(args.tracker).is_absolute())


if __name__ == "__main__":
    unittest.main()
