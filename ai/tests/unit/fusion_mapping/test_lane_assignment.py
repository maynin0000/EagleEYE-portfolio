import math
import unittest

from eagleeye_ai.fusion_mapping import (
    LaneAssignmentPolicy,
    LaneMatch,
    LaneSegment,
    assign_lane,
    segments_from_mgeo,
    select_target,
)


class LaneAssignmentTest(unittest.TestCase):
    def test_builds_segments_and_returns_signed_lateral_distance(self):
        segments = segments_from_mgeo([{"idx": "A", "points": [[0, 0, 0], [10, 0, 0]]}])
        match = assign_lane(5.0, 1.0, segments, heading_rad=0.0)
        self.assertEqual(match.lane_id, "A")
        self.assertAlmostEqual(match.distance_m, 1.0)
        self.assertAlmostEqual(match.signed_lateral_distance_m, 1.0)
        self.assertEqual(match.confidence, "HIGH")

    def test_heading_rejects_geometrically_close_opposite_link(self):
        segments = (
            LaneSegment("opposite", 10, 0, 0, 0),
            LaneSegment("same", 0, 1, 10, 1),
        )
        match = assign_lane(5.0, 0.1, segments, heading_rad=0.0)
        self.assertEqual(match.lane_id, "same")

    def test_previous_lane_bonus_prevents_boundary_oscillation(self):
        segments = (
            LaneSegment("previous", 0, 0, 10, 0),
            LaneSegment("nearer", 0, 0.4, 10, 0.4),
        )
        match = assign_lane(5.0, 0.3, segments, previous_lane_id="previous")
        self.assertEqual(match.lane_id, "previous")

    def test_out_of_map_position_is_pending(self):
        match = assign_lane(0.0, 10.0, (LaneSegment("A", 0, 0, 10, 0),))
        patrol = assign_lane(1.0, 0.0, (LaneSegment("A", 0, 0, 10, 0),))
        self.assertIsNone(match.lane_id)
        self.assertEqual(select_target(match, patrol).status, "PENDING")

    def test_excludes_only_confident_opposite_lane(self):
        patrol = LaneMatch("A", 0.1, 0.1, 0.0, 0.0, "HIGH", None)
        opposite = LaneMatch("B", 0.1, 0.1, math.pi, 0.0, "HIGH", None)
        same = LaneMatch("C", 0.1, 0.1, 0.1, 0.0, "HIGH", None)
        self.assertEqual(select_target(opposite, patrol).status, "EXCLUDED")
        self.assertEqual(select_target(same, patrol).status, "TARGET")

    def test_low_confidence_lane_is_pending(self):
        low = LaneMatch("B", 3.0, 3.0, math.pi, None, "LOW", "LOW_CONFIDENCE")
        patrol = LaneMatch("A", 0.1, 0.1, 0.0, 0.0, "HIGH", None)
        self.assertEqual(select_target(low, patrol).status, "PENDING")


if __name__ == "__main__":
    unittest.main()
