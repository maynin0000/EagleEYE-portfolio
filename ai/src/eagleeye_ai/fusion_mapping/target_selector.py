"""Select analysis targets from stabilized map-lane assignments."""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, pi

from .lane_assignment import LaneMatch


@dataclass(frozen=True, slots=True)
class TargetDecision:
    status: str
    reason: str


def select_target(
    vehicle_lane: LaneMatch,
    patrol_lane: LaneMatch,
    *,
    opposite_threshold_rad: float = 2 * pi / 3,
) -> TargetDecision:
    """Classify by lane direction; uncertain assignments remain pending."""

    if not 0 < opposite_threshold_rad <= pi:
        raise ValueError("opposite threshold must be in (0, pi]")
    if vehicle_lane.lane_id is None or patrol_lane.lane_id is None:
        return TargetDecision("PENDING", "LANE_UNCERTAIN")
    if vehicle_lane.confidence == "LOW" or patrol_lane.confidence == "LOW":
        return TargetDecision("PENDING", "LANE_LOW_CONFIDENCE")
    difference = abs((vehicle_lane.lane_heading_rad - patrol_lane.lane_heading_rad + pi) % (2 * pi) - pi)
    if cos(difference) <= cos(opposite_threshold_rad):
        return TargetDecision("EXCLUDED", "OPPOSITE_DIRECTION_LANE")
    return TargetDecision("TARGET", "SAME_DIRECTION_ROAD")
