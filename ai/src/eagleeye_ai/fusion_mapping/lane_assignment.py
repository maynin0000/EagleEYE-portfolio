"""MGeo lane assignment with heading and previous-lane stabilization."""

from __future__ import annotations

from dataclasses import dataclass
from math import atan2, cos, hypot, isfinite, pi
from typing import Iterable, Mapping, Sequence


def _wrap(angle: float) -> float:
    return (angle + pi) % (2 * pi) - pi


@dataclass(frozen=True, slots=True)
class LaneSegment:
    link_id: str
    start_x: float
    start_y: float
    end_x: float
    end_y: float

    @property
    def length(self) -> float:
        return hypot(self.end_x - self.start_x, self.end_y - self.start_y)

    @property
    def heading_rad(self) -> float:
        return atan2(self.end_y - self.start_y, self.end_x - self.start_x)


@dataclass(frozen=True, slots=True)
class LaneAssignmentPolicy:
    max_distance_m: float = 4.0
    max_heading_difference_rad: float = 1.2
    heading_weight_m: float = 1.0
    previous_lane_bonus_m: float = 0.5

    def __post_init__(self) -> None:
        if self.max_distance_m <= 0 or self.heading_weight_m < 0 or self.previous_lane_bonus_m < 0:
            raise ValueError("lane assignment thresholds must be non-negative")
        if not 0 < self.max_heading_difference_rad <= pi:
            raise ValueError("heading difference threshold must be in (0, pi]")


@dataclass(frozen=True, slots=True)
class LaneMatch:
    lane_id: str | None
    distance_m: float | None
    signed_lateral_distance_m: float | None
    lane_heading_rad: float | None
    heading_difference_rad: float | None
    confidence: str
    reason: str | None


def segments_from_mgeo(links: Iterable[Mapping[str, object]]) -> tuple[LaneSegment, ...]:
    segments: list[LaneSegment] = []
    for link in links:
        link_id = str(link["idx"])
        points = link.get("points", [])
        if not isinstance(points, Sequence):
            continue
        for start, end in zip(points, points[1:]):
            if not isinstance(start, Sequence) or not isinstance(end, Sequence):
                continue
            segment = LaneSegment(link_id, float(start[0]), float(start[1]), float(end[0]), float(end[1]))
            if segment.length > 0:
                segments.append(segment)
    return tuple(segments)


def _project(segment: LaneSegment, x: float, y: float) -> tuple[float, float]:
    dx = segment.end_x - segment.start_x
    dy = segment.end_y - segment.start_y
    length_squared = dx * dx + dy * dy
    ratio = max(0.0, min(1.0, ((x - segment.start_x) * dx + (y - segment.start_y) * dy) / length_squared))
    projected_x = segment.start_x + ratio * dx
    projected_y = segment.start_y + ratio * dy
    offset_x, offset_y = x - projected_x, y - projected_y
    distance = hypot(offset_x, offset_y)
    signed_lateral = (-dy * offset_x + dx * offset_y) / segment.length
    return distance, signed_lateral


def assign_lane(
    position_x: float,
    position_y: float,
    segments: Iterable[LaneSegment],
    *,
    heading_rad: float | None = None,
    previous_lane_id: str | None = None,
    policy: LaneAssignmentPolicy | None = None,
) -> LaneMatch:
    active = policy or LaneAssignmentPolicy()
    if not isfinite(position_x) or not isfinite(position_y):
        raise ValueError("vehicle position must be finite")
    candidates = []
    for segment in segments:
        distance, signed_lateral = _project(segment, position_x, position_y)
        heading_difference = abs(_wrap(heading_rad - segment.heading_rad)) if heading_rad is not None else None
        if heading_difference is not None and heading_difference > active.max_heading_difference_rad:
            continue
        score = distance + active.heading_weight_m * (heading_difference or 0.0)
        if segment.link_id == previous_lane_id:
            score -= active.previous_lane_bonus_m
        candidates.append((score, distance, segment.link_id, segment, signed_lateral, heading_difference))
    if not candidates:
        return LaneMatch(None, None, None, None, None, "LOW", "LANE_NOT_FOUND")
    _, distance, _, segment, signed_lateral, heading_difference = min(candidates, key=lambda item: (item[0], item[1], item[2]))
    if distance > active.max_distance_m:
        return LaneMatch(None, distance, None, None, heading_difference, "LOW", "LANE_OUT_OF_RANGE")
    confidence = "HIGH" if distance <= active.max_distance_m / 2 else "LOW"
    return LaneMatch(segment.link_id, distance, signed_lateral, segment.heading_rad, heading_difference, confidence, None if confidence == "HIGH" else "LOW_CONFIDENCE")
