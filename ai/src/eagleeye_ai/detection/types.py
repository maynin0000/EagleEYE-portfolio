"""Public output types for camera vehicle detection and visual tracking."""

from __future__ import annotations

from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True, slots=True)
class BoundingBox:
    """Pixel coordinates in ``(x1, y1, x2, y2)`` order."""

    x1: float
    y1: float
    x2: float
    y2: float

    def __post_init__(self) -> None:
        coordinates = (self.x1, self.y1, self.x2, self.y2)
        if not all(isfinite(value) for value in coordinates):
            raise ValueError("bounding-box coordinates must be finite")
        if self.x2 < self.x1 or self.y2 < self.y1:
            raise ValueError("bounding-box maximum must not be smaller than minimum")

    @property
    def center(self) -> tuple[float, float]:
        return ((self.x1 + self.x2) / 2, (self.y1 + self.y2) / 2)

    @property
    def size(self) -> tuple[float, float]:
        return (self.x2 - self.x1, self.y2 - self.y1)


@dataclass(frozen=True, slots=True)
class TrackedDetection:
    """One measured visual track; ``track_id`` is camera-session local."""

    track_id: int
    class_id: int
    class_name: str
    confidence: float
    bbox: BoundingBox
    appearance: tuple[float, ...] | None = None

    def __post_init__(self) -> None:
        if self.track_id < 0:
            raise ValueError("track_id must be non-negative")
        if not 0 <= self.confidence <= 1:
            raise ValueError("confidence must be in the [0, 1] range")
        if self.appearance is not None:
            if not self.appearance or not all(isfinite(value) for value in self.appearance):
                raise ValueError("appearance embedding must be non-empty and finite")


@dataclass(frozen=True, slots=True)
class DetectionFrame:
    """Tracked detections produced from one acquired camera frame."""

    timestamp_ns: int
    frame_sequence: int
    image_width: int
    image_height: int
    detections: tuple[TrackedDetection, ...]

    def __post_init__(self) -> None:
        if self.timestamp_ns < 0:
            raise ValueError("timestamp_ns must be non-negative")
        if self.frame_sequence < 0:
            raise ValueError("frame_sequence must be non-negative")
        if self.image_width <= 0 or self.image_height <= 0:
            raise ValueError("image dimensions must be positive")

    @property
    def acquired_at_ns(self) -> int:
        """Explicit acquisition-time alias used by internal timestamp policies."""
        return self.timestamp_ns
