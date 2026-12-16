"""Camera vehicle detection and visual tracking."""

from .frame_buffer import DetectionFrameBuffer, DetectionFrameMatch
from .types import BoundingBox, DetectionFrame, TrackedDetection
from .ultralytics_tracker import TrackerConfig, TrackerOutput, UltralyticsVehicleTracker

__all__ = [
    "BoundingBox",
    "DetectionFrameBuffer",
    "DetectionFrameMatch",
    "DetectionFrame",
    "TrackedDetection",
    "TrackerConfig",
    "TrackerOutput",
    "UltralyticsVehicleTracker",
]
