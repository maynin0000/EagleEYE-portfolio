"""Timestamp-indexed buffer for camera tracking results."""

from __future__ import annotations

from bisect import bisect_left
from collections import deque
from dataclasses import dataclass

from .types import DetectionFrame


@dataclass(frozen=True, slots=True)
class DetectionFrameMatch:
    frame: DetectionFrame | None
    delta_ns: int | None
    reason: str | None

    @property
    def valid(self) -> bool:
        return self.frame is not None


class DetectionFrameBuffer:
    """Keep monotonic tracking results and query the nearest valid frame."""

    def __init__(self, max_frames: int | None = 300) -> None:
        if max_frames is not None and max_frames <= 0:
            raise ValueError("max_frames must be positive or None")
        self._frames: deque[DetectionFrame] = deque(maxlen=max_frames)

    def append(self, frame: DetectionFrame) -> None:
        if self._frames and frame.timestamp_ns <= self._frames[-1].timestamp_ns:
            raise ValueError("detection frame timestamps must be strictly increasing")
        self._frames.append(frame)

    def nearest(self, timestamp_ns: int, *, max_delta_ns: int) -> DetectionFrameMatch:
        if timestamp_ns < 0:
            raise ValueError("timestamp_ns must be non-negative")
        if max_delta_ns < 0:
            raise ValueError("max_delta_ns must be non-negative")
        if not self._frames:
            return DetectionFrameMatch(None, None, "CAMERA_DETECTION_BUFFER_EMPTY")

        frames = tuple(self._frames)
        timestamps = tuple(frame.timestamp_ns for frame in frames)
        insertion = bisect_left(timestamps, timestamp_ns)
        candidate_indices = (insertion - 1, insertion)
        candidates = [frames[index] for index in candidate_indices if 0 <= index < len(frames)]
        nearest = min(
            candidates,
            key=lambda frame: (abs(frame.timestamp_ns - timestamp_ns), frame.timestamp_ns),
        )
        delta_ns = nearest.timestamp_ns - timestamp_ns
        if abs(delta_ns) > max_delta_ns:
            return DetectionFrameMatch(None, delta_ns, "CAMERA_DETECTION_TIMESTAMP_OUT_OF_RANGE")
        return DetectionFrameMatch(nearest, delta_ns, None)

    def __len__(self) -> int:
        return len(self._frames)
