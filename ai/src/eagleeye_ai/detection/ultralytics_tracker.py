"""Ultralytics adapter that exposes stable EagleEye detection output types."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np

from .types import BoundingBox, DetectionFrame, TrackedDetection


@dataclass(frozen=True, slots=True)
class TrackerConfig:
    model: str = "yolo11s.pt"
    tracker: str | Path = "botsort.yaml"
    # Candidate threshold passed to YOLO NMS.  Track creation is controlled
    # separately by new_track_thresh in the BoT-SORT configuration.
    confidence: float = 0.15
    image_size: int = 640
    device: str | None = None
    class_ids: tuple[int, ...] = (2,)
    # Enabled for the MORAI front camera (camera-4); turn off for other views.
    suppress_ego_hood: bool = True

    def __post_init__(self) -> None:
        if not 0 <= self.confidence <= 1:
            raise ValueError("confidence must be in the [0, 1] range")
        if self.image_size <= 0:
            raise ValueError("image_size must be positive")
        if not self.class_ids:
            raise ValueError("at least one class ID is required")


@dataclass(frozen=True, slots=True)
class TrackerOutput:
    frame: DetectionFrame
    annotated_image: Any


class UltralyticsVehicleTracker:
    """Stateful visual tracker. Track IDs are valid only for this instance."""

    def __init__(self, model: Any, config: TrackerConfig) -> None:
        self._model = model
        self.config = config

    @classmethod
    def load(cls, config: TrackerConfig) -> "UltralyticsVehicleTracker":
        try:
            from ultralytics import YOLO
        except ImportError as exc:  # pragma: no cover - depends on optional runtime package
            raise RuntimeError("ultralytics is required for vehicle tracking") from exc
        return cls(YOLO(config.model), config)

    def track(
        self,
        image: Any,
        *,
        acquired_at_ns: int,
        frame_sequence: int,
    ) -> TrackerOutput:
        kwargs: dict[str, Any] = {
            "source": image,
            "persist": True,
            "tracker": str(self.config.tracker),
            "conf": self.config.confidence,
            "imgsz": self.config.image_size,
            "classes": list(self.config.class_ids),
            "verbose": False,
        }
        if self.config.device:
            kwargs["device"] = self.config.device

        result = self._model.track(**kwargs)[0]
        height, width = image.shape[:2]
        if self.config.suppress_ego_hood and result.boxes is not None:
            result.boxes = _without_ego_hood_boxes(result.boxes, width, height)
        detections = _tracked_detections(
            result,
            appearance_by_track_id=_appearance_by_track_id(self._model),
        )
        return TrackerOutput(
            frame=DetectionFrame(
                timestamp_ns=acquired_at_ns,
                frame_sequence=frame_sequence,
                image_width=int(width),
                image_height=int(height),
                detections=detections,
            ),
            annotated_image=result.plot(),
        )


def _without_ego_hood_boxes(boxes: Any, image_width: int, image_height: int) -> Any:
    """Discard only the near-full-width car box over the fixed front-camera hood.

    Keep the original score threshold and nearby cars, including cars clipped by
    either image edge.  This output filter runs after BoT-SORT and before public
    detections and the annotated preview are produced.
    """
    coordinates = boxes.xyxy.cpu().tolist()
    classes = boxes.cls.int().cpu().tolist()
    keep = [
        index
        for index, (xyxy, class_id) in enumerate(zip(coordinates, classes, strict=True))
        if not _is_ego_hood_box(xyxy, class_id, image_width, image_height)
    ]
    return boxes if len(keep) == len(coordinates) else boxes[keep]


def _is_ego_hood_box(
    xyxy: list[float], class_id: int, image_width: int, image_height: int
) -> bool:
    x1, y1, x2, y2 = xyxy
    return (
        class_id == 2  # COCO car; the MORAI ego hood is misclassified as car.
        and x1 <= image_width * 0.05
        and x2 >= image_width * 0.95
        and y1 >= image_height * 0.65
        and y2 >= image_height * 0.95
    )


def _tracked_detections(
    result: Any,
    *,
    appearance_by_track_id: dict[int, tuple[float, ...]] | None = None,
) -> tuple[TrackedDetection, ...]:
    boxes = result.boxes
    if boxes is None or not boxes.is_track or boxes.id is None:
        return ()

    xyxy_rows = boxes.xyxy.cpu().tolist()
    track_ids = boxes.id.int().cpu().tolist()
    class_ids = boxes.cls.int().cpu().tolist()
    confidences = boxes.conf.cpu().tolist()

    appearance_by_track_id = appearance_by_track_id or {}
    detections: list[TrackedDetection] = []
    for xyxy, track_id, class_id, confidence in zip(
        xyxy_rows, track_ids, class_ids, confidences, strict=True
    ):
        detections.append(
            TrackedDetection(
                track_id=int(track_id),
                class_id=int(class_id),
                class_name=str(result.names[int(class_id)]),
                confidence=float(confidence),
                bbox=BoundingBox(*(float(value) for value in xyxy)),
                appearance=appearance_by_track_id.get(int(track_id)),
            )
        )
    return tuple(detections)


def _appearance_by_track_id(model: Any) -> dict[int, tuple[float, ...]]:
    """Expose the smoothed BoT-SORT ReID feature when the installed API provides it.

    Ultralytics does not include appearance vectors in ``Results.boxes``.  The
    active BoT-SORT instance keeps the same normalized vector on each tracked
    ``BOTrack``.  Access stays optional so a version without this internal
    field continues to produce valid detections without appearance evidence.
    """

    predictor = getattr(model, "predictor", None)
    trackers = getattr(predictor, "trackers", ()) if predictor is not None else ()
    if not trackers:
        return {}
    tracked = getattr(trackers[0], "tracked_stracks", ())
    result: dict[int, tuple[float, ...]] = {}
    for item in tracked:
        feature = getattr(item, "smooth_feat", None)
        if feature is None:
            feature = getattr(item, "curr_feat", None)
        if feature is None:
            continue
        vector = np.asarray(feature, dtype=np.float64).reshape(-1)
        if vector.size == 0 or not np.isfinite(vector).all() or np.linalg.norm(vector) <= 0:
            continue
        result[int(item.track_id)] = tuple(float(value) for value in vector)
    return result
