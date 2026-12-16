from __future__ import annotations

import unittest

from eagleeye_ai.detection import TrackerConfig, UltralyticsVehicleTracker
from eagleeye_ai.detection.ultralytics_tracker import (
    _is_ego_hood_box,
    _without_ego_hood_boxes,
)


class FakeTensor:
    def __init__(self, value):
        self.value = value

    def cpu(self):
        return self

    def int(self):
        if isinstance(self.value, list):
            return FakeTensor([int(value) for value in self.value])
        return self

    def tolist(self):
        return self.value


class FakeBoxes:
    is_track = True
    xyxy = FakeTensor([[10.0, 20.0, 50.0, 80.0]])
    id = FakeTensor([12])
    cls = FakeTensor([2])
    conf = FakeTensor([0.875])

    def __len__(self):
        return 1


class FakeResult:
    boxes = FakeBoxes()
    names = {2: "car"}

    def plot(self):
        return "annotated"


class FakeModel:
    def __init__(self):
        self.kwargs = None

    def track(self, **kwargs):
        self.kwargs = kwargs
        return [FakeResult()]


class FakeBotTrack:
    track_id = 12
    smooth_feat = [0.6, 0.8]


class FakePredictor:
    trackers = [type("Tracker", (), {"tracked_stracks": [FakeBotTrack()]})()]


class FakeImage:
    shape = (720, 1280, 3)


class FakeFrontImage:
    shape = (480, 640, 3)


class SelectableBoxes:
    is_track = True

    def __init__(self, rows):
        self.rows = rows
        self.xyxy = FakeTensor([row[0] for row in rows])
        self.id = FakeTensor([row[1] for row in rows])
        self.cls = FakeTensor([row[2] for row in rows])
        self.conf = FakeTensor([row[3] for row in rows])

    def __len__(self):
        return len(self.rows)

    def __getitem__(self, indices):
        return SelectableBoxes([self.rows[index] for index in indices])


class HoodResult:
    names = {2: "car"}

    def __init__(self):
        self.boxes = SelectableBoxes([
            ([1.0, 328.0, 639.0, 479.0], 1, 2, 0.39),
            ([0.0, 240.0, 170.0, 359.0], 2, 2, 0.90),
            ([303.0, 242.0, 331.0, 263.0], 3, 2, 0.70),
        ])

    def plot(self):
        return f"annotated-{len(self.boxes)}"


class HoodModel:
    def track(self, **_kwargs):
        return [HoodResult()]


class UltralyticsVehicleTrackerTest(unittest.TestCase):
    def test_converts_model_result_to_public_detection_frame(self) -> None:
        model = FakeModel()
        tracker = UltralyticsVehicleTracker(
            model,
            TrackerConfig(tracker="tracker.yaml", device="cuda:0"),
        )

        output = tracker.track(FakeImage(), acquired_at_ns=10_500_000_000, frame_sequence=7)

        self.assertEqual(output.annotated_image, "annotated")
        self.assertEqual(output.frame.timestamp_ns, 10_500_000_000)
        self.assertEqual(output.frame.acquired_at_ns, output.frame.timestamp_ns)
        self.assertEqual((output.frame.image_width, output.frame.image_height), (1280, 720))
        self.assertEqual(len(output.frame.detections), 1)
        detection = output.frame.detections[0]
        self.assertEqual(detection.track_id, 12)
        self.assertEqual(detection.class_name, "car")
        self.assertEqual(detection.bbox.center, (30.0, 50.0))
        self.assertEqual(detection.bbox.size, (40.0, 60.0))
        self.assertEqual(model.kwargs["device"], "cuda:0")
        self.assertTrue(model.kwargs["persist"])
        self.assertEqual(model.kwargs["conf"], 0.15)

    def test_candidate_threshold_can_reproduce_previous_baseline(self) -> None:
        model = FakeModel()
        tracker = UltralyticsVehicleTracker(model, TrackerConfig(confidence=0.35))

        tracker.track(FakeImage(), acquired_at_ns=1, frame_sequence=0)

        self.assertEqual(model.kwargs["conf"], 0.35)

    def test_exports_active_botsort_appearance_embedding(self) -> None:
        model = FakeModel()
        model.predictor = FakePredictor()
        tracker = UltralyticsVehicleTracker(model, TrackerConfig())

        output = tracker.track(FakeImage(), acquired_at_ns=1, frame_sequence=0)

        self.assertEqual(output.frame.detections[0].appearance, (0.6, 0.8))

    def test_rejects_candidate_threshold_outside_probability_range(self) -> None:
        with self.assertRaises(ValueError):
            TrackerConfig(confidence=1.01)

    def test_returns_empty_frame_when_tracker_has_no_ids(self) -> None:
        model = FakeModel()
        model.track = lambda **_kwargs: [type("Result", (), {
            "boxes": None,
            "plot": lambda self: "annotated",
        })()]
        tracker = UltralyticsVehicleTracker(model, TrackerConfig())

        output = tracker.track(FakeImage(), acquired_at_ns=1, frame_sequence=0)

        self.assertEqual(output.frame.detections, ())

    def test_filters_ego_hood_without_hiding_nearby_edge_car(self) -> None:
        tracker = UltralyticsVehicleTracker(HoodModel(), TrackerConfig())

        output = tracker.track(FakeFrontImage(), acquired_at_ns=1, frame_sequence=0)

        self.assertEqual([detection.track_id for detection in output.frame.detections], [2, 3])
        self.assertEqual(output.annotated_image, "annotated-2")

    def test_filter_can_be_disabled_for_other_camera_views(self) -> None:
        tracker = UltralyticsVehicleTracker(
            HoodModel(), TrackerConfig(suppress_ego_hood=False)
        )

        output = tracker.track(FakeFrontImage(), acquired_at_ns=1, frame_sequence=0)

        self.assertEqual([detection.track_id for detection in output.frame.detections], [1, 2, 3])

    def test_filter_keeps_large_close_car_when_its_top_is_above_hood(self) -> None:
        self.assertFalse(_is_ego_hood_box([0, 200, 640, 480], 2, 640, 480))
        self.assertTrue(_is_ego_hood_box([1, 328, 639, 479], 2, 640, 480))
        self.assertTrue(_is_ego_hood_box([2, 492, 1277, 718], 2, 1280, 720))

    def test_filter_accepts_frame_containing_only_ego_hood(self) -> None:
        boxes = SelectableBoxes([([1.0, 328.0, 639.0, 479.0], 1, 2, 0.39)])

        self.assertEqual(len(_without_ego_hood_boxes(boxes, 640, 480)), 0)


if __name__ == "__main__":
    unittest.main()
