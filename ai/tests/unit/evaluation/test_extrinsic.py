import unittest

import numpy as np

from eagleeye_ai.evaluation import (
    AlignmentEvidenceGates,
    Correspondence,
    derive_intrinsic_candidates,
    evaluate_alignment_evidence,
    fit_axis,
    intrinsic_disagreement,
    residual,
    residuals,
    sensitivity,
    summarize_by_distance,
)
from eagleeye_ai.fusion_mapping import CameraCalibration, SensorPose, project_lidar_to_image

CAMERA_AT_ORIGIN = SensorPose(0.0, 0.0, 0.0)


def calibration(fx=320.0, fy=320.0):
    return CameraCalibration(width=640, height=480, fx=fx, fy=fy, cx=320.0, cy=240.0)


def camera_config(**overrides):
    config = {
        "cameraResWidth": 640,
        "cameraResHeight": 480,
        "focalLengthpixel": 320.0,
        "focalLengthmm": 16.0,
        "sensorSize": {"x": 36.0, "y": 24.0},
        "cameraFOV": 90.0,
    }
    config.update(overrides)
    return config


def block_at(forward_m, left_m, up_m=0.0, spread=0.3, count=25):
    """A small cloud of Ego FLU points around one location."""

    offsets = np.linspace(-spread, spread, count)
    return np.column_stack(
        [
            np.full(count, forward_m),
            left_m + offsets,
            np.full(count, up_m),
        ]
    )


def projected_bbox(points, calib, pose=CAMERA_AT_ORIGIN, pad=12.0):
    """Build the box a perfectly aligned camera would draw around the points."""

    shot = project_lidar_to_image(points, SensorPose(0.0, 0.0, 0.0), pose, calib, max_range_m=1e6)
    u_center = float(np.median(shot.u))
    v_center = float(np.median(shot.v))
    return (u_center - pad, v_center - pad, u_center + pad, v_center + pad)


def correspondence_at(forward_m, left_m, calib, timestamp_ns=100, track_id=1):
    points = block_at(forward_m, left_m)
    return Correspondence(timestamp_ns, track_id, projected_bbox(points, calib), points)


class IntrinsicCandidateTest(unittest.TestCase):
    def test_reports_each_declaration_separately(self):
        candidates = derive_intrinsic_candidates(camera_config())

        by_source = {item.source: item for item in candidates}
        self.assertAlmostEqual(by_source["focalLengthpixel"].fx, 320.0)
        self.assertAlmostEqual(by_source["cameraFOV"].fx, 320.0)
        self.assertAlmostEqual(by_source["sensorSize+focalLengthmm"].fx, 16.0 * 640 / 36)

    def test_vertical_focal_length_agrees_across_declarations(self):
        candidates = derive_intrinsic_candidates(camera_config())

        fy_values = {item.fy for item in candidates if item.fy is not None}

        self.assertEqual(len(fy_values), 1)

    def test_measures_the_horizontal_disagreement(self):
        spread = intrinsic_disagreement(derive_intrinsic_candidates(camera_config()))

        self.assertAlmostEqual(spread["fx_relative_spread"], 320 / (16.0 * 640 / 36) - 1)
        self.assertAlmostEqual(spread["fy_relative_spread"], 0.0)

    def test_rejects_impossible_field_of_view(self):
        with self.assertRaises(ValueError):
            derive_intrinsic_candidates(camera_config(cameraFOV=0.0))

    def test_rejects_non_positive_sensor_size(self):
        with self.assertRaises(ValueError):
            derive_intrinsic_candidates(camera_config(sensorSize={"x": 0.0, "y": 24.0}))


class CorrespondenceTest(unittest.TestCase):
    def test_rejects_an_empty_point_cloud(self):
        with self.assertRaises(ValueError):
            Correspondence(100, 1, (0.0, 0.0, 10.0, 10.0), np.zeros((0, 3)))

    def test_rejects_a_degenerate_box(self):
        with self.assertRaises(ValueError):
            Correspondence(100, 1, (10.0, 0.0, 10.0, 10.0), block_at(10.0, 0.0))


class ResidualTest(unittest.TestCase):
    def test_aligned_projection_leaves_no_residual(self):
        calib = calibration()
        item = correspondence_at(12.0, 0.0, calib)

        row = residual(item, CAMERA_AT_ORIGIN, calib)

        self.assertAlmostEqual(row.du, 0.0, places=6)
        self.assertAlmostEqual(row.dv, 0.0, places=6)
        self.assertEqual(row.inside_bbox_ratio, 1.0)

    def test_returns_none_when_nothing_projects_into_the_image(self):
        calib = calibration()
        behind = np.column_stack([np.full(25, -20.0), np.zeros(25), np.zeros(25)])
        item = Correspondence(100, 1, (0.0, 0.0, 20.0, 20.0), behind)

        self.assertIsNone(residual(item, CAMERA_AT_ORIGIN, calib))


class AxisFitTest(unittest.TestCase):
    def _spread_correspondences(self, calib):
        return [
            correspondence_at(12.0, left, calib, timestamp_ns=index)
            for index, left in enumerate((-6.0, -3.0, -1.0, 0.0, 1.0, 3.0, 6.0))
        ]

    def test_a_focal_length_error_appears_as_a_slope(self):
        truth = calibration()
        items = self._spread_correspondences(truth)

        rows = residuals(items, CAMERA_AT_ORIGIN, calibration(fx=288.0))
        fit = fit_axis(rows, "u", truth.cx)

        self.assertAlmostEqual(fit.slope, 288.0 / 320.0 - 1, places=6)
        self.assertAlmostEqual(fit.intercept, 0.0, places=6)
        self.assertAlmostEqual(288.0 / (1 + fit.slope), 320.0, places=4)
        self.assertAlmostEqual(fit.implied_focal_scale(), 320.0 / 288.0, places=6)

    def test_a_mounting_angle_error_appears_as_an_intercept(self):
        truth = calibration()
        items = self._spread_correspondences(truth)
        yawed = SensorPose(0.0, 0.0, 0.0, yaw=np.deg2rad(0.5))

        rows = residuals(items, yawed, truth)
        fit = fit_axis(rows, "u", truth.cx)

        self.assertGreater(abs(fit.intercept), 1.0)
        self.assertLess(abs(fit.slope), 0.05)

    def test_requires_more_than_one_image_position(self):
        calib = calibration()
        items = [correspondence_at(12.0, 0.0, calib, timestamp_ns=index) for index in range(3)]

        with self.assertRaises(ValueError):
            fit_axis(residuals(items, CAMERA_AT_ORIGIN, calib), "u", calib.cx)

    def test_requires_three_residuals(self):
        calib = calibration()
        items = self._spread_correspondences(calib)[:2]

        with self.assertRaises(ValueError):
            fit_axis(residuals(items, CAMERA_AT_ORIGIN, calib), "u", calib.cx)

    def test_rejects_an_unknown_axis(self):
        calib = calibration()
        rows = residuals(self._spread_correspondences(calib), CAMERA_AT_ORIGIN, calib)

        with self.assertRaises(ValueError):
            fit_axis(rows, "w", calib.cx)


class DistanceSummaryTest(unittest.TestCase):
    def test_keeps_empty_bands_visible(self):
        calib = calibration()
        items = [correspondence_at(8.0, 0.0, calib, timestamp_ns=index) for index in range(3)]
        rows = residuals(items, CAMERA_AT_ORIGIN, calib)

        summary = summarize_by_distance(rows, (0.0, 15.0, 30.0, float("inf")))

        self.assertEqual(len(summary), 3)
        self.assertEqual(summary[0]["count"], 3)
        self.assertEqual(summary[1]["count"], 0)
        self.assertNotIn("du_mean_px", summary[1])
        self.assertIsNone(summary[-1]["range_max_m"])

    def test_rejects_non_increasing_bins(self):
        with self.assertRaises(ValueError):
            summarize_by_distance((), (0.0, 10.0, 10.0))


class AlignmentEvidenceGateTest(unittest.TestCase):
    def gates(self):
        return AlignmentEvidenceGates(
            min_correspondence_count=3,
            min_populated_distance_bands=2,
            max_horizontal_abs_mean_px=3.0,
            max_horizontal_abs_p95_px=5.0,
            min_inside_bbox_ratio=0.8,
            min_overlay_frames=3,
            independent_sources=("manual_landmark", "calibration_target"),
        )

    def test_passes_independent_evidence_with_two_distance_bands_and_overlay(self):
        calib = calibration()
        items = [
            correspondence_at(10.0, -1.0, calib, timestamp_ns=1),
            correspondence_at(20.0, 0.0, calib, timestamp_ns=2),
            correspondence_at(35.0, 1.0, calib, timestamp_ns=3),
        ]
        rows = residuals(items, CAMERA_AT_ORIGIN, calib)
        bands = summarize_by_distance(rows)

        result = evaluate_alignment_evidence(
            rows,
            bands,
            correspondence_count=len(items),
            source_method="manual_landmark",
            overlay_frames=3,
            gates=self.gates(),
        )

        self.assertTrue(result["passed"])

    def test_rejects_association_selected_points_as_independent_evidence(self):
        calib = calibration()
        items = [
            correspondence_at(10.0, -1.0, calib, timestamp_ns=1),
            correspondence_at(20.0, 0.0, calib, timestamp_ns=2),
            correspondence_at(35.0, 1.0, calib, timestamp_ns=3),
        ]
        rows = residuals(items, CAMERA_AT_ORIGIN, calib)

        result = evaluate_alignment_evidence(
            rows,
            summarize_by_distance(rows),
            correspondence_count=len(items),
            source_method="association_selected",
            overlay_frames=3,
            gates=self.gates(),
        )

        self.assertFalse(result["passed"])
        failed = {gate["name"] for gate in result["gate_results"] if not gate["passed"]}
        self.assertEqual(failed, {"independent_source"})


class SensitivityTest(unittest.TestCase):
    def _items(self, calib):
        return [
            correspondence_at(12.0, left, calib, timestamp_ns=index)
            for index, left in enumerate((-3.0, 0.0, 3.0))
        ]

    def test_yaw_moves_the_horizontal_axis_and_pitch_the_vertical(self):
        calib = calibration()

        rows = {entry["axis"]: entry for entry in sensitivity(self._items(calib), CAMERA_AT_ORIGIN, calib)}

        self.assertGreater(abs(rows["yaw"]["du_shift_mean_px"]), 1.0)
        self.assertLess(abs(rows["yaw"]["dv_shift_mean_px"]), 0.5)
        self.assertGreater(abs(rows["pitch"]["dv_shift_mean_px"]), 1.0)
        self.assertLess(abs(rows["pitch"]["du_shift_mean_px"]), 0.5)

    def test_moving_along_the_optical_axis_barely_shifts_the_projection(self):
        calib = calibration()

        rows = {entry["axis"]: entry for entry in sensitivity(self._items(calib), CAMERA_AT_ORIGIN, calib)}

        self.assertLess(abs(rows["x"]["du_shift_mean_px"]), abs(rows["y"]["du_shift_mean_px"]))

    def test_rejects_non_positive_delta(self):
        calib = calibration()

        with self.assertRaises(ValueError):
            sensitivity(self._items(calib), CAMERA_AT_ORIGIN, calib, translation_delta_m=0.0)


if __name__ == "__main__":
    unittest.main()
