import unittest
import math

from eagleeye_ai.evaluation import (
    apply_radial_offset,
    correct_surface_yaw,
    decompose_alignment_residual,
    fit_constant_radial_offset,
    fit_rig_alignment,
)


class AlignmentDiagnosticsTest(unittest.TestCase):
    def test_decomposes_radial_and_tangential_error(self):
        residual = decompose_alignment_residual(
            (10.0, 0.0),
            (11.0, 0.5),
            (12.0, 0.0),
        )

        self.assertAlmostEqual(residual.surface_radial_error_m, -2.0)
        self.assertAlmostEqual(residual.center_radial_error_m, -1.0)
        self.assertAlmostEqual(residual.center_tangential_error_m, 0.5)
        self.assertAlmostEqual(residual.required_radial_offset_m, 2.0)
        self.assertAlmostEqual(residual.applied_radial_offset_m, 1.0)

    def test_fits_and_applies_constant_radial_offset(self):
        offset = fit_constant_radial_offset(
            [((10.0, 0.0), (12.0, 0.0)), ((0.0, 10.0), (0.0, 14.0))]
        )

        self.assertAlmostEqual(offset, 3.0)
        self.assertEqual(apply_radial_offset((10.0, 0.0), offset), (13.0, 0.0))

    def test_rejects_zero_length_surface_ray(self):
        with self.assertRaises(ValueError):
            decompose_alignment_residual((0.0, 0.0), (1.0, 0.0), (2.0, 0.0))

    def test_fits_known_rig_yaw_and_radial_offset(self):
        origin = (0.8, 0.0)
        yaw = math.radians(-1.25)
        offset = 0.72
        surfaces = ((10.0, 0.2), (20.0, -1.0), (30.0, 2.0), (15.0, 3.0))
        pairs = []
        for surface in surfaces:
            corrected = correct_surface_yaw(surface, origin, yaw)
            pairs.append((surface, apply_radial_offset(corrected, offset)))

        fitted = fit_rig_alignment(
            pairs,
            sensor_origin_xy=origin,
            yaw_min_rad=math.radians(-2),
            yaw_max_rad=0.0,
            yaw_step_rad=math.radians(0.01),
        )

        self.assertAlmostEqual(math.degrees(fitted.yaw_correction_rad), -1.25, places=2)
        self.assertAlmostEqual(fitted.radial_offset_m, offset, places=3)
        self.assertLess(fitted.rmse_m, 1e-6)


if __name__ == "__main__":
    unittest.main()
