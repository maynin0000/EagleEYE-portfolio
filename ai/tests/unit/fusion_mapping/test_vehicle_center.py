import math
import unittest
from pathlib import Path

import numpy as np

from eagleeye_ai.fusion_mapping import (
    estimate_vehicle_center,
    infer_observation_direction,
    load_vehicle_center_calibrations,
)


AI_ROOT = Path(__file__).resolve().parents[3]
CONFIG_PATH = AI_ROOT / "configs" / "fusion_mapping" / "vehicle_center_calibration.json"


class VehicleCenterTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.calibrations = load_vehicle_center_calibrations(CONFIG_PATH)

    def test_moves_surface_point_away_from_sensor_along_ray(self):
        result = estimate_vehicle_center(
            (3.0, 4.0, 1.0),
            point_count=30,
            range_std_m=0.1,
            association_confidence=0.9,
            calibrations=self.calibrations,
            vehicle_profile="2021_Hyundai_G80",
            vehicle_heading_rad=math.atan2(4.0, 3.0),
        )

        expected = 0.8757568726590117
        self.assertAlmostEqual(result.center_x, 3.0 + expected * 0.6)
        self.assertAlmostEqual(result.center_y, 4.0 + expected * 0.8)
        self.assertAlmostEqual(result.center_z, 1.481 / 2)
        self.assertEqual(result.observation_direction, "REAR")
        self.assertEqual(result.reasons, ())

    def test_unknown_profile_and_direction_are_explicit(self):
        result = estimate_vehicle_center(
            (10.0, 0.0, 1.0),
            point_count=10,
            range_std_m=0.4,
            association_confidence=0.8,
            calibrations=self.calibrations,
        )

        self.assertEqual(
            result.reasons,
            ("VEHICLE_PROFILE_FALLBACK", "OBSERVATION_DIRECTION_UNKNOWN"),
        )
        self.assertLess(result.confidence, 0.8)
        covariance = np.array(result.covariance_xy).reshape(2, 2)
        self.assertTrue(np.allclose(covariance, covariance.T))
        self.assertTrue(np.all(np.linalg.eigvalsh(covariance) >= 0))

    def test_observation_direction_uses_vehicle_heading(self):
        self.assertEqual(infer_observation_direction(10.0, 0.0, 0.0), "REAR")
        self.assertEqual(infer_observation_direction(10.0, 0.0, math.pi), "FRONT")
        self.assertEqual(infer_observation_direction(10.0, 0.0, math.pi / 2), "SIDE")
        self.assertEqual(infer_observation_direction(10.0, 0.0, None), "UNKNOWN")


if __name__ == "__main__":
    unittest.main()
