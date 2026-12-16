import math
import unittest
from pathlib import Path

import numpy as np

from eagleeye_ai.fusion_mapping import (
    load_vehicle_state_filter_config,
    measurement_covariance_from_quality,
    rotate_covariance_to_map,
)


AI_ROOT = Path(__file__).resolve().parents[3]
CONFIG_PATH = AI_ROOT / "configs" / "fusion_mapping" / "vehicle_state_filter.json"


class FilterConfigTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = load_vehicle_state_filter_config(CONFIG_PATH)

    def test_low_quality_measurement_has_larger_covariance(self):
        self.assertEqual(self.config.active_model, "CA")
        high_quality = measurement_covariance_from_quality(
            center_covariance_xy=(0.04, 0.0, 0.0, 0.04),
            point_count=200,
            range_std_m=0.1,
            association_confidence=0.95,
            policy=self.config.measurement_noise,
        )
        low_quality = measurement_covariance_from_quality(
            center_covariance_xy=(0.04, 0.0, 0.0, 0.04),
            point_count=5,
            range_std_m=1.0,
            association_confidence=0.2,
            policy=self.config.measurement_noise,
        )

        self.assertGreater(low_quality[0], high_quality[0])
        self.assertGreater(low_quality[3], high_quality[3])

    def test_rotates_anisotropic_covariance_to_map(self):
        rotated = np.array(
            rotate_covariance_to_map((4.0, 0.0, 0.0, 1.0), math.pi / 2)
        ).reshape(2, 2)

        self.assertAlmostEqual(rotated[0, 0], 1.0)
        self.assertAlmostEqual(rotated[1, 1], 4.0)
        self.assertAlmostEqual(rotated[0, 1], 0.0)


if __name__ == "__main__":
    unittest.main()
