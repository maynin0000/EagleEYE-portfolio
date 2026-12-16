import math
import unittest
from pathlib import Path

from eagleeye_ai.fusion_mapping import (
    SensorPose,
    load_sensor_rig_calibration,
)


AI_ROOT = Path(__file__).resolve().parents[3]


class SensorRigCalibrationTest(unittest.TestCase):
    def test_loads_and_applies_shared_yaw_without_moving_sensor_origin(self):
        calibration = load_sensor_rig_calibration(
            AI_ROOT / "configs" / "fusion_mapping" / "sensor_rig_calibration.json"
        )
        camera = SensorPose(1.76, 0.0, 1.08)
        lidar = SensorPose(0.81, 0.0, 1.62)

        corrected_camera = calibration.correct_camera(4, camera)
        corrected_lidar = calibration.correct_lidar3d(1, lidar)

        self.assertEqual((corrected_camera.x, corrected_camera.y), (camera.x, camera.y))
        self.assertEqual((corrected_lidar.x, corrected_lidar.y), (lidar.x, lidar.y))
        self.assertAlmostEqual(math.degrees(corrected_camera.yaw), -1.383)
        self.assertAlmostEqual(corrected_camera.yaw, corrected_lidar.yaw)

    def test_rejects_sensor_not_covered_by_version(self):
        calibration = load_sensor_rig_calibration(
            AI_ROOT / "configs" / "fusion_mapping" / "sensor_rig_calibration.json"
        )

        with self.assertRaises(ValueError):
            calibration.correct_camera(99, SensorPose(0.0, 0.0, 0.0))


if __name__ == "__main__":
    unittest.main()
