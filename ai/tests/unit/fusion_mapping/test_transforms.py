import math
import unittest

import numpy as np

from eagleeye_ai.fusion_mapping import (
    CameraCalibration,
    SensorPose,
    project_lidar_to_image,
    sensor_to_ego,
)


class TransformTest(unittest.TestCase):
    def test_sensor_pose_applies_yaw_then_translation(self):
        result = sensor_to_ego(
            np.array([[1.0, 0.0, 0.0]]),
            SensorPose(10.0, 20.0, 1.0, yaw=math.pi / 2),
        )
        np.testing.assert_allclose(result, [[10.0, 21.0, 1.0]], atol=1e-9)

    def test_projection_uses_forward_left_up_to_optical_axes(self):
        calibration = CameraCalibration(640, 480, 320.0, 320.0, 320.0, 240.0)
        projected = project_lidar_to_image(
            np.array([[10.0, 1.0, 0.0], [10.0, -1.0, 1.0]]),
            SensorPose(0.0, 0.0, 0.0),
            SensorPose(0.0, 0.0, 0.0),
            calibration,
        )
        np.testing.assert_allclose(projected.u, [288.0, 352.0])
        np.testing.assert_allclose(projected.v, [240.0, 208.0])

    def test_projection_removes_behind_outside_and_non_finite_points(self):
        calibration = CameraCalibration(100, 100, 50.0, 50.0, 50.0, 50.0)
        projected = project_lidar_to_image(
            np.array([
                [5.0, 0.0, 0.0],
                [-5.0, 0.0, 0.0],
                [5.0, 20.0, 0.0],
                [float("nan"), 0.0, 0.0],
            ]),
            SensorPose(0.0, 0.0, 0.0),
            SensorPose(0.0, 0.0, 0.0),
            calibration,
        )
        self.assertEqual(projected.source_indices.tolist(), [0])


if __name__ == "__main__":
    unittest.main()
