"""Versioned common Camera-LiDAR rig alignment relative to the Ego frame."""

from __future__ import annotations

from dataclasses import dataclass, replace
import json
from math import isfinite, radians
from pathlib import Path

from .transforms import SensorPose


@dataclass(frozen=True, slots=True)
class SensorRigCalibration:
    version: str
    split_id: str
    source: str
    common_ego_yaw_correction_rad: float
    camera_ids: tuple[int, ...]
    lidar3d_ids: tuple[int, ...]

    def __post_init__(self) -> None:
        if not self.version or not self.split_id or not self.source:
            raise ValueError("sensor-rig calibration metadata must not be empty")
        if not isfinite(self.common_ego_yaw_correction_rad):
            raise ValueError("sensor-rig yaw correction must be finite")
        if not self.camera_ids or not self.lidar3d_ids:
            raise ValueError("sensor-rig calibration requires camera and LiDAR IDs")

    def correct_camera(self, sensor_id: int, pose: SensorPose) -> SensorPose:
        return self._correct(sensor_id, self.camera_ids, pose)

    def correct_lidar3d(self, sensor_id: int, pose: SensorPose) -> SensorPose:
        return self._correct(sensor_id, self.lidar3d_ids, pose)

    def _correct(
        self,
        sensor_id: int,
        calibrated_ids: tuple[int, ...],
        pose: SensorPose,
    ) -> SensorPose:
        if sensor_id not in calibrated_ids:
            raise ValueError(f"sensor {sensor_id} is not covered by calibration {self.version}")
        return replace(pose, yaw=pose.yaw + self.common_ego_yaw_correction_rad)


def load_sensor_rig_calibration(path: str | Path) -> SensorRigCalibration:
    document = json.loads(Path(path).read_text(encoding="utf-8"))
    return SensorRigCalibration(
        version=str(document["calibration_set_version"]),
        split_id=str(document["calibration_split_id"]),
        source=str(document["source"]),
        common_ego_yaw_correction_rad=radians(
            float(document["common_ego_yaw_correction_deg"])
        ),
        camera_ids=tuple(int(value) for value in document["camera_ids"]),
        lidar3d_ids=tuple(int(value) for value in document["lidar3d_ids"]),
    )
