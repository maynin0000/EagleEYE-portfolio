"""Coordinate transforms and camera projection for LiDAR point clouds."""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, isfinite, sin

import numpy as np


@dataclass(frozen=True, slots=True)
class SensorPose:
    """Sensor pose in Ego FLU coordinates; angles are radians."""

    x: float
    y: float
    z: float
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0

    def __post_init__(self) -> None:
        if not all(isfinite(value) for value in (self.x, self.y, self.z, self.roll, self.pitch, self.yaw)):
            raise ValueError("sensor pose values must be finite")


@dataclass(frozen=True, slots=True)
class CameraCalibration:
    width: int
    height: int
    fx: float
    fy: float
    cx: float
    cy: float

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0 or self.fx <= 0 or self.fy <= 0:
            raise ValueError("camera dimensions and focal lengths must be positive")
        if not all(isfinite(value) for value in (self.cx, self.cy)):
            raise ValueError("camera principal point must be finite")


@dataclass(frozen=True, slots=True)
class ProjectedPointCloud:
    """LiDAR points visible in the image with their Ego FLU coordinates."""

    u: np.ndarray
    v: np.ndarray
    depth: np.ndarray
    ego_xyz: np.ndarray
    source_indices: np.ndarray


def rotation_matrix_rpy(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Return Rz(yaw) @ Ry(pitch) @ Rx(roll)."""

    cr, sr = cos(roll), sin(roll)
    cp, sp = cos(pitch), sin(pitch)
    cy, sy = cos(yaw), sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def sensor_to_ego(points_xyz: np.ndarray, pose: SensorPose) -> np.ndarray:
    """Transform Nx3 sensor points into Ego forward-left-up coordinates."""

    points = np.asarray(points_xyz, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError("points_xyz must have shape (N, 3)")
    rotation = rotation_matrix_rpy(pose.roll, pose.pitch, pose.yaw)
    return points @ rotation.T + np.array((pose.x, pose.y, pose.z))


def project_lidar_to_image(
    lidar_xyz: np.ndarray,
    lidar_pose: SensorPose,
    camera_pose: SensorPose,
    calibration: CameraCalibration,
    *,
    min_depth_m: float = 0.1,
    max_range_m: float = 80.0,
) -> ProjectedPointCloud:
    """Project LiDAR points into a pinhole camera image.

    Ego and sensor axes use forward/left/up. Camera optical axes use
    right/down/forward.
    """

    if min_depth_m <= 0 or max_range_m <= min_depth_m:
        raise ValueError("projection depth range is invalid")
    points = np.asarray(lidar_xyz, dtype=np.float64)
    ego_xyz = sensor_to_ego(points, lidar_pose)
    source_indices = np.arange(len(points), dtype=np.int64)
    ranges = np.linalg.norm(points, axis=1)
    finite_range = np.isfinite(points).all(axis=1) & (ranges <= max_range_m)
    ego_xyz = ego_xyz[finite_range]
    source_indices = source_indices[finite_range]

    camera_rotation = rotation_matrix_rpy(camera_pose.roll, camera_pose.pitch, camera_pose.yaw)
    camera_flu = (ego_xyz - np.array((camera_pose.x, camera_pose.y, camera_pose.z))) @ camera_rotation
    depth = camera_flu[:, 0]
    visible = depth > min_depth_m
    camera_flu = camera_flu[visible]
    depth = depth[visible]
    ego_xyz = ego_xyz[visible]
    source_indices = source_indices[visible]

    u = calibration.fx * (-camera_flu[:, 1]) / depth + calibration.cx
    v = calibration.fy * (-camera_flu[:, 2]) / depth + calibration.cy
    in_image = (
        (u >= 0)
        & (u < calibration.width)
        & (v >= 0)
        & (v < calibration.height)
    )
    return ProjectedPointCloud(
        u=u[in_image],
        v=v[in_image],
        depth=depth[in_image],
        ego_xyz=ego_xyz[in_image],
        source_indices=source_indices[in_image],
    )
