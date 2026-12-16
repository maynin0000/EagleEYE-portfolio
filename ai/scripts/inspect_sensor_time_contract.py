"""Audit one recorded run's raw clocks and offline Camera/GPS/IMU availability."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

AI_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(AI_ROOT / "src"))
sys.path.insert(0, str(AI_ROOT / "feature"))

from eagleeye_ai.fusion_mapping import (
    TimestampedSample,
    audit_timestamp_sequence,
    synchronize_causally_to_lidar,
    synchronize_to_lidar,
)
from validation import lidar_sample_data_adapter as adapter
from validate_lidar_association import _camera_frames, _lidar_frames


def inspect(sample_dir: Path) -> dict:
    measurement_dir = sample_dir / "target_measurements"
    camera = tuple(
        TimestampedSample(frame.acquisition_time_ns, None, frame.received_at_ns)
        for frame in _camera_frames(measurement_dir / "camera-4.bin")
    )
    lidar = tuple(
        TimestampedSample(frame.timestamp_ns, None, frame.received_at_ns)
        for frame in _lidar_frames(measurement_dir / "lidar3d-1.bin")
    )
    origin = json.loads(
        (sample_dir / "context" / "mgeo" / "global_info.json").read_text(encoding="utf-8")
    )["local_origin_in_global"][:2]
    adapter.DATA_DIR = sample_dir
    gps = tuple(TimestampedSample(
        row["timestamp_ns"], row, row["timestamp_ns"], "host_receive",
    ) for row in adapter.load_gps(origin))
    imu = tuple(TimestampedSample(
        row["timestamp_ns"], row, row["timestamp_ns"], "host_receive",
    ) for row in adapter.load_imu())
    nearest = synchronize_to_lidar(lidar, camera, (), ())
    causal = synchronize_causally_to_lidar(lidar, camera, gps, imu)
    return {
        "run": sample_dir.name,
        "clock_contract": {
            "camera_alignment": "MORAI acquisition epoch",
            "lidar_alignment": "VLP timestamp reconstructed with host receive hour",
            "gps_imu_alignment": "host receive epoch proxy; acquisition unavailable",
            "availability": "host receive epoch; completed Camera JPEG and LiDAR frame",
            "camera_detector_ready_time": "not recorded",
            "online_receive_clock": "process monotonic; do not compare numerically with host epoch",
        },
        "quality": {
            name: audit_timestamp_sequence(samples, jump_threshold_ns=500_000_000)
            for name, samples in (("camera", camera), ("lidar", lidar), ("gps", gps), ("imu", imu))
        },
        "lidar_frames": len(lidar),
        "nearest_camera_count": sum(row.camera is not None for row in nearest),
        "nearest_future_acquisition_count": sum(
            bool(row.camera and row.camera.timestamp_ns > row.timestamp_ns) for row in nearest
        ),
        "nearest_late_arrival_count": sum(
            bool(row.camera and row.camera.received_at_ns > row.lidar.received_at_ns)
            for row in nearest
        ),
        "causal_camera_count": sum(row.camera is not None for row in causal),
        "causal_gps_count": sum(row.gps is not None for row in causal),
        "causal_imu_count": sum(row.imu is not None for row in causal),
        "causal_all_sensor_count": sum(row.valid for row in causal),
        "camera_selection_changed_count": sum(
            bool(left.camera and right.camera and left.camera.timestamp_ns != right.camera.timestamp_ns)
            for left, right in zip(nearest, causal)
        ),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sample_dir", type=Path)
    parser.add_argument("--output", type=Path)
    arguments = parser.parse_args()
    result = inspect(arguments.sample_dir)
    if arguments.output:
        arguments.output.parent.mkdir(parents=True, exist_ok=True)
        arguments.output.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(result, ensure_ascii=False, indent=2))
