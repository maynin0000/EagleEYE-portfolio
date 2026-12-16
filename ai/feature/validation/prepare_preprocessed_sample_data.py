"""기존 수집 데이터를 공통 전처리 인터페이스의 JSONL로 변환합니다."""

import csv
import json
import math
import sys
from pathlib import Path

FEATURE_DIR = Path(__file__).parents[1]
sys.path.insert(0, str(FEATURE_DIR))

from validation.lidar_sample_data_adapter import calculate_lidar_motion_samples
from runtime.velocity_acceleration_calculator import PositionMotionCalculator
from runtime.velocity_acceleration_utils import make_lane_segments, read_json


DATA_DIR = FEATURE_DIR / "sample_data"
OUTPUT_DIR = DATA_DIR / "preprocessed"
GT_OUTPUT_PATH = OUTPUT_DIR / "gt_observations.jsonl"
SENSOR_OUTPUT_PATH = OUTPUT_DIR / "sensor_observations.jsonl"


def save_jsonl(path, observations):
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as file:
        for observation in observations:
            file.write(json.dumps(observation, ensure_ascii=False) + "\n")


def load_lane_segments():
    links = read_json(DATA_DIR / "context" / "mgeo" / "link_set.json")
    return make_lane_segments(links)


def make_gt_observations(lane_segments):
    """GT 위치를 공통 입력 형식으로 변환합니다."""
    observations = []
    lane_matcher = PositionMotionCalculator(lane_segments)
    path = DATA_DIR / "target_gt" / "gt.csv"

    with open(path, "r", encoding="utf-8-sig", newline="") as file:
        for row in csv.DictReader(file):
            timestamp_ns = int(row["t_sim_us"]) * 1000
            position_x = float(row["sus_x"])
            position_y = float(row["sus_y"])
            heading_rad = math.radians(float(row["sus_yaw"]))
            ego_heading_rad = math.radians(float(row["pat_yaw"]))
            matched = lane_matcher.update(
                timestamp_ns,
                position_x,
                position_y,
                heading_rad,
            )
            observations.append(
                {
                    "timestamp_ns": timestamp_ns,
                    "tracking_id": 1,
                    "relative_x": float(row["rel_x"]),
                    "relative_y": float(row["rel_y"]),
                    "position_x": position_x,
                    "position_y": position_y,
                    "heading_rad": heading_rad,
                    "ego_heading_rad": ego_heading_rad,
                    "speed_mps": float(row["sus_speed_kph"]) / 3.6,
                    "lane_id": matched["lane_id"],
                    "valid": True,
                    "confidence": matched["confidence"],
                    "reason": (
                        None
                        if matched["confidence"] == "HIGH"
                        else "LOW_CONFIDENCE"
                    ),
                }
            )
    return observations


def estimate_sensor_headings(samples):
    """GT를 사용하지 않고 센서 지도 위치의 변화로 진행 방향을 추정합니다."""
    previous_position = None
    previous_heading = None
    headings = []

    for sample in samples:
        heading = previous_heading
        if previous_position is not None:
            delta_x = sample["position_x"] - previous_position[0]
            delta_y = sample["position_y"] - previous_position[1]
            distance = math.hypot(delta_x, delta_y)
            if distance >= 0.1:
                heading = math.atan2(delta_y, delta_x)
        headings.append(heading)
        previous_position = (sample["position_x"], sample["position_y"])
        previous_heading = heading
    return headings


def make_sensor_observations():
    """LiDAR·GPS·IMU 계산 결과를 공통 입력 형식으로 변환합니다."""
    samples = calculate_lidar_motion_samples()
    headings = estimate_sensor_headings(samples)
    observations = []

    for sample, heading_rad in zip(samples, headings):
        confidence = sample["confidence"]
        speed_mps = None
        if sample.get("v_long") is not None and sample.get("v_lat") is not None:
            speed_mps = math.hypot(sample["v_long"], sample["v_lat"])
        observations.append(
            {
                "timestamp_ns": sample["timestamp_ns"],
                "tracking_id": 1,
                "relative_x": sample["relative_x"],
                "relative_y": sample["relative_y"],
                "position_x": sample["position_x"],
                "position_y": sample["position_y"],
                "heading_rad": heading_rad,
                "ego_heading_rad": sample["ego_heading_rad"],
                "speed_mps": speed_mps,
                "lane_id": sample["lane_id"],
                "valid": True,
                "confidence": confidence,
                "reason": None if confidence == "HIGH" else "LOW_CONFIDENCE",
            }
        )
    return observations


def main():
    lane_segments = load_lane_segments()
    gt_observations = make_gt_observations(lane_segments)
    sensor_observations = make_sensor_observations()
    save_jsonl(GT_OUTPUT_PATH, gt_observations)
    save_jsonl(SENSOR_OUTPUT_PATH, sensor_observations)

    print(f"GT 전처리 데이터: {len(gt_observations)}개")
    print(f"센서 전처리 데이터: {len(sensor_observations)}개")
    print("저장:", OUTPUT_DIR)


if __name__ == "__main__":
    main()
