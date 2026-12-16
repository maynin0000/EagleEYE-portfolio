"""GT와 센서의 차량·차선 방향 차이 피처를 비교합니다."""

import csv
import json
import math
import os
import statistics
import sys
from pathlib import Path


FEATURE_DIR = Path(__file__).parents[1]
sys.path.insert(0, str(FEATURE_DIR))
os.environ.setdefault("MPLCONFIGDIR", str(FEATURE_DIR / "output" / ".matplotlib"))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

from runtime.lane_center_deviation_calculator import LaneCenterDeviationCalculator
from runtime.vehicle_lane_heading_difference_calculator import (
    VehicleLaneHeadingDifferenceCalculator,
)


INPUT_DIR = FEATURE_DIR / "sample_data" / "preprocessed"
MAP_PATH = FEATURE_DIR / "sample_data" / "context" / "mgeo" / "link_set.json"
OUTPUT_DIR = FEATURE_DIR / "output" / "vehicle_lane_heading_difference_feature"
CSV_PATH = OUTPUT_DIR / "gt_sensor_vehicle_lane_heading_difference_low_speed_filtered.csv"
PNG_PATH = OUTPUT_DIR / "gt_sensor_vehicle_lane_heading_difference_low_speed_filtered.png"
SVG_PATH = OUTPUT_DIR / "gt_sensor_vehicle_lane_heading_difference_low_speed_filtered.svg"
MAX_TIME_DIFFERENCE_NS = 120_000_000


def load_json(path):
    with open(path, "r", encoding="utf-8") as file:
        return json.load(file)


def load_jsonl(path):
    with open(path, "r", encoding="utf-8") as file:
        return [json.loads(line) for line in file if line.strip()]


def calculate_results(path, heading_source, lane_calculator, heading_calculator):
    """GT와 센서에 같은 피처 계산 순서를 적용합니다."""
    results = []
    for observation in load_jsonl(path):
        observation = {**observation, "heading_source": heading_source}
        lane_feature = lane_calculator.calculate(observation)
        result = heading_calculator.calculate(observation, lane_feature)
        results.append(result)
    return results


def match_by_timestamp(gt_results, sensor_results, heading_calculator):
    valid_gt = [row for row in gt_results if row["valid"]]
    valid_sensor = [row for row in sensor_results if row["valid"]]
    rows = []

    for sensor in valid_sensor:
        gt = min(
            valid_gt,
            key=lambda row: abs(row["timestamp_ns"] - sensor["timestamp_ns"]),
        )
        difference_ns = abs(gt["timestamp_ns"] - sensor["timestamp_ns"])
        if difference_ns > MAX_TIME_DIFFERENCE_NS:
            continue

        # ±pi 경계에서도 358도가 아니라 실제로 가까운 각도 차이를 구합니다.
        error_rad = heading_calculator.wrap_half_turn(
            sensor["heading_difference_rad"] - gt["heading_difference_rad"]
        )
        rows.append({
            "gt_timestamp_ns": gt["timestamp_ns"],
            "sensor_timestamp_ns": sensor["timestamp_ns"],
            "time_difference_ms": difference_ns / 1_000_000,
            "tracking_id": sensor["tracking_id"],
            "gt_lane_id": gt["lane_id"],
            "sensor_lane_id": sensor["lane_id"],
            "lane_id_match": gt["lane_id"] == sensor["lane_id"],
            "ego_heading_rad": 0.0,
            "gt_vehicle_heading_rad": gt["vehicle_heading_rad"],
            "sensor_vehicle_heading_rad": sensor["vehicle_heading_rad"],
            "gt_lane_heading_rad": gt["lane_heading_rad"],
            "sensor_lane_heading_rad": sensor["lane_heading_rad"],
            "gt_heading_difference_rad": gt["heading_difference_rad"],
            "sensor_heading_difference_rad": sensor["heading_difference_rad"],
            "heading_difference_error_rad": error_rad,
            "absolute_heading_difference_error_rad": abs(error_rad),
        })
    return rows


def save_csv(rows):
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    with open(CSV_PATH, "w", encoding="utf-8-sig", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def set_angle_axis(axis):
    axis.set_yticks([-math.pi, -math.pi / 2, 0, math.pi / 2, math.pi])
    axis.set_yticklabels(["-π", "-π/2", "0", "π/2", "π"])
    axis.set_ylim(-math.pi - 0.2, math.pi + 0.2)


def set_relative_angle_axis(axis):
    axis.set_yticks([-math.pi / 2, -math.pi / 4, 0, math.pi / 4, math.pi / 2])
    axis.set_yticklabels(["-π/2", "-π/4", "0", "π/4", "π/2"])
    axis.set_ylim(-math.pi / 2 - 0.1, math.pi / 2 + 0.1)


def plot_wrapped_angle(axis, times, values, **options):
    """-pi와 pi 경계를 지날 때 그래프 선을 반대편까지 잇지 않습니다."""
    plot_times = []
    plot_values = []
    previous = None
    for time, value in zip(times, values):
        if previous is not None and abs(value - previous) > math.pi:
            plot_times.append(None)
            plot_values.append(None)
        plot_times.append(time)
        plot_values.append(value)
        previous = value
    axis.plot(plot_times, plot_values, **options)


def draw_graph(rows):
    start_timestamp = rows[0]["gt_timestamp_ns"]
    times = [
        (row["gt_timestamp_ns"] - start_timestamp) / 1_000_000_000
        for row in rows
    ]
    error_mae_rad = statistics.mean(
        row["absolute_heading_difference_error_rad"] for row in rows
    )
    error_mae_deg = math.degrees(error_mae_rad)

    plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    figure, axes = plt.subplots(3, 1, figsize=(16, 10), sharex=True)
    figure.subplots_adjust(
        top=0.87,
        bottom=0.09,
        left=0.08,
        right=0.98,
        hspace=0.30,
    )
    figure.suptitle(
        "GT와 센서 차량·차선 방향 차이 비교",
        fontsize=21,
        fontweight="bold",
        y=0.97,
    )
    figure.text(
        0.08,
        0.925,
        f"방향 차이 MAE {error_mae_rad:.3f} rad ({error_mae_deg:.2f}°), 센서 heading은 위치 변화 기반, 결과 범위는 -π/2부터 π/2",
        fontsize=11,
        color="#555555",
    )

    axes[0].axhline(
        0,
        color="#111111",
        linewidth=1.2,
        linestyle=":",
        label="자차 방향 0도",
    )
    plot_wrapped_angle(
        axes[0],
        times,
        [row["gt_vehicle_heading_rad"] for row in rows],
        label="GT 상대차량 방향",
        color="#3366cc",
        linewidth=1.6,
    )
    plot_wrapped_angle(
        axes[0],
        times,
        [row["sensor_vehicle_heading_rad"] for row in rows],
        label="Sensor 상대차량 방향",
        color="#39752d",
        linewidth=1.4,
    )
    plot_wrapped_angle(
        axes[0],
        times,
        [row["gt_lane_heading_rad"] for row in rows],
        label="차선 방향",
        color="#777777",
        linewidth=1.3,
        linestyle="--",
    )
    axes[0].set_title("자차 전방 기준 방향, 좌측 음수, 우측 양수", loc="left", fontsize=11)
    axes[0].set_ylabel("방향 (rad)")
    axes[0].legend(loc="upper left", ncol=4)
    set_relative_angle_axis(axes[0])

    plot_wrapped_angle(
        axes[1],
        times,
        [row["gt_heading_difference_rad"] for row in rows],
        label="GT 방향 차이",
        color="#3366cc",
        linewidth=1.6,
    )
    plot_wrapped_angle(
        axes[1],
        times,
        [row["sensor_heading_difference_rad"] for row in rows],
        label="Sensor 방향 차이",
        color="#39752d",
        linewidth=1.4,
    )
    axes[1].set_title("상대차량 방향과 차선 방향의 차이", loc="left", fontsize=11)
    axes[1].set_ylabel("방향 차이 (rad)")
    axes[1].legend(loc="upper left", ncol=2)
    set_relative_angle_axis(axes[1])

    axes[2].plot(
        times,
        [row["absolute_heading_difference_error_rad"] for row in rows],
        color="#c2410c",
        linewidth=1.4,
    )
    axes[2].axhline(
        error_mae_rad,
        color="#7c2d12",
        linewidth=1.0,
        linestyle="--",
        label=f"MAE {error_mae_rad:.3f} rad",
    )
    axes[2].set_title("GT 대비 센서 절대 오차", loc="left", fontsize=11)
    axes[2].set_ylabel("절대 오차 (rad)")
    axes[2].set_xlabel("GT 시작 기준 경과 시간 (초)")
    axes[2].legend(loc="upper left")

    for axis in axes:
        axis.grid(True, color="#d7d7d7", linewidth=0.7, alpha=0.8)

    figure.savefig(PNG_PATH, dpi=180)
    figure.savefig(SVG_PATH)
    plt.close(figure)
    return error_mae_rad, error_mae_deg


def main():
    lane_calculator = LaneCenterDeviationCalculator(load_json(MAP_PATH))
    gt_heading_calculator = VehicleLaneHeadingDifferenceCalculator()
    sensor_heading_calculator = VehicleLaneHeadingDifferenceCalculator()
    gt_results = calculate_results(
        INPUT_DIR / "gt_observations.jsonl",
        "GT_BODY_HEADING",
        lane_calculator,
        gt_heading_calculator,
    )
    sensor_results = calculate_results(
        INPUT_DIR / "sensor_observations.jsonl",
        "MOVEMENT_ESTIMATE",
        lane_calculator,
        sensor_heading_calculator,
    )
    rows = match_by_timestamp(gt_results, sensor_results, sensor_heading_calculator)
    if not rows:
        raise ValueError("비교할 수 있는 GT·센서 방향 차이 결과가 없습니다.")

    save_csv(rows)
    error_mae_rad, error_mae_deg = draw_graph(rows)
    lane_match_rate = statistics.mean(row["lane_id_match"] for row in rows) * 100
    print(f"비교 결과: {len(rows)}개")
    print(f"방향 차이 MAE: {error_mae_rad:.3f} rad ({error_mae_deg:.2f}도)")
    print(f"차로 ID 일치율: {lane_match_rate:.1f}%")
    print(f"저장: {OUTPUT_DIR}")


if __name__ == "__main__":
    main()
