"""GT와 센서의 차선 중심 편차 계산 결과를 비교합니다."""

import csv
import json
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


INPUT_DIR = FEATURE_DIR / "sample_data" / "preprocessed"
MAP_PATH = FEATURE_DIR / "sample_data" / "context" / "mgeo" / "link_set.json"
OUTPUT_DIR = FEATURE_DIR / "output" / "lane_center_deviation_feature"
CSV_PATH = OUTPUT_DIR / "gt_sensor_lane_center_deviation_comparison.csv"
PNG_PATH = OUTPUT_DIR / "gt_sensor_lane_center_deviation_comparison.png"
SVG_PATH = OUTPUT_DIR / "gt_sensor_lane_center_deviation_comparison.svg"
MAX_TIME_DIFFERENCE_NS = 120_000_000


def load_json(path):
    with open(path, "r", encoding="utf-8") as file:
        return json.load(file)


def load_jsonl(path):
    with open(path, "r", encoding="utf-8") as file:
        return [json.loads(line) for line in file if line.strip()]


def calculate_results(path, calculator):
    """GT와 센서 모두 같은 계산 함수로 처리합니다."""
    return [calculator.calculate(row) for row in load_jsonl(path)]


def match_by_timestamp(gt_results, sensor_results):
    """센서 시각과 가장 가까운 GT 결과를 연결합니다."""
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

        deviation_error = sensor["deviation_m"] - gt["deviation_m"]
        normalized_error = (
            sensor["normalized_deviation"] - gt["normalized_deviation"]
        )
        rows.append({
            "gt_timestamp_ns": gt["timestamp_ns"],
            "sensor_timestamp_ns": sensor["timestamp_ns"],
            "time_difference_ms": difference_ns / 1_000_000,
            "tracking_id": sensor["tracking_id"],
            "gt_lane_id": gt["lane_id"],
            "sensor_lane_id": sensor["lane_id"],
            "lane_id_match": gt["lane_id"] == sensor["lane_id"],
            "gt_deviation_m": gt["deviation_m"],
            "sensor_deviation_m": sensor["deviation_m"],
            "deviation_error_m": deviation_error,
            "absolute_deviation_error_m": abs(deviation_error),
            "gt_normalized_deviation": gt["normalized_deviation"],
            "sensor_normalized_deviation": sensor["normalized_deviation"],
            "normalized_error": normalized_error,
            "absolute_normalized_error": abs(normalized_error),
        })
    return rows


def save_csv(rows):
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    with open(CSV_PATH, "w", encoding="utf-8-sig", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def draw_graph(rows):
    start_timestamp = rows[0]["gt_timestamp_ns"]
    times = [
        (row["gt_timestamp_ns"] - start_timestamp) / 1_000_000_000
        for row in rows
    ]
    deviation_mae = statistics.mean(
        row["absolute_deviation_error_m"] for row in rows
    )
    normalized_mae = statistics.mean(
        row["absolute_normalized_error"] for row in rows
    )

    plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    figure, axes = plt.subplots(3, 1, figsize=(16, 10), sharex=True)
    figure.subplots_adjust(top=0.87, bottom=0.09, left=0.08, right=0.98, hspace=0.30)
    figure.suptitle("GT와 센서 차선 중심 편차 비교", fontsize=21, fontweight="bold", y=0.97)
    figure.text(
        0.08,
        0.925,
        f"편차 MAE {deviation_mae:.3f} m · 정규화 편차 MAE {normalized_mae:.3f}",
        fontsize=11,
        color="#555555",
    )

    axes[0].plot(times, [row["gt_deviation_m"] for row in rows], label="GT", color="#3366cc", linewidth=1.6)
    axes[0].plot(times, [row["sensor_deviation_m"] for row in rows], label="Sensor", color="#39752d", linewidth=1.4)
    axes[0].axhline(0, color="#777777", linewidth=0.8)
    axes[0].set_title("차선 중심 편차: 왼쪽(+), 오른쪽(-)", loc="left", fontsize=11)
    axes[0].set_ylabel("편차 (m)")
    axes[0].legend(loc="upper left", ncol=2)

    axes[1].plot(times, [row["gt_normalized_deviation"] for row in rows], label="GT", color="#3366cc", linewidth=1.6)
    axes[1].plot(times, [row["sensor_normalized_deviation"] for row in rows], label="Sensor", color="#39752d", linewidth=1.4)
    axes[1].axhline(0, color="#777777", linewidth=0.8)
    axes[1].axhline(1, color="#d97706", linewidth=0.8, linestyle="--")
    axes[1].axhline(-1, color="#d97706", linewidth=0.8, linestyle="--")
    axes[1].set_title("차선 반폭 기준 정규화 편차", loc="left", fontsize=11)
    axes[1].set_ylabel("정규화 편차")

    axes[2].plot(times, [row["absolute_deviation_error_m"] for row in rows], color="#c2410c", linewidth=1.4)
    axes[2].axhline(deviation_mae, color="#7c2d12", linewidth=1.0, linestyle="--", label=f"MAE {deviation_mae:.3f} m")
    axes[2].set_title("GT 대비 센서 절대 오차", loc="left", fontsize=11)
    axes[2].set_ylabel("절대 오차 (m)")
    axes[2].set_xlabel("GT 시작 기준 경과 시간 (초)")
    axes[2].legend(loc="upper left")

    for axis in axes:
        axis.grid(True, color="#d7d7d7", linewidth=0.7, alpha=0.8)

    figure.savefig(PNG_PATH, dpi=180)
    figure.savefig(SVG_PATH)
    plt.close(figure)
    return deviation_mae, normalized_mae


def main():
    links = load_json(MAP_PATH)
    calculator = LaneCenterDeviationCalculator(links)
    gt_results = calculate_results(INPUT_DIR / "gt_observations.jsonl", calculator)
    sensor_results = calculate_results(INPUT_DIR / "sensor_observations.jsonl", calculator)
    rows = match_by_timestamp(gt_results, sensor_results)
    if not rows:
        raise ValueError("비교할 수 있는 GT·센서 결과가 없습니다.")

    save_csv(rows)
    deviation_mae, normalized_mae = draw_graph(rows)
    lane_match_rate = statistics.mean(row["lane_id_match"] for row in rows) * 100
    print(f"비교 결과: {len(rows)}개")
    print(f"차선 중심 편차 MAE: {deviation_mae:.3f} m")
    print(f"정규화 편차 MAE: {normalized_mae:.3f}")
    print(f"차로 ID 일치율: {lane_match_rate:.1f}%")
    print(f"저장: {OUTPUT_DIR}")


if __name__ == "__main__":
    main()
