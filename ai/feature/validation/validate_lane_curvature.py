"""전처리된 GT·센서 위치에서 조회한 차선 곡률을 비교하고 시각화합니다."""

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

from runtime.lane_curvature_calculator import LaneCurvatureCalculator


INPUT_DIR = FEATURE_DIR / "sample_data" / "preprocessed"
MAP_PATH = FEATURE_DIR / "sample_data" / "context" / "mgeo" / "link_set.json"
OUTPUT_DIR = FEATURE_DIR / "output" / "lane_curvature_feature"
CSV_PATH = OUTPUT_DIR / "gt_sensor_lane_curvature_comparison.csv"
PNG_PATH = OUTPUT_DIR / "gt_sensor_lane_curvature_comparison.png"
SVG_PATH = OUTPUT_DIR / "gt_sensor_lane_curvature_comparison.svg"
MAX_TIME_DIFFERENCE_NS = 120_000_000
SAMPLE_INTERVAL_M = 1.0


def load_json(path):
    with open(path, "r", encoding="utf-8") as file:
        return json.load(file)


def load_jsonl(path):
    with open(path, "r", encoding="utf-8") as file:
        return [json.loads(line) for line in file if line.strip()]


def calculate_results(path, calculator):
    return [calculator.calculate(row) for row in load_jsonl(path)]


def match_by_timestamp(gt_results, sensor_results):
    valid_gt = [row for row in gt_results if row["valid"]]
    valid_sensor = [row for row in sensor_results if row["valid"]]
    rows = []
    for sensor in valid_sensor:
        gt = min(valid_gt, key=lambda row: abs(row["timestamp_ns"] - sensor["timestamp_ns"]))
        difference_ns = abs(gt["timestamp_ns"] - sensor["timestamp_ns"])
        if difference_ns > MAX_TIME_DIFFERENCE_NS:
            continue
        error = sensor["curvature_per_m"] - gt["curvature_per_m"]
        rows.append({
            "gt_timestamp_ns": gt["timestamp_ns"],
            "sensor_timestamp_ns": sensor["timestamp_ns"],
            "time_difference_ms": difference_ns / 1_000_000,
            "tracking_id": sensor["tracking_id"],
            "gt_lane_id": gt["lane_id"],
            "sensor_lane_id": sensor["lane_id"],
            "lane_id_match": gt["lane_id"] == sensor["lane_id"],
            "gt_curvature_per_m": gt["curvature_per_m"],
            "sensor_curvature_per_m": sensor["curvature_per_m"],
            "curvature_error_per_m": error,
            "absolute_curvature_error_per_m": abs(error),
            "gt_position_x": gt["closest_x"],
            "gt_position_y": gt["closest_y"],
            "sensor_position_x": sensor["closest_x"],
            "sensor_position_y": sensor["closest_y"],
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
    times = [(row["gt_timestamp_ns"] - start_timestamp) / 1_000_000_000 for row in rows]
    errors = [row["absolute_curvature_error_per_m"] for row in rows]
    curvature_mae = statistics.mean(errors)

    plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    figure, axes = plt.subplots(3, 1, figsize=(16, 11))
    figure.subplots_adjust(top=0.88, bottom=0.08, left=0.08, right=0.98, hspace=0.34)
    figure.suptitle("GT와 센서 위치 기반 차선 곡률 비교", fontsize=21, fontweight="bold", y=0.97)
    figure.text(
        0.08,
        0.925,
        f"지도 재샘플링 간격 {SAMPLE_INTERVAL_M:.1f} m · 곡률 MAE {curvature_mae:.5f} m⁻¹",
        fontsize=11,
        color="#555555",
    )

    axes[0].plot(times, [row["gt_curvature_per_m"] for row in rows], label="GT 위치", color="#3366cc", linewidth=1.7)
    axes[0].plot(times, [row["sensor_curvature_per_m"] for row in rows], label="센서 위치", color="#39752d", linewidth=1.4)
    axes[0].axhline(0, color="#777777", linewidth=0.8)
    axes[0].set_title("시간에 따른 현재 차선 곡률", loc="left", fontsize=11)
    axes[0].set_ylabel("곡률 (m⁻¹)")
    axes[0].set_xlabel("GT 시작 기준 경과 시간 (초)")
    axes[0].legend(loc="upper left", ncol=2)

    axes[1].plot(times, errors, color="#c2410c", linewidth=1.4)
    axes[1].axhline(curvature_mae, color="#7c2d12", linestyle="--", linewidth=1.0, label=f"MAE {curvature_mae:.5f} m⁻¹")
    axes[1].set_title("GT 위치 조회값 대비 센서 위치 조회값의 절대 오차", loc="left", fontsize=11)
    axes[1].set_ylabel("절대 오차 (m⁻¹)")
    axes[1].set_xlabel("GT 시작 기준 경과 시간 (초)")
    axes[1].legend(loc="upper left")

    scatter = axes[2].scatter(
        [row["gt_position_x"] for row in rows],
        [row["gt_position_y"] for row in rows],
        c=[row["gt_curvature_per_m"] for row in rows],
        cmap="coolwarm",
        s=24,
    )
    axes[2].set_title("GT 차량 주행 위치별 차선 곡률", loc="left", fontsize=11)
    axes[2].set_xlabel("MGeo X (m)")
    axes[2].set_ylabel("MGeo Y (m)")
    axes[2].set_aspect("equal", adjustable="datalim")
    colorbar = figure.colorbar(scatter, ax=axes[2], pad=0.02)
    colorbar.set_label("곡률 (m⁻¹), 우회전(-) / 좌회전(+)")

    for axis in axes:
        axis.grid(True, color="#d7d7d7", linewidth=0.7, alpha=0.8)

    figure.savefig(PNG_PATH, dpi=180)
    figure.savefig(SVG_PATH)
    plt.close(figure)
    return curvature_mae


def main():
    links = load_json(MAP_PATH)
    calculator = LaneCurvatureCalculator(links, sample_interval_m=SAMPLE_INTERVAL_M)
    gt_results = calculate_results(INPUT_DIR / "gt_observations.jsonl", calculator)
    sensor_results = calculate_results(INPUT_DIR / "sensor_observations.jsonl", calculator)
    rows = match_by_timestamp(gt_results, sensor_results)
    if not rows:
        raise ValueError("비교 가능한 GT·센서 곡률 결과가 없습니다.")

    save_csv(rows)
    curvature_mae = draw_graph(rows)
    lane_match_rate = statistics.mean(row["lane_id_match"] for row in rows) * 100
    print(f"비교 결과: {len(rows)}개")
    print(f"곡률 MAE: {curvature_mae:.5f} m^-1")
    print(f"차로 ID 일치율: {lane_match_rate:.1f}%")
    print(f"저장 위치: {OUTPUT_DIR}")


if __name__ == "__main__":
    main()
