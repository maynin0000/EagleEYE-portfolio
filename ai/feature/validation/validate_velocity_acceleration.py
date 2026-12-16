"""통합 실시간 계산기의 LiDAR 결과를 GT와 비교해 CSV와 SVG로 저장합니다."""

import csv
import math
import os
import statistics
import sys
import tempfile
from pathlib import Path

# 사용자 홈에 쓰기 권한이 없는 환경에서도 matplotlib 캐시를 만들 수 있게 합니다.
os.environ.setdefault(
    "MPLCONFIGDIR",
    str(Path(tempfile.gettempdir()) / "pjt_a205_matplotlib_cache"),
)
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

FEATURE_DIR = Path(__file__).parents[1]
sys.path.insert(0, str(FEATURE_DIR))

from validation.lidar_sample_data_adapter import calculate_lidar_motion_samples
from runtime.velocity_acceleration_calculator import PositionMotionCalculator
from runtime.velocity_acceleration_utils import make_lane_segments, read_json


DATA_DIR = FEATURE_DIR / "sample_data"
OUTPUT_DIR = FEATURE_DIR / "output" / "velocity_acceleration_feature"
CSV_PATH = OUTPUT_DIR / "gt_lidar_velocity_acceleration_comparison.csv"
VELOCITY_GRAPH_PATH = OUTPUT_DIR / "gt_lidar_velocity_comparison.svg"
ACCELERATION_GRAPH_PATH = OUTPUT_DIR / "gt_lidar_acceleration_comparison.svg"
VELOCITY_PNG_PATH = OUTPUT_DIR / "gt_lidar_velocity_comparison.png"
ACCELERATION_PNG_PATH = OUTPUT_DIR / "gt_lidar_acceleration_comparison.png"
MAX_COMPARE_GAP_NS = 120_000_000


def load_gt_motion(lane_segments):
    """GT 위치를 센서와 동일한 공통 계산기에 입력합니다."""
    calculator = PositionMotionCalculator(lane_segments)
    results = []
    with open(DATA_DIR / "target_gt" / "gt.csv", "r", encoding="utf-8-sig", newline="") as file:
        for row in csv.DictReader(file):
            result = calculator.update(
                int(row["t_sim_us"]) * 1000,
                float(row["sus_x"]),
                float(row["sus_y"]),
                math.radians(float(row["sus_yaw"])),
            )
            result["stage"] = row["stage"]
            results.append(result)
    return results


def match_samples(gt_samples, lidar_samples):
    """각 GT 시각에서 0.12초 이내인 가장 가까운 LiDAR 결과를 연결합니다."""
    valid_lidar = [item for item in lidar_samples if item["a_long"] is not None]
    pairs = []
    lidar_index = 0
    for gt in gt_samples:
        if gt["a_long"] is None or not valid_lidar:
            continue
        while (
            lidar_index + 1 < len(valid_lidar)
            and abs(valid_lidar[lidar_index + 1]["timestamp_ns"] - gt["timestamp_ns"])
            <= abs(valid_lidar[lidar_index]["timestamp_ns"] - gt["timestamp_ns"])
        ):
            lidar_index += 1
        lidar = valid_lidar[lidar_index]
        if abs(lidar["timestamp_ns"] - gt["timestamp_ns"]) <= MAX_COMPARE_GAP_NS:
            pairs.append((gt, lidar))
    return pairs


def save_csv(pairs):
    fields = [
        "gt_timestamp_ns", "lidar_timestamp_ns", "time_difference_ms", "stage",
        "gt_v_long_mps", "lidar_v_long_mps", "v_long_error_mps",
        "gt_v_lat_mps", "lidar_v_lat_mps", "v_lat_error_mps",
        "gt_a_long_mps2", "lidar_a_long_mps2", "a_long_error_mps2",
        "gt_a_lat_mps2", "lidar_a_lat_mps2", "a_lat_error_mps2",
        "lidar_lane_distance_m", "lidar_point_count",
    ]
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    with open(CSV_PATH, "w", encoding="utf-8-sig", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        for gt, lidar in pairs:
            writer.writerow({
                "gt_timestamp_ns": gt["timestamp_ns"],
                "lidar_timestamp_ns": lidar["timestamp_ns"],
                "time_difference_ms": round(abs(lidar["timestamp_ns"] - gt["timestamp_ns"]) / 1e6, 3),
                "stage": gt["stage"],
                "gt_v_long_mps": round(gt["v_long"], 6),
                "lidar_v_long_mps": round(lidar["v_long"], 6),
                "v_long_error_mps": round(lidar["v_long"] - gt["v_long"], 6),
                "gt_v_lat_mps": round(gt["v_lat"], 6),
                "lidar_v_lat_mps": round(lidar["v_lat"], 6),
                "v_lat_error_mps": round(lidar["v_lat"] - gt["v_lat"], 6),
                "gt_a_long_mps2": round(gt["a_long"], 6),
                "lidar_a_long_mps2": round(lidar["a_long"], 6),
                "a_long_error_mps2": round(lidar["a_long"] - gt["a_long"], 6),
                "gt_a_lat_mps2": round(gt["a_lat"], 6),
                "lidar_a_lat_mps2": round(lidar["a_lat"], 6),
                "a_lat_error_mps2": round(lidar["a_lat"] - gt["a_lat"], 6),
                "lidar_lane_distance_m": round(lidar["lane_distance_m"], 6),
                "lidar_point_count": lidar["lidar_point_count"],
            })


def save_graph(
    svg_path,
    png_path,
    title,
    pairs,
    fields,
    units,
    timeline_start_ns,
):
    """matplotlib 그래프를 원본 SVG와 고해상도 PNG로 저장합니다."""
    gt_samples = [gt for gt, _ in pairs]
    lidar_samples = [lidar for _, lidar in pairs]
    gt_times = [
        (item["timestamp_ns"] - timeline_start_ns) / 1e9
        for item in gt_samples
    ]
    lidar_times = [
        (item["timestamp_ns"] - timeline_start_ns) / 1e9
        for item in lidar_samples
    ]

    plt.rcParams["font.family"] = "Malgun Gothic"
    plt.rcParams["axes.unicode_minus"] = False
    figure, axes = plt.subplots(2, 1, figsize=(14, 7.5), sharex=True)
    figure.suptitle(title, x=0.07, y=0.975, ha="left", fontsize=18, fontweight="bold")

    error_text = ", ".join(
        f"{label} MAE {mae(pairs, field):.3f}{units}"
        for field, label in fields
    )
    figure.text(
        0.07,
        0.905,
        f"GT·LiDAR 동일 계산 방식 · {error_text}",
        fontsize=10,
        color="#555555",
    )

    for axis, (field, label) in zip(axes, fields):
        axis.plot(gt_times, [item[field] for item in gt_samples], color="#3366cc", linewidth=1.6, label="GT")
        axis.plot(lidar_times, [item[field] for item in lidar_samples], color="#39752d", linewidth=1.5, label="LiDAR")
        axis.set_ylabel(f"{label} ({units})", fontsize=10)
        axis.grid(True, color="#d7d7d7", linewidth=0.7, alpha=0.8)
        axis.legend(loc="upper left", ncol=2, frameon=False)
        axis.margins(x=0.01, y=0.12)
        axis.spines["top"].set_visible(False)
        axis.spines["right"].set_visible(False)

    axes[-1].set_xlabel("GT 시작 기준 경과 시간 (초)", fontsize=11, labelpad=12)
    figure.text(0.99, 0.015, f"비교 표본: {len(pairs)}개", ha="right", fontsize=9, color="#666666")
    figure.tight_layout(rect=(0.04, 0.04, 0.99, 0.84))
    figure.savefig(svg_path, format="svg")
    figure.savefig(png_path, format="png", dpi=180)
    plt.close(figure)


def mae(pairs, field):
    return statistics.mean(abs(lidar[field] - gt[field]) for gt, lidar in pairs)


def main():
    lane_segments = make_lane_segments(read_json(DATA_DIR / "context" / "mgeo" / "link_set.json"))
    gt_samples = load_gt_motion(lane_segments)
    lidar_samples = calculate_lidar_motion_samples()
    pairs = match_samples(gt_samples, lidar_samples)
    if not pairs:
        raise RuntimeError("비교 가능한 GT와 LiDAR 결과가 없습니다.")
    save_csv(pairs)
    save_graph(
        VELOCITY_GRAPH_PATH,
        VELOCITY_PNG_PATH,
        "GT와 LiDAR 속도 비교",
        pairs,
        [("v_long", "종속도 v_long"), ("v_lat", "횡속도 v_lat")],
        "m/s",
        gt_samples[0]["timestamp_ns"],
    )
    save_graph(
        ACCELERATION_GRAPH_PATH,
        ACCELERATION_PNG_PATH,
        "GT와 LiDAR 가속도 비교",
        pairs,
        [("a_long", "종가속도 a_long"), ("a_lat", "횡가속도 a_lat")],
        "m/s²",
        gt_samples[0]["timestamp_ns"],
    )
    print(f"비교 표본: {len(pairs)}개")
    print(f"속도 MAE: 종={mae(pairs, 'v_long'):.3f} m/s, 횡={mae(pairs, 'v_lat'):.3f} m/s")
    print(f"가속도 MAE: 종={mae(pairs, 'a_long'):.3f} m/s², 횡={mae(pairs, 'a_lat'):.3f} m/s²")
    print("저장:", OUTPUT_DIR)


if __name__ == "__main__":
    main()
