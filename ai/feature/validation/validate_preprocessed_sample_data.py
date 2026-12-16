"""GT·센서 전처리 관측값을 timestamp 기준으로 비교합니다."""

import csv
import json
import math
import os
import statistics
import tempfile
from pathlib import Path

os.environ.setdefault(
    "MPLCONFIGDIR",
    str(Path(tempfile.gettempdir()) / "pjt_a205_matplotlib_cache"),
)
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


FEATURE_DIR = Path(__file__).parents[1]
INPUT_DIR = FEATURE_DIR / "sample_data" / "preprocessed"
OUTPUT_DIR = FEATURE_DIR / "output" / "preprocessing"
CSV_PATH = OUTPUT_DIR / "preprocessed_gt_sensor_comparison.csv"
PNG_PATH = OUTPUT_DIR / "preprocessed_gt_sensor_comparison.png"
SVG_PATH = OUTPUT_DIR / "preprocessed_gt_sensor_comparison.svg"
PAGE_1_PNG_PATH = OUTPUT_DIR / "preprocessed_comparison_page_1.png"
PAGE_1_SVG_PATH = OUTPUT_DIR / "preprocessed_comparison_page_1.svg"
PAGE_2_PNG_PATH = OUTPUT_DIR / "preprocessed_comparison_page_2.png"
PAGE_2_SVG_PATH = OUTPUT_DIR / "preprocessed_comparison_page_2.svg"
MAX_TIME_GAP_NS = 120_000_000

COMPARISON_ITEMS = (
    ("relative_x", "gt_relative_x", "sensor_relative_x", "상대 X 위치", "m"),
    ("relative_y", "gt_relative_y", "sensor_relative_y", "상대 Y 위치", "m"),
    ("position_x", "gt_position_x", "sensor_position_x", "MGeo X 위치", "m"),
    ("position_y", "gt_position_y", "sensor_position_y", "MGeo Y 위치", "m"),
    ("heading", "gt_heading_deg", "sensor_heading_deg", "대상 차량 진행 방향", "degree"),
    ("ego_heading", "gt_ego_heading_deg", "sensor_ego_heading_deg", "자차 진행 방향", "degree"),
    ("speed", "gt_speed_mps", "sensor_speed_mps", "대상 차량 속력", "m/s"),
)


def load_jsonl(path):
    with open(path, "r", encoding="utf-8") as file:
        return [json.loads(line) for line in file if line.strip()]


def match_by_timestamp(gt_rows, sensor_rows):
    """각 GT에서 0.12초 이내인 가장 가까운 센서 관측을 연결합니다."""
    pairs = []
    sensor_index = 0
    for gt in gt_rows:
        while (
            sensor_index + 1 < len(sensor_rows)
            and abs(sensor_rows[sensor_index + 1]["timestamp_ns"] - gt["timestamp_ns"])
            <= abs(sensor_rows[sensor_index]["timestamp_ns"] - gt["timestamp_ns"])
        ):
            sensor_index += 1
        sensor = sensor_rows[sensor_index]
        gap = abs(sensor["timestamp_ns"] - gt["timestamp_ns"])
        if gap <= MAX_TIME_GAP_NS:
            pairs.append((gt, sensor))
    return pairs


def wrapped_angle_error(sensor_angle, gt_angle):
    return (sensor_angle - gt_angle + math.pi) % (2 * math.pi) - math.pi


def make_comparison_rows(pairs):
    rows = []
    for gt, sensor in pairs:
        heading_error = None
        if gt["heading_rad"] is not None and sensor["heading_rad"] is not None:
            heading_error = wrapped_angle_error(
                sensor["heading_rad"], gt["heading_rad"]
            )
        ego_heading_error = None
        if (
            gt["ego_heading_rad"] is not None
            and sensor["ego_heading_rad"] is not None
        ):
            ego_heading_error = wrapped_angle_error(
                sensor["ego_heading_rad"], gt["ego_heading_rad"]
            )
        speed_error = None
        if gt["speed_mps"] is not None and sensor["speed_mps"] is not None:
            speed_error = sensor["speed_mps"] - gt["speed_mps"]
        position_x_error = sensor["position_x"] - gt["position_x"]
        position_y_error = sensor["position_y"] - gt["position_y"]
        rows.append(
            {
                "gt_timestamp_ns": gt["timestamp_ns"],
                "sensor_timestamp_ns": sensor["timestamp_ns"],
                "gt_tracking_id": gt["tracking_id"],
                "sensor_tracking_id": sensor["tracking_id"],
                "time_difference_ms": abs(
                    sensor["timestamp_ns"] - gt["timestamp_ns"]
                ) / 1e6,
                "gt_relative_x": gt["relative_x"],
                "sensor_relative_x": sensor["relative_x"],
                "relative_x_error_m": sensor["relative_x"] - gt["relative_x"],
                "gt_relative_y": gt["relative_y"],
                "sensor_relative_y": sensor["relative_y"],
                "relative_y_error_m": sensor["relative_y"] - gt["relative_y"],
                "gt_position_x": gt["position_x"],
                "sensor_position_x": sensor["position_x"],
                "position_x_error_m": position_x_error,
                "gt_position_y": gt["position_y"],
                "sensor_position_y": sensor["position_y"],
                "position_y_error_m": position_y_error,
                "position_error_m": math.hypot(position_x_error, position_y_error),
                "gt_heading_deg": math.degrees(gt["heading_rad"]),
                "sensor_heading_deg": (
                    None
                    if sensor["heading_rad"] is None
                    else math.degrees(sensor["heading_rad"])
                ),
                "heading_error_deg": (
                    None if heading_error is None else math.degrees(heading_error)
                ),
                "gt_ego_heading_deg": math.degrees(gt["ego_heading_rad"]),
                "sensor_ego_heading_deg": (
                    None
                    if sensor["ego_heading_rad"] is None
                    else math.degrees(sensor["ego_heading_rad"])
                ),
                "ego_heading_error_deg": (
                    None
                    if ego_heading_error is None
                    else math.degrees(ego_heading_error)
                ),
                "gt_speed_mps": gt["speed_mps"],
                "sensor_speed_mps": sensor["speed_mps"],
                "speed_error_mps": speed_error,
                "gt_lane_id": gt["lane_id"],
                "sensor_lane_id": sensor["lane_id"],
                "lane_id_match": gt["lane_id"] == sensor["lane_id"],
            }
        )
    return rows


def save_csv(rows):
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    with open(CSV_PATH, "w", encoding="utf-8-sig", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


def mean_absolute_error(rows, field):
    values = [abs(row[field]) for row in rows if row[field] is not None]
    return statistics.mean(values)


def plot_pair(axis, times, rows, gt_field, sensor_field, title, unit):
    axis.plot(times, [row[gt_field] for row in rows], label="GT", color="#3366cc", linewidth=1.5)
    axis.plot(times, [row[sensor_field] for row in rows], label="Sensor", color="#39752d", linewidth=1.4)
    axis.set_title(title, loc="left", fontsize=11, fontweight="bold")
    axis.set_ylabel(unit)
    axis.grid(True, color="#d7d7d7", linewidth=0.7, alpha=0.8)
    axis.legend(loc="upper left", ncol=2, frameon=False)
    axis.spines["top"].set_visible(False)
    axis.spines["right"].set_visible(False)


def save_item_graphs(rows, times):
    """비교 항목별 GT·센서 그래프를 PNG와 SVG로 저장합니다."""
    for file_stem, gt_field, sensor_field, title, unit in COMPARISON_ITEMS:
        figure, axis = plt.subplots(figsize=(13, 5.5))
        plot_pair(axis, times, rows, gt_field, sensor_field, title, unit)
        axis.set_xlabel("GT 시작 기준 경과 시간(초)")
        figure.tight_layout()
        figure.savefig(
            OUTPUT_DIR / f"preprocessed_{file_stem}_comparison.svg",
            format="svg",
        )
        figure.savefig(
            OUTPUT_DIR / f"preprocessed_{file_stem}_comparison.png",
            format="png",
            dpi=180,
        )
        plt.close(figure)


def plot_category_pair(axis, times, rows, gt_field, sensor_field, title):
    """문자열 또는 ID 범주를 정수 축으로 변환해 비교합니다."""
    categories = sorted({
        str(row[field])
        for row in rows
        for field in (gt_field, sensor_field)
        if row[field] is not None
    })
    category_index = {value: index for index, value in enumerate(categories)}
    gt_values = [category_index[str(row[gt_field])] for row in rows]
    sensor_values = [category_index[str(row[sensor_field])] for row in rows]
    axis.plot(times, gt_values, label="GT", color="#3366cc", linewidth=1.5)
    axis.plot(times, sensor_values, label="Sensor", color="#39752d", linewidth=1.4)
    axis.set_title(title, loc="left", fontsize=11, fontweight="bold")
    axis.set_yticks(range(len(categories)), categories)
    axis.grid(True, color="#d7d7d7", linewidth=0.7, alpha=0.8)
    axis.legend(loc="upper left", ncol=2, frameon=False)
    axis.spines["top"].set_visible(False)
    axis.spines["right"].set_visible(False)


def save_overview_pages(rows, times):
    """전처리 핵심 항목 10개를 두 장의 종합 이미지로 저장합니다."""
    figure, axes = plt.subplots(3, 2, figsize=(16, 13), sharex=True)
    figure.suptitle("GT와 센서 전처리값 비교 1/2, 위치와 속력", fontsize=20, fontweight="bold")
    plot_pair(axes[0][0], times, rows, "gt_relative_x", "sensor_relative_x", "상대 X 위치", "m")
    plot_pair(axes[0][1], times, rows, "gt_relative_y", "sensor_relative_y", "상대 Y 위치", "m")
    plot_pair(axes[1][0], times, rows, "gt_position_x", "sensor_position_x", "MGeo X 위치", "m")
    plot_pair(axes[1][1], times, rows, "gt_position_y", "sensor_position_y", "MGeo Y 위치", "m")
    plot_pair(axes[2][0], times, rows, "gt_speed_mps", "sensor_speed_mps", "대상 차량 속력", "m/s")
    axes[2][1].plot(
        times,
        [row["position_error_m"] for row in rows],
        color="#c2410c",
        linewidth=1.5,
    )
    axes[2][1].set_title("MGeo 2차원 위치 오차", loc="left", fontsize=11, fontweight="bold")
    axes[2][1].set_ylabel("m")
    axes[2][1].grid(True, color="#d7d7d7", linewidth=0.7, alpha=0.8)
    axes[2][1].spines["top"].set_visible(False)
    axes[2][1].spines["right"].set_visible(False)
    for axis in axes[-1]:
        axis.set_xlabel("GT 시작 기준 경과 시간(초)")
    figure.tight_layout(rect=(0.03, 0.03, 0.99, 0.96))
    figure.savefig(PAGE_1_SVG_PATH, format="svg")
    figure.savefig(PAGE_1_PNG_PATH, format="png", dpi=180)
    plt.close(figure)

    figure, axes = plt.subplots(3, 2, figsize=(16, 13), sharex=True)
    figure.suptitle("GT와 센서 전처리값 비교 2/2, 방향과 식별", fontsize=20, fontweight="bold")
    plot_pair(axes[0][0], times, rows, "gt_heading_deg", "sensor_heading_deg", "대상 차량 진행 방향", "degree")
    plot_pair(
        axes[0][1],
        times,
        rows,
        "gt_ego_heading_deg",
        "sensor_ego_heading_deg",
        "자차 진행 방향",
        "degree",
    )
    axes[1][0].plot(
        times,
        [row["time_difference_ms"] for row in rows],
        color="#7c3aed",
        linewidth=1.5,
    )
    axes[1][0].set_title("GT와 센서 timestamp 차이", loc="left", fontsize=11, fontweight="bold")
    axes[1][0].set_ylabel("ms")
    axes[1][0].grid(True, color="#d7d7d7", linewidth=0.7, alpha=0.8)
    axes[1][0].spines["top"].set_visible(False)
    axes[1][0].spines["right"].set_visible(False)
    plot_category_pair(
        axes[1][1],
        times,
        rows,
        "gt_tracking_id",
        "sensor_tracking_id",
        "tracking_id",
    )
    plot_category_pair(
        axes[2][0],
        times,
        rows,
        "gt_lane_id",
        "sensor_lane_id",
        "lane_id",
    )
    axes[2][1].step(
        times,
        [int(row["lane_id_match"]) for row in rows],
        where="mid",
        color="#c2410c",
        linewidth=1.5,
    )
    axes[2][1].set_title("lane_id 일치 여부", loc="left", fontsize=11, fontweight="bold")
    axes[2][1].set_ylabel("일치=1")
    axes[2][1].set_yticks([0, 1])
    axes[2][1].grid(True, color="#d7d7d7", linewidth=0.7, alpha=0.8)
    axes[2][1].spines["top"].set_visible(False)
    axes[2][1].spines["right"].set_visible(False)
    for axis in axes[-1]:
        axis.set_xlabel("GT 시작 기준 경과 시간(초)")
    figure.tight_layout(rect=(0.03, 0.03, 0.99, 0.96))
    figure.savefig(PAGE_2_SVG_PATH, format="svg")
    figure.savefig(PAGE_2_PNG_PATH, format="png", dpi=180)
    plt.close(figure)


def save_graph(rows, timeline_start_ns):
    times = [
        (row["gt_timestamp_ns"] - timeline_start_ns) / 1e9
        for row in rows
    ]
    plt.rcParams["font.family"] = "Malgun Gothic"
    plt.rcParams["axes.unicode_minus"] = False
    figure, axes = plt.subplots(4, 2, figsize=(16, 15), sharex=True)
    figure.suptitle(
        "GT와 센서 전처리값 비교",
        x=0.065,
        y=0.985,
        ha="left",
        fontsize=20,
        fontweight="bold",
    )

    position_mae = statistics.mean(row["position_error_m"] for row in rows)
    lane_match_rate = statistics.mean(row["lane_id_match"] for row in rows) * 100
    subtitle = (
        f"상대 X MAE {mean_absolute_error(rows, 'relative_x_error_m'):.3f}m · "
        f"상대 Y MAE {mean_absolute_error(rows, 'relative_y_error_m'):.3f}m · "
        f"지도 위치 MAE {position_mae:.3f}m · "
        f"방향 MAE {mean_absolute_error(rows, 'heading_error_deg'):.2f}° · "
        f"자차 방향 MAE {mean_absolute_error(rows, 'ego_heading_error_deg'):.2f}° · "
        f"속력 MAE {mean_absolute_error(rows, 'speed_error_mps'):.3f}m/s · "
        f"차로 ID 일치율 {lane_match_rate:.1f}%"
    )
    figure.text(0.065, 0.945, subtitle, fontsize=10, color="#555555")

    plot_pair(axes[0][0], times, rows, "gt_relative_x", "sensor_relative_x", "상대 X 위치", "m")
    plot_pair(axes[0][1], times, rows, "gt_relative_y", "sensor_relative_y", "상대 Y 위치", "m")
    plot_pair(axes[1][0], times, rows, "gt_position_x", "sensor_position_x", "MGeo X 위치", "m")
    plot_pair(axes[1][1], times, rows, "gt_position_y", "sensor_position_y", "MGeo Y 위치", "m")
    plot_pair(axes[2][0], times, rows, "gt_heading_deg", "sensor_heading_deg", "진행 방향", "degree")
    plot_pair(
        axes[2][1],
        times,
        rows,
        "gt_ego_heading_deg",
        "sensor_ego_heading_deg",
        "자차 진행 방향",
        "degree",
    )
    plot_pair(
        axes[3][0],
        times,
        rows,
        "gt_speed_mps",
        "sensor_speed_mps",
        "대상 차량 속력",
        "m/s",
    )

    error_axis = axes[3][1]
    error_axis.plot(times, [row["position_error_m"] for row in rows], color="#c2410c", linewidth=1.5)
    error_axis.set_title("지도 위치 오차", loc="left", fontsize=11, fontweight="bold")
    error_axis.set_ylabel("m")
    error_axis.grid(True, color="#d7d7d7", linewidth=0.7, alpha=0.8)
    error_axis.spines["top"].set_visible(False)
    error_axis.spines["right"].set_visible(False)

    for axis in axes[-1]:
        axis.set_xlabel("GT 시작 기준 경과 시간(초)")
    figure.text(0.985, 0.012, f"비교 표본: {len(rows)}개", ha="right", fontsize=9, color="#666666")
    figure.tight_layout(rect=(0.04, 0.04, 0.99, 0.91))
    figure.savefig(SVG_PATH, format="svg")
    figure.savefig(PNG_PATH, format="png", dpi=180)
    plt.close(figure)
    save_item_graphs(rows, times)
    save_overview_pages(rows, times)


def main():
    gt_rows = load_jsonl(INPUT_DIR / "gt_observations.jsonl")
    sensor_rows = load_jsonl(INPUT_DIR / "sensor_observations.jsonl")
    pairs = match_by_timestamp(gt_rows, sensor_rows)
    if not pairs:
        raise RuntimeError("비교 가능한 GT와 센서 전처리값이 없습니다.")
    rows = make_comparison_rows(pairs)
    save_csv(rows)
    save_graph(rows, gt_rows[0]["timestamp_ns"])

    print(f"비교 표본: {len(rows)}개")
    print(f"상대 X MAE: {mean_absolute_error(rows, 'relative_x_error_m'):.3f}m")
    print(f"상대 Y MAE: {mean_absolute_error(rows, 'relative_y_error_m'):.3f}m")
    print(f"지도 위치 MAE: {statistics.mean(row['position_error_m'] for row in rows):.3f}m")
    print(f"방향 MAE: {mean_absolute_error(rows, 'heading_error_deg'):.2f}도")
    print(f"자차 방향 MAE: {mean_absolute_error(rows, 'ego_heading_error_deg'):.2f}도")
    print(f"속력 MAE: {mean_absolute_error(rows, 'speed_error_mps'):.3f}m/s")
    print("저장:", OUTPUT_DIR)


if __name__ == "__main__":
    main()
