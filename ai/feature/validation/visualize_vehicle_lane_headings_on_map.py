"""지도 위에 GT 차량 방향과 센서 추정 방향을 화살표로 표시합니다."""

import json
import math
import os
from pathlib import Path


FEATURE_DIR = Path(__file__).parents[1]
os.environ.setdefault("MPLCONFIGDIR", str(FEATURE_DIR / "output" / ".matplotlib"))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D


INPUT_DIR = FEATURE_DIR / "sample_data" / "preprocessed"
MAP_PATH = FEATURE_DIR / "sample_data" / "context" / "mgeo" / "link_set.json"
OUTPUT_DIR = FEATURE_DIR / "output" / "vehicle_lane_heading_difference_feature"
PNG_PATH = OUTPUT_DIR / "gt_sensor_headings_on_map.png"
SVG_PATH = OUTPUT_DIR / "gt_sensor_headings_on_map.svg"

MAX_MATCH_DIFFERENCE_NS = 120_000_000
ARROW_INTERVAL_SECONDS = 3.0
ARROW_LENGTH_M = 7.0
MAP_MARGIN_M = 8.0


def load_json(path):
    with open(path, "r", encoding="utf-8") as file:
        return json.load(file)


def load_jsonl(path):
    with open(path, "r", encoding="utf-8") as file:
        return [json.loads(line) for line in file if line.strip()]


def match_observations(gt_rows, sensor_rows):
    """센서 시각과 가장 가까운 GT 관측값을 연결합니다."""
    valid_gt = [row for row in gt_rows if row.get("heading_rad") is not None]
    matched = []

    for sensor in sensor_rows:
        if sensor.get("heading_rad") is None:
            continue
        gt = min(
            valid_gt,
            key=lambda row: abs(row["timestamp_ns"] - sensor["timestamp_ns"]),
        )
        difference_ns = abs(gt["timestamp_ns"] - sensor["timestamp_ns"])
        if difference_ns <= MAX_MATCH_DIFFERENCE_NS:
            matched.append((gt, sensor))
    return matched


def sample_by_time(matched):
    """화살표가 겹치지 않도록 일정 시간마다 한 쌍만 선택합니다."""
    selected = []
    next_timestamp = matched[0][0]["timestamp_ns"]
    interval_ns = int(ARROW_INTERVAL_SECONDS * 1_000_000_000)

    for pair in matched:
        if pair[0]["timestamp_ns"] >= next_timestamp:
            selected.append(pair)
            next_timestamp = pair[0]["timestamp_ns"] + interval_ns
    return selected


def draw_arrow(axis, row, color, marker):
    heading = row["heading_rad"]
    dx = math.cos(heading) * ARROW_LENGTH_M
    dy = math.sin(heading) * ARROW_LENGTH_M
    axis.arrow(
        row["position_x"],
        row["position_y"],
        dx,
        dy,
        width=0.10,
        head_width=0.95,
        head_length=1.25,
        length_includes_head=True,
        color=color,
        alpha=0.9,
        zorder=5,
    )
    axis.scatter(
        row["position_x"],
        row["position_y"],
        marker=marker,
        s=24,
        color=color,
        zorder=6,
    )


def draw_map(axis, links, bounds, used_lane_ids):
    """이번 관측에서 사용된 MGeo 중심선만 배경으로 표시합니다."""
    min_x, max_x, min_y, max_y = bounds
    for link in links:
        if str(link.get("idx")) not in used_lane_ids:
            continue
        points = link.get("points", [])
        if len(points) < 2:
            continue
        xs = [point[0] for point in points]
        ys = [point[1] for point in points]
        if max(xs) < min_x or min(xs) > max_x or max(ys) < min_y or min(ys) > max_y:
            continue
        axis.plot(xs, ys, color="#b8b8b8", linewidth=1.2, zorder=1)


def main():
    gt_rows = load_jsonl(INPUT_DIR / "gt_observations.jsonl")
    sensor_rows = load_jsonl(INPUT_DIR / "sensor_observations.jsonl")
    matched = match_observations(gt_rows, sensor_rows)
    if not matched:
        raise ValueError("같은 시각으로 연결할 수 있는 GT와 센서 방향이 없습니다.")

    selected = sample_by_time(matched)
    gt_x = [pair[0]["position_x"] for pair in matched]
    gt_y = [pair[0]["position_y"] for pair in matched]
    sensor_x = [pair[1]["position_x"] for pair in matched]
    sensor_y = [pair[1]["position_y"] for pair in matched]
    all_x = gt_x + sensor_x
    all_y = gt_y + sensor_y
    bounds = (
        min(all_x) - MAP_MARGIN_M,
        max(all_x) + MAP_MARGIN_M,
        min(all_y) - MAP_MARGIN_M,
        max(all_y) + MAP_MARGIN_M,
    )

    plt.rcParams["font.family"] = ["Malgun Gothic", "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False
    figure, axis = plt.subplots(figsize=(13, 11))
    figure.subplots_adjust(top=0.90, bottom=0.09, left=0.09, right=0.97)

    used_lane_ids = {
        str(row.get("lane_id"))
        for pair in matched
        for row in pair
        if row.get("lane_id") is not None
    }
    draw_map(axis, load_json(MAP_PATH), bounds, used_lane_ids)
    axis.plot(gt_x, gt_y, color="#3366cc", linewidth=1.5, alpha=0.65, zorder=2)
    axis.plot(sensor_x, sensor_y, color="#39752d", linewidth=1.3, alpha=0.65, zorder=3)

    start_timestamp = matched[0][0]["timestamp_ns"]
    for index, (gt, sensor) in enumerate(selected):
        draw_arrow(axis, gt, "#3366cc", "o")
        draw_arrow(axis, sensor, "#39752d", "s")
        elapsed_seconds = (gt["timestamp_ns"] - start_timestamp) / 1_000_000_000
        if index % 2 == 0:
            axis.annotate(
                f"{elapsed_seconds:.0f}s",
                (gt["position_x"], gt["position_y"]),
                xytext=(5, 5),
                textcoords="offset points",
                fontsize=8,
                color="#444444",
                zorder=6,
            )

    legend_items = [
        Line2D([0], [0], color="#b8b8b8", linewidth=1.5, label="MGeo 차선 중심선"),
        Line2D([0], [0], color="#3366cc", marker="o", linewidth=2, label="GT 차체 방향"),
        Line2D([0], [0], color="#39752d", marker="s", linewidth=2, label="센서 위치 기반 이동 방향"),
    ]
    axis.legend(handles=legend_items, loc="best")
    axis.set_title("지도 위 GT 차체 방향과 센서 추정 방향", fontsize=18, fontweight="bold", pad=16)
    axis.set_xlabel("MGeo X 위치 (m)")
    axis.set_ylabel("MGeo Y 위치 (m)")
    axis.set_xlim(bounds[0], bounds[1])
    axis.set_ylim(bounds[2], bounds[3])
    axis.set_aspect("equal", adjustable="box")
    axis.grid(True, color="#dddddd", linewidth=0.7, alpha=0.7)

    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
    figure.savefig(PNG_PATH, dpi=180)
    figure.savefig(SVG_PATH)
    plt.close(figure)
    print(f"표시한 화살표 쌍: {len(selected)}개")
    print(f"저장: {PNG_PATH}")
    print(f"저장: {SVG_PATH}")


if __name__ == "__main__":
    main()
