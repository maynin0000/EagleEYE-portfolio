"""Compare one run's sensor observations against its GT and plot the d time series.

Diagnostic only. The lane assignment here is NOT part of the preprocessing pipeline:
the pipeline does not yet produce lane_id, so this script assigns one locally to show
what `d` would look like. GT is used for comparison, never as model input.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import statistics
import sys
from pathlib import Path


AI_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(AI_ROOT / "src"))
sys.path.insert(0, str(AI_ROOT / "feature"))

from runtime.lane_center_deviation_calculator import LaneCenterDeviationCalculator
from runtime.velocity_acceleration_utils import interpolate, wrap_angle

from eagleeye_ai.fusion_mapping.lane_assignment import (
    LaneAssignmentPolicy,
    assign_lane,
    segments_from_mgeo,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", required=True, type=Path, help="수집 run 디렉터리")
    parser.add_argument("--observations", required=True, type=Path, help="sensor_observations.jsonl")
    parser.add_argument("--output-dir", required=True, type=Path)
    parser.add_argument("--max-lane-distance-m", type=float, default=4.0)
    parser.add_argument("--no-plot", action="store_true", help="그림 없이 CSV/JSON만 생성한다")
    return parser.parse_args()


def read_json(path: Path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def load_gt(run: Path) -> list[dict]:
    """GT rows on the same epoch clock as the sensors, sorted and de-duplicated."""

    samples = []
    previous = None
    with (run / "target_gt" / "gt.csv").open(encoding="utf-8-sig", newline="") as source:
        for row in csv.DictReader(source):
            timestamp_ns = int(row["t_sim_us"]) * 1000
            if previous is not None and timestamp_ns <= previous:
                continue
            previous = timestamp_ns
            samples.append({
                "timestamp_ns": timestamp_ns,
                "x": float(row["sus_x"]),
                "y": float(row["sus_y"]),
                "yaw": math.radians(float(row["sus_yaw"])),
                "speed": float(row["sus_speed_kph"]) / 3.6,
                "lane_id": row["sus_link"] or None,
            })
    if not samples:
        raise SystemExit(f"no usable GT rows in {run}")
    return samples


def nearest_gt_lane(samples: list[dict], timestamp_ns: int) -> str | None:
    """Lane identity is a step function, so it is looked up, never interpolated."""

    best = min(samples, key=lambda sample: abs(sample["timestamp_ns"] - timestamp_ns))
    return best["lane_id"]


def deviation(calculator: LaneCenterDeviationCalculator, lane_id, x, y, timestamp_ns):
    """Run the shared deviation formula with confidence forced HIGH for diagnosis."""

    if lane_id is None or x is None or y is None:
        return None
    result = calculator.calculate({
        "timestamp_ns": timestamp_ns,
        "tracking_id": "diagnostic",
        "lane_id": lane_id,
        "position_x": x,
        "position_y": y,
        "valid": True,
        "confidence": "HIGH",
    })
    return result["deviation_m"] if result["valid"] else None


def summarize(values: list[float]) -> dict | None:
    finite = [value for value in values if value is not None and math.isfinite(value)]
    if not finite:
        return None
    absolute = sorted(abs(value) for value in finite)
    return {
        "count": len(absolute),
        "mae": statistics.fmean(absolute),
        "p95": absolute[min(len(absolute) - 1, round(0.95 * (len(absolute) - 1)))],
        "max": absolute[-1],
    }


def build_rows(run: Path, observations: list[dict], policy: LaneAssignmentPolicy) -> list[dict]:
    links = read_json(run / "context" / "mgeo" / "link_set.json")
    calculator = LaneCenterDeviationCalculator(links)
    segments = segments_from_mgeo(links)
    gt_samples = load_gt(run)
    start_ns = observations[0]["timestamp_ns"]

    rows = []
    previous_lane_id = None
    for observation in observations:
        timestamp_ns = observation["timestamp_ns"]
        truth = interpolate(gt_samples, timestamp_ns, ["x", "y", "yaw", "speed"], angle_name="yaw")
        sensor_x = observation["position_x"]
        sensor_y = observation["position_y"]
        sensor_heading = observation["heading_rad"]

        match = None
        if sensor_x is not None and sensor_y is not None:
            match = assign_lane(
                sensor_x,
                sensor_y,
                segments,
                heading_rad=sensor_heading,
                previous_lane_id=previous_lane_id,
                policy=policy,
            )
            if match.lane_id is not None:
                previous_lane_id = match.lane_id

        gt_lane_id = nearest_gt_lane(gt_samples, timestamp_ns)
        sensor_lane_id = match.lane_id if match else None
        row = {
            "timestamp_ns": timestamp_ns,
            "elapsed_s": (timestamp_ns - start_ns) / 1e9,
            "tracking_id": observation["tracking_id"],
            "confidence": observation["confidence"],
            "position_confidence": observation["position_confidence"],
            "tracking_status": observation["tracking_status"],
            "lidar_matched": observation["lidar_matched"],
            "sensor_x": sensor_x,
            "sensor_y": sensor_y,
            "sensor_heading_rad": sensor_heading,
            "sensor_speed_mps": observation["speed_mps"],
            "sensor_lane_id": sensor_lane_id,
            "sensor_lane_distance_m": match.distance_m if match else None,
            "sensor_lane_reason": match.reason if match else "POSITION_MISSING",
            "gt_x": truth["x"] if truth else None,
            "gt_y": truth["y"] if truth else None,
            "gt_heading_rad": truth["yaw"] if truth else None,
            "gt_speed_mps": truth["speed"] if truth else None,
            "gt_lane_id": gt_lane_id,
        }
        row["position_error_m"] = (
            math.hypot(sensor_x - truth["x"], sensor_y - truth["y"])
            if truth and sensor_x is not None and sensor_y is not None
            else None
        )
        row["heading_error_rad"] = (
            wrap_angle(sensor_heading - truth["yaw"])
            if truth and sensor_heading is not None
            else None
        )
        row["speed_error_mps"] = (
            observation["speed_mps"] - truth["speed"]
            if truth and observation["speed_mps"] is not None
            else None
        )
        row["lane_agrees"] = (
            None if sensor_lane_id is None or gt_lane_id is None else sensor_lane_id == gt_lane_id
        )
        row["sensor_d_m"] = deviation(calculator, sensor_lane_id, sensor_x, sensor_y, timestamp_ns)
        row["gt_d_m"] = deviation(
            calculator, gt_lane_id, truth["x"] if truth else None, truth["y"] if truth else None, timestamp_ns
        )
        row["d_error_m"] = (
            row["sensor_d_m"] - row["gt_d_m"]
            if row["sensor_d_m"] is not None and row["gt_d_m"] is not None
            else None
        )
        rows.append(row)
    return rows


def build_report(run: Path, rows: list[dict]) -> dict:
    compared = [row for row in rows if row["gt_x"] is not None]
    lane_checked = [row for row in rows if row["lane_agrees"] is not None]
    return {
        "run_id": run.name,
        "observations": len(rows),
        "compared_against_gt": len(compared),
        "blockers": {
            "pipeline_lane_id_missing": True,
            "high_confidence_observations": sum(row["confidence"] == "HIGH" for row in rows),
            "low_confidence_observations": sum(row["confidence"] == "LOW" for row in rows),
            "note": "confidence LOW 와 lane_id 없음은 둘 다 FeatureSampleCalculator 가 샘플을 버리는 조건이다",
        },
        "position_error_m": summarize([row["position_error_m"] for row in compared]),
        "heading_error_rad": summarize([row["heading_error_rad"] for row in compared]),
        "speed_error_mps": summarize([row["speed_error_mps"] for row in compared]),
        "d_error_m": summarize([row["d_error_m"] for row in compared]),
        "diagnostic_lane": {
            "assigned": sum(row["sensor_lane_id"] is not None for row in rows),
            "agreement_rate": (
                sum(row["lane_agrees"] for row in lane_checked) / len(lane_checked)
                if lane_checked else None
            ),
            "sensor_lane_ids": sorted({row["sensor_lane_id"] for row in rows if row["sensor_lane_id"]}),
            "gt_lane_ids": sorted({row["gt_lane_id"] for row in rows if row["gt_lane_id"]}),
        },
        "caveats": [
            "Lane assignment is diagnostic; the preprocessing pipeline does not emit lane_id yet",
            "GT is comparison only and never enters model input",
            "One run is not evidence about the other runs",
        ],
    }


def plot(rows: list[dict], report: dict, path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    time = [row["elapsed_s"] for row in rows]

    def series(name):
        return [row[name] if row[name] is not None else float("nan") for row in rows]

    figure, axes = plt.subplots(5, 1, figsize=(13, 13), sharex=True)
    figure.suptitle(f"sensor vs GT — {report['run_id']}", fontsize=13)

    axes[0].plot(time, series("gt_d_m"), label="GT d", linewidth=1.8)
    axes[0].plot(time, series("sensor_d_m"), label="sensor d (diagnostic lane)", linewidth=1.2)
    axes[0].axhline(0, color="gray", linewidth=0.6)
    axes[0].set_ylabel("d  [m]")
    axes[0].set_title("lane centre deviation — left of lane direction is positive")
    axes[0].legend(loc="upper right", fontsize=8)

    axes[1].plot(time, series("d_error_m"), color="tab:red", linewidth=1.0)
    axes[1].axhline(0, color="gray", linewidth=0.6)
    axes[1].set_ylabel("d error  [m]")

    axes[2].plot(time, series("position_error_m"), color="tab:purple", linewidth=1.0)
    axes[2].set_ylabel("position\nerror  [m]")

    axes[3].plot(time, series("gt_speed_mps"), label="GT", linewidth=1.8)
    axes[3].plot(time, series("sensor_speed_mps"), label="sensor", linewidth=1.2)
    axes[3].set_ylabel("speed  [m/s]")
    axes[3].legend(loc="lower right", fontsize=8)

    lanes = sorted({row["gt_lane_id"] for row in rows if row["gt_lane_id"]}
                   | {row["sensor_lane_id"] for row in rows if row["sensor_lane_id"]})
    index = {lane: position for position, lane in enumerate(lanes)}
    axes[4].plot(time, [index.get(row["gt_lane_id"], float("nan")) for row in rows],
                 label="GT lane", linewidth=2.5)
    axes[4].plot(time, [index.get(row["sensor_lane_id"], float("nan")) for row in rows],
                 label="sensor lane", linewidth=1.2, linestyle="--")
    axes[4].set_yticks(range(len(lanes)))
    axes[4].set_yticklabels(lanes, fontsize=7)
    axes[4].set_ylabel("lane_id")
    axes[4].set_xlabel("elapsed  [s]")
    axes[4].legend(loc="upper right", fontsize=8)

    for axis in axes:
        axis.grid(alpha=0.25)
    figure.tight_layout()
    for suffix in (".png", ".svg"):
        figure.savefig(path.with_suffix(suffix), dpi=140)
    plt.close(figure)


def main() -> int:
    args = parse_args()
    observations = [json.loads(line) for line in args.observations.read_text(encoding="utf-8").splitlines() if line.strip()]
    if not observations:
        raise SystemExit(f"no observations in {args.observations}")
    policy = LaneAssignmentPolicy(max_distance_m=args.max_lane_distance_m)
    rows = build_rows(args.run, observations, policy)
    report = build_report(args.run, rows)

    args.output_dir.mkdir(parents=True, exist_ok=True)
    with (args.output_dir / "comparison.csv").open("w", encoding="utf-8-sig", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (args.output_dir / "report.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")
    if not args.no_plot:
        plot(rows, report, args.output_dir / "timeseries")
    print(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    print(f"output={args.output_dir.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
