"""Compare sample sensor mapping outputs with evaluation-only ground truth."""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys
from pathlib import Path
from time import perf_counter_ns

AI_ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault("MPLCONFIGDIR", str(AI_ROOT / "runs" / ".matplotlib"))

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt


sys.path.insert(0, str(AI_ROOT / "src"))

from eagleeye_ai.evaluation import (
    EstimatedMapping,
    GroundTruthMapping,
    error_rows,
    match_and_measure,
    summarize_mapping_errors,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sample_dir", type=Path)
    parser.add_argument("--associations", type=Path, default=AI_ROOT / "runs" / "story108" / "lidar_vehicle_associations.csv")
    parser.add_argument("--states", type=Path, default=AI_ROOT / "runs" / "story110" / "vehicle_states.csv")
    parser.add_argument("--output-dir", type=Path, default=AI_ROOT / "runs" / "story109")
    return parser.parse_args()


def _read_csv(path: Path):
    with path.open(encoding="utf-8-sig", newline="") as source:
        return list(csv.DictReader(source))


def _save_graph(rows, path: Path) -> None:
    if not rows:
        return
    start_ns = rows[0]["estimated_timestamp_ns"]
    seconds = [(row["estimated_timestamp_ns"] - start_ns) / 1_000_000_000 for row in rows]
    figure, axes = plt.subplots(4, 1, figsize=(10, 10), sharex=True)
    series = (
        ("relative_position_error_m", "Relative position error (m)"),
        ("map_position_error_m", "Map position error (m)"),
        ("speed_error_mps", "Speed error (m/s)"),
        ("nearest_gt_delta_ms", "Nearest raw GT delta (ms)"),
    )
    for axis, (field, label) in zip(axes, series, strict=True):
        axis.plot(seconds, [abs(row[field]) for row in rows], marker="o", linewidth=1.5)
        axis.set_ylabel(label)
        axis.grid(alpha=0.3)
    axes[-1].set_xlabel("Elapsed time (s)")
    figure.tight_layout()
    figure.savefig(path, dpi=160)
    plt.close(figure)


def main() -> int:
    args = parse_args()
    associations = {(int(row["timestamp_ns"]), int(row["track_id"])): row for row in _read_csv(args.associations)}
    estimates = []
    for state in _read_csv(args.states):
        if state.get("velocity_valid", "true").lower() != "true":
            continue
        if state.get("position_x") in (None, "") or state.get("velocity_x") in (None, ""):
            continue
        timestamp_ns = int(state["timestamp_ns"])
        association = associations.get((
            int(state.get("source_timestamp_ns") or timestamp_ns),
            int(state.get("camera_track_id") or state["track_id"]),
        ))
        fixed_rate_state = bool(state.get("source_timestamp_ns"))
        if fixed_rate_state:
            matched = state.get("relative_x") not in (None, "") and state.get("relative_y") not in (None, "")
        else:
            matched = association is not None and association["lidar_matched"].lower() == "true"
        if not matched:
            continue
        estimates.append(
            EstimatedMapping(
                timestamp_ns=timestamp_ns,
                track_id=int(state["track_id"]),
                relative_x=float(state["relative_x"] if state.get("relative_x") not in (None, "") else association["center_relative_x"]),
                relative_y=float(state["relative_y"] if state.get("relative_y") not in (None, "") else association["center_relative_y"]),
                position_x=float(state["position_x"]),
                position_y=float(state["position_y"]),
                velocity_x=float(state["velocity_x"]),
                velocity_y=float(state["velocity_y"]),
                heading_rad=(
                    float(state["heading_rad"])
                    if state.get("heading_valid", "false").lower() == "true"
                    and state.get("heading_rad") not in (None, "")
                    else None
                ),
                heading_valid=state.get("heading_valid", "false").lower() == "true",
            )
        )

    ground_truth = []
    for row in _read_csv(args.sample_dir / "target_gt" / "gt.csv"):
        ground_truth.append(
            GroundTruthMapping(
                timestamp_ns=int(row["t_sim_us"]) * 1000,
                relative_x=float(row["rel_x"]),
                relative_y=float(row["rel_y"]),
                position_x=float(row["sus_x"]),
                position_y=float(row["sus_y"]),
                velocity_x=float(row["sus_vx"]) / 3.6,
                velocity_y=float(row["sus_vy"]) / 3.6,
                heading_rad=math.radians(float(row["sus_yaw"])),
            )
        )

    evaluation_started_ns = perf_counter_ns()
    errors = match_and_measure(estimates, ground_truth)
    summary = summarize_mapping_errors(
        errors,
        estimate_count=len(estimates),
        estimate_timestamps_ns=(estimate.timestamp_ns for estimate in estimates),
    )
    evaluation_elapsed_ms = (perf_counter_ns() - evaluation_started_ns) / 1_000_000
    summary["evaluation_processing_ms"] = {
        "total": evaluation_elapsed_ms,
        "per_estimate": evaluation_elapsed_ms / len(estimates) if estimates else None,
    }
    args.output_dir.mkdir(parents=True, exist_ok=True)
    errors_path = args.output_dir / "mapping_errors.csv"
    failures_path = args.output_dir / "failure_cases.csv"
    summary_path = args.output_dir / "summary.json"
    graph_path = args.output_dir / "mapping_errors.png"
    rows = error_rows(errors)
    with errors_path.open("w", encoding="utf-8-sig", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]) if rows else [])
        if rows:
            writer.writeheader()
            writer.writerows(rows)
    association_by_timestamp = {
        timestamp_ns: row for (timestamp_ns, _track_id), row in associations.items()
    }

    def camera_reference(timestamp_ns):
        association = association_by_timestamp.get(timestamp_ns, {})
        camera_delta_ms = association.get("camera_delta_ms")
        camera_timestamp_ns = (
            timestamp_ns + round(float(camera_delta_ms) * 1_000_000)
            if camera_delta_ms not in (None, "")
            else None
        )
        return camera_timestamp_ns, (
            f"target_measurements/camera-4.bin@{camera_timestamp_ns}"
            if camera_timestamp_ns is not None
            else None
        )

    failure_rows = []
    metric_fields = {
        "relative_position_error_m": "relative_position_m",
        "map_position_error_m": "map_position_m",
        "speed_error_mps": "speed_mps",
        "heading_error_rad": "heading_rad",
    }
    for row in rows:
        reasons = [
            field
            for field, summary_key in metric_fields.items()
            if row[field] is not None
            and summary[summary_key] is not None
            and row[field] >= summary[summary_key]["p95"]
        ]
        if not reasons:
            continue
        timestamp_ns = int(row["estimated_timestamp_ns"])
        camera_timestamp_ns, source_frame = camera_reference(timestamp_ns)
        failure_rows.append(
            {
                **row,
                "failure_reasons": ",".join(reasons),
                "camera_timestamp_ns": camera_timestamp_ns,
                "source_frame": source_frame,
            }
        )
    matched_timestamps = {row["estimated_timestamp_ns"] for row in rows}
    for estimate in estimates:
        if estimate.timestamp_ns in matched_timestamps:
            continue
        camera_timestamp_ns, source_frame = camera_reference(estimate.timestamp_ns)
        failure_rows.append(
            {
                "estimated_timestamp_ns": estimate.timestamp_ns,
                "gt_timestamp_ns": None,
                "nearest_gt_timestamp_ns": None,
                "nearest_gt_delta_ms": None,
                "interpolation_span_ms": None,
                "track_id": estimate.track_id,
                "relative_position_error_m": None,
                "map_position_error_m": None,
                "speed_error_mps": None,
                "heading_error_rad": None,
                "failure_reasons": "GT_INTERPOLATION_UNAVAILABLE",
                "camera_timestamp_ns": camera_timestamp_ns,
                "source_frame": source_frame,
            }
        )
    with failures_path.open("w", encoding="utf-8-sig", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(failure_rows[0]) if failure_rows else [])
        if failure_rows:
            writer.writeheader()
            writer.writerows(failure_rows)
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    _save_graph(rows, graph_path)
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    print(f"errors={errors_path.resolve()}")
    print(f"failures={failures_path.resolve()}")
    print(f"summary={summary_path.resolve()}")
    print(f"graph={graph_path.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
