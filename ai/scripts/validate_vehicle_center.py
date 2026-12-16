"""Replay LiDAR associations and validate center correction on a locked GT split."""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np


AI_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(AI_ROOT / "src"))

from eagleeye_ai.evaluation import GroundTruthMapping, interpolate_ground_truth
from eagleeye_ai.fusion_mapping import (
    estimate_vehicle_center,
    load_vehicle_center_calibrations,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sample_dir", type=Path)
    parser.add_argument("--associations", type=Path, required=True)
    parser.add_argument(
        "--calibration",
        type=Path,
        default=AI_ROOT / "configs" / "fusion_mapping" / "vehicle_center_calibration.json",
    )
    parser.add_argument(
        "--split",
        type=Path,
        default=AI_ROOT / "data_catalog" / "splits" / "sample_data-center-v1.json",
    )
    parser.add_argument("--output-dir", type=Path, default=AI_ROOT / "runs" / "story155")
    parser.add_argument("--mae-threshold-m", type=float, default=0.25)
    return parser.parse_args()


def _read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(encoding="utf-8-sig", newline="") as source:
        return list(csv.DictReader(source))


def _surface_value(row: dict[str, str], axis: str) -> float:
    explicit = row.get(f"surface_relative_{axis}")
    if explicit not in (None, ""):
        return float(explicit)
    legacy = row.get(f"relative_{axis}")
    if legacy in (None, ""):
        raise ValueError(f"association row has no LiDAR surface {axis} field")
    return float(legacy)


def main() -> int:
    args = parse_args()
    if args.mae_threshold_m <= 0:
        raise SystemExit("--mae-threshold-m must be positive")
    calibrations = load_vehicle_center_calibrations(args.calibration)
    split = json.loads(args.split.read_text(encoding="utf-8"))
    if split["split_id"] != calibrations.split_id:
        raise ValueError("calibration and validation split IDs do not match")

    sample_meta = json.loads(
        (args.sample_dir / "context" / "meta.json").read_text(encoding="utf-8")
    )
    vehicle_profile = sample_meta["vehicle_model"]["suspect"]
    associations = [
        row
        for row in _read_csv(args.associations)
        if row["lidar_matched"].lower() == "true"
    ]
    associations.sort(key=lambda row: int(row["timestamp_ns"]))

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

    validation_start = int(split["validation"]["row_start_inclusive"])
    validation_end = split["validation"]["row_end_exclusive"]
    validation_rows = associations[validation_start:validation_end]
    output_rows = []
    for row in validation_rows:
        timestamp_ns = int(row["timestamp_ns"])
        gt = interpolate_ground_truth(ground_truth, timestamp_ns)
        if gt is None:
            continue
        estimate = estimate_vehicle_center(
            (
                _surface_value(row, "x"),
                _surface_value(row, "y"),
                _surface_value(row, "z"),
            ),
            point_count=int(row["point_count"]),
            range_std_m=float(row["range_std_m"]),
            association_confidence=float(row["confidence"]),
            calibrations=calibrations,
            vehicle_profile=vehicle_profile,
        )
        error_m = math.hypot(
            estimate.center_x - gt.value.relative_x,
            estimate.center_y - gt.value.relative_y,
        )
        output_rows.append(
            {
                "timestamp_ns": timestamp_ns,
                "track_id": int(row["track_id"]),
                "surface_relative_x": _surface_value(row, "x"),
                "surface_relative_y": _surface_value(row, "y"),
                "center_relative_x": estimate.center_x,
                "center_relative_y": estimate.center_y,
                "gt_relative_x": gt.value.relative_x,
                "gt_relative_y": gt.value.relative_y,
                "relative_position_error_m": error_m,
                "center_confidence": estimate.confidence,
                "center_reasons": "|".join(estimate.reasons),
                "calibration_version": estimate.calibration_version,
            }
        )

    errors = [row["relative_position_error_m"] for row in output_rows]
    mae = float(np.mean(errors)) if errors else None
    p95 = float(np.percentile(errors, 95)) if errors else None
    passed = mae is not None and mae <= args.mae_threshold_m
    summary = {
        "calibration_version": calibrations.version,
        "calibration_source": calibrations.source,
        "split_id": calibrations.split_id,
        "calibration_row_count": validation_start,
        "validation_candidate_count": len(validation_rows),
        "validation_matched_gt_count": len(output_rows),
        "relative_position_mae_m": mae,
        "relative_position_p95_m": p95,
        "mae_threshold_m": args.mae_threshold_m,
        "passed": passed,
    }
    args.output_dir.mkdir(parents=True, exist_ok=True)
    rows_path = args.output_dir / "vehicle_center_validation.csv"
    summary_path = args.output_dir / "summary.json"
    with rows_path.open("w", encoding="utf-8-sig", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(output_rows[0]) if output_rows else [])
        if output_rows:
            writer.writeheader()
            writer.writerows(output_rows)
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    print(f"rows={rows_path.resolve()}")
    print(f"summary={summary_path.resolve()}")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
