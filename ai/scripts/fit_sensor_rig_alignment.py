"""Fit shared Camera-LiDAR rig yaw on a locked split and score holdout runs."""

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

from eagleeye_ai.evaluation import (
    apply_radial_offset,
    correct_surface_yaw,
    fit_constant_radial_offset,
    fit_rig_alignment,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--analysis-dir",
        type=Path,
        default=AI_ROOT / "runs" / "s04-spatial-alignment" / "full-13",
    )
    parser.add_argument(
        "--split",
        type=Path,
        default=AI_ROOT / "data_catalog" / "splits" / "development-alignment-v1.json",
    )
    parser.add_argument(
        "--center-calibration",
        type=Path,
        default=AI_ROOT / "configs" / "fusion_mapping" / "vehicle_center_calibration.json",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=AI_ROOT / "runs" / "s04-spatial-alignment" / "fit-v1",
    )
    return parser.parse_args()


def _read_rows(path: Path) -> list[dict[str, str]]:
    with path.open(encoding="utf-8-sig", newline="") as source:
        return list(csv.DictReader(source))


def _pairs(rows):
    return [
        (
            (float(row["surface_x"]), float(row["surface_y"])),
            (float(row["gt_x"]), float(row["gt_y"])),
        )
        for row in rows
    ]


def _stats(values) -> dict[str, float]:
    data = np.asarray(values, dtype=np.float64)
    return {
        "count": int(data.size),
        "mae": float(np.mean(data)),
        "p95": float(np.percentile(data, 95)),
        "max": float(np.max(data)),
    }


def _evaluate(rows, *, sensor_origin, radial_only_offset, yaw_rad, rig_offset):
    current_errors = []
    radial_only_errors = []
    corrected_errors = []
    corrected_tangential = []
    for row in rows:
        surface = (float(row["surface_x"]), float(row["surface_y"]))
        truth = (float(row["gt_x"]), float(row["gt_y"]))
        current = (float(row["center_x"]), float(row["center_y"]))
        radial_only = apply_radial_offset(surface, radial_only_offset)
        corrected_surface = correct_surface_yaw(surface, sensor_origin, yaw_rad)
        corrected = apply_radial_offset(corrected_surface, rig_offset)
        current_errors.append(math.dist(current, truth))
        radial_only_errors.append(math.dist(radial_only, truth))
        corrected_errors.append(math.dist(corrected, truth))
        distance = math.hypot(*corrected_surface)
        tangent = (-corrected_surface[1] / distance, corrected_surface[0] / distance)
        corrected_tangential.append(
            (corrected[0] - truth[0]) * tangent[0]
            + (corrected[1] - truth[1]) * tangent[1]
        )
    return {
        "current": _stats(current_errors),
        "radial_only": _stats(radial_only_errors),
        "rig_yaw_and_radial": _stats(corrected_errors),
        "corrected_tangential_mean_m": float(np.mean(corrected_tangential)),
        "corrected_tangential_p95_abs_m": float(
            np.percentile(np.abs(corrected_tangential), 95)
        ),
    }


def main() -> int:
    args = parse_args()
    split = json.loads(args.split.read_text(encoding="utf-8"))
    center_config = json.loads(args.center_calibration.read_text(encoding="utf-8"))
    all_run_ids = split["calibration_runs"] + split["validation_runs"]
    rows_by_run = {
        run_id: _read_rows(args.analysis_dir / run_id / "alignment_residuals.csv")
        for run_id in all_run_ids
    }
    calibration_rows = [
        row for run_id in split["calibration_runs"] for row in rows_by_run[run_id]
    ]
    validation_rows = [
        row for run_id in split["validation_runs"] for row in rows_by_run[run_id]
    ]
    first_summary = json.loads(
        (args.analysis_dir / all_run_ids[0] / "summary.json").read_text(encoding="utf-8")
    )
    lidar_position = first_summary["sensor_declarations"]["lidar_pose_from_sensors"][
        "position_m"
    ]
    sensor_origin = (float(lidar_position["x"]), float(lidar_position["y"]))
    calibration_pairs = _pairs(calibration_rows)
    radial_only_offset = fit_constant_radial_offset(calibration_pairs)
    fitted = fit_rig_alignment(
        calibration_pairs,
        sensor_origin_xy=sensor_origin,
        yaw_min_rad=math.radians(-3.0),
        yaw_max_rad=math.radians(3.0),
        yaw_step_rad=math.radians(0.001),
    )

    profile_name = center_config["default_profile"]
    vehicle_length = float(center_config["profiles"][profile_name]["length_m"])
    result = {
        "calibration_version_candidate": "morai-rig-center-v2.0.0-candidate",
        "split_id": split["split_id"],
        "calibration_runs": split["calibration_runs"],
        "validation_runs": split["validation_runs"],
        "calibration_observation_count": len(calibration_rows),
        "validation_observation_count": len(validation_rows),
        "sensor_origin_m": {"x": sensor_origin[0], "y": sensor_origin[1]},
        "fit": {
            "rig_yaw_correction_deg": math.degrees(fitted.yaw_correction_rad),
            "radial_center_offset_m": fitted.radial_offset_m,
            "radial_center_offset_scale_of_half_length": fitted.radial_offset_m
            / (vehicle_length / 2.0),
            "calibration_fit_mae_m": fitted.mae_m,
            "calibration_fit_rmse_m": fitted.rmse_m,
            "radial_only_offset_m": radial_only_offset,
        },
        "aggregate": {
            "calibration": _evaluate(
                calibration_rows,
                sensor_origin=sensor_origin,
                radial_only_offset=radial_only_offset,
                yaw_rad=fitted.yaw_correction_rad,
                rig_offset=fitted.radial_offset_m,
            ),
            "validation": _evaluate(
                validation_rows,
                sensor_origin=sensor_origin,
                radial_only_offset=radial_only_offset,
                yaw_rad=fitted.yaw_correction_rad,
                rig_offset=fitted.radial_offset_m,
            ),
        },
        "per_run": {
            run_id: _evaluate(
                rows,
                sensor_origin=sensor_origin,
                radial_only_offset=radial_only_offset,
                yaw_rad=fitted.yaw_correction_rad,
                rig_offset=fitted.radial_offset_m,
            )
            for run_id, rows in rows_by_run.items()
        },
        "adoption_warning": "Candidate is fitted on development data. Apply only after holdout review and rerun the full estimator; final confirmation requires new independent MORAI runs.",
    }
    args.output_dir.mkdir(parents=True, exist_ok=True)
    (args.output_dir / "fit_summary.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
