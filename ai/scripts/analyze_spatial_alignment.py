"""Decompose LiDAR-to-GT spatial bias without changing estimator settings."""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from dataclasses import asdict
from pathlib import Path

import numpy as np


AI_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(AI_ROOT / "src"))

from eagleeye_ai.evaluation import (
    GroundTruthMapping,
    apply_radial_offset,
    decompose_alignment_residual,
    fit_constant_radial_offset,
    interpolate_ground_truth,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sample_dir", type=Path)
    parser.add_argument("--associations", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--time-shift-min-ms", type=int, default=-500)
    parser.add_argument("--time-shift-max-ms", type=int, default=500)
    parser.add_argument("--time-shift-step-ms", type=int, default=20)
    return parser.parse_args()


def _read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(encoding="utf-8-sig", newline="") as source:
        return list(csv.DictReader(source))


def _surface_xy(row: dict[str, str]) -> tuple[float, float]:
    x = row.get("surface_relative_x") or row.get("relative_x")
    y = row.get("surface_relative_y") or row.get("relative_y")
    if x in (None, "") or y in (None, ""):
        raise ValueError("matched association has no surface coordinates")
    return float(x), float(y)


def _center_xy(row: dict[str, str]) -> tuple[float, float]:
    x = row.get("center_relative_x")
    y = row.get("center_relative_y")
    if x not in (None, "") and y not in (None, ""):
        return float(x), float(y)
    return _surface_xy(row)


def _load_gt(sample_dir: Path) -> tuple[GroundTruthMapping, ...]:
    rows = []
    for row in _read_csv(sample_dir / "target_gt" / "gt.csv"):
        rows.append(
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
    if len(rows) != len({row.timestamp_ns for row in rows}):
        raise ValueError("GT timestamps must be unique")
    return tuple(rows)


def _stats(values) -> dict[str, float] | None:
    data = np.asarray(list(values), dtype=np.float64)
    if data.size == 0:
        return None
    return {
        "count": int(data.size),
        "mean": float(np.mean(data)),
        "median": float(np.median(data)),
        "p95_abs": float(np.percentile(np.abs(data), 95)),
        "max_abs": float(np.max(np.abs(data))),
    }


def _error_stats(values) -> dict[str, float] | None:
    data = np.asarray(list(values), dtype=np.float64)
    if data.size == 0:
        return None
    return {
        "count": int(data.size),
        "mae": float(np.mean(data)),
        "median": float(np.median(data)),
        "p95": float(np.percentile(data, 95)),
        "max": float(np.max(data)),
    }


def _sensor_declarations(sample_dir: Path) -> dict[str, object]:
    sensors = json.loads((sample_dir / "context" / "sensors.json").read_text(encoding="utf-8"))
    camera_info = json.loads((sample_dir / "context" / "camera_info.json").read_text(encoding="utf-8"))
    camera = next(item for item in sensors["cameraList"] if int(item["m_SensorUniqueID"]) == 4)
    lidar = next(item for item in sensors["Lidar3DList"] if int(item["m_SensorUniqueID"]) == 1)
    camera_info_location = camera_info["extrinsic_from_vehicle"]["location"]
    camera_location = {axis: float(camera["pos"][axis]) for axis in ("x", "y", "z")}
    return {
        "camera_pose_from_sensors": {
            "position_m": camera_location,
            "rotation_deg": {axis: float(camera["rot"][axis]) for axis in ("roll", "pitch", "yaw")},
        },
        "lidar_pose_from_sensors": {
            "position_m": {axis: float(lidar["pos"][axis]) for axis in ("x", "y", "z")},
            "rotation_deg": {axis: float(lidar["rot"][axis]) for axis in ("roll", "pitch", "yaw")},
        },
        "camera_info_matches_sensor_position": all(
            abs(camera_location[axis] - float(camera_info_location[axis])) <= 1e-9
            for axis in ("x", "y", "z")
        ),
        "camera_intrinsic": {
            "width": int(camera_info["width"]),
            "height": int(camera_info["height"]),
            "fx": float(camera_info["K"][0][0]),
            "fy": float(camera_info["K"][1][1]),
            "cx": float(camera_info["K"][0][2]),
            "cy": float(camera_info["K"][1][2]),
        },
    }


def main() -> int:
    args = parse_args()
    if args.time_shift_step_ms <= 0 or args.time_shift_min_ms > args.time_shift_max_ms:
        raise SystemExit("time-shift range is invalid")
    gt = _load_gt(args.sample_dir)
    associations = [
        row
        for row in _read_csv(args.associations)
        if row.get("lidar_matched", "").lower() == "true"
    ]
    diagnostic_rows = []
    pairs = []
    for row in associations:
        timestamp_ns = int(row["timestamp_ns"])
        interpolated = interpolate_ground_truth(gt, timestamp_ns)
        if interpolated is None:
            continue
        surface = _surface_xy(row)
        center = _center_xy(row)
        truth = (interpolated.value.relative_x, interpolated.value.relative_y)
        residual = decompose_alignment_residual(surface, center, truth)
        pairs.append((surface, truth))
        diagnostic_rows.append(
            {
                "timestamp_ns": timestamp_ns,
                "track_id": int(row["track_id"]),
                "range_m": math.hypot(*surface),
                "surface_x": surface[0],
                "surface_y": surface[1],
                "center_x": center[0],
                "center_y": center[1],
                "gt_x": truth[0],
                "gt_y": truth[1],
                "nearest_gt_delta_ms": interpolated.nearest_source_delta_ns / 1_000_000,
                **asdict(residual),
            }
        )

    time_scan = []
    for shift_ms in range(
        args.time_shift_min_ms,
        args.time_shift_max_ms + 1,
        args.time_shift_step_ms,
    ):
        shifted_pairs = []
        existing_errors = []
        for row in associations:
            timestamp_ns = int(row["timestamp_ns"])
            interpolated = interpolate_ground_truth(gt, timestamp_ns + shift_ms * 1_000_000)
            if interpolated is None:
                continue
            surface = _surface_xy(row)
            center = _center_xy(row)
            truth = (interpolated.value.relative_x, interpolated.value.relative_y)
            shifted_pairs.append((surface, truth))
            existing_errors.append(math.dist(center, truth))
        if not shifted_pairs:
            continue
        fitted_offset = fit_constant_radial_offset(shifted_pairs)
        fitted_errors = [
            math.dist(apply_radial_offset(surface, fitted_offset), truth)
            for surface, truth in shifted_pairs
        ]
        time_scan.append(
            {
                "shift_ms": shift_ms,
                "matched_count": len(shifted_pairs),
                "existing_center_mae_m": float(np.mean(existing_errors)),
                "fitted_offset_m": fitted_offset,
                "refitted_center_mae_m": float(np.mean(fitted_errors)),
                "refitted_center_p95_m": float(np.percentile(fitted_errors, 95)),
            }
        )

    best_existing = min(time_scan, key=lambda row: row["existing_center_mae_m"], default=None)
    best_refitted = min(time_scan, key=lambda row: row["refitted_center_mae_m"], default=None)
    summary = {
        "sample_dir": str(args.sample_dir.resolve()),
        "associations": str(args.associations.resolve()),
        "matched_association_count": len(associations),
        "diagnosed_count": len(diagnostic_rows),
        "sensor_declarations": _sensor_declarations(args.sample_dir),
        "surface_error_m": _error_stats(row["surface_error_m"] for row in diagnostic_rows),
        "center_error_m": _error_stats(row["center_error_m"] for row in diagnostic_rows),
        "center_radial_error_m": _stats(row["center_radial_error_m"] for row in diagnostic_rows),
        "center_tangential_error_m": _stats(
            row["center_tangential_error_m"] for row in diagnostic_rows
        ),
        "required_radial_offset_m": _stats(
            row["required_radial_offset_m"] for row in diagnostic_rows
        ),
        "applied_radial_offset_m": _stats(
            row["applied_radial_offset_m"] for row in diagnostic_rows
        ),
        "same_run_fitted_offset_m": fit_constant_radial_offset(pairs) if pairs else None,
        "best_existing_center_time_shift": best_existing,
        "best_refitted_time_shift": best_refitted,
        "fit_warning": "same_run_fitted_offset_m and refitted scan are diagnostic only; do not use as independent validation",
    }

    args.output_dir.mkdir(parents=True, exist_ok=True)
    with (args.output_dir / "alignment_residuals.csv").open(
        "w", encoding="utf-8-sig", newline=""
    ) as output:
        writer = csv.DictWriter(
            output,
            fieldnames=list(diagnostic_rows[0]) if diagnostic_rows else [],
        )
        if diagnostic_rows:
            writer.writeheader()
            writer.writerows(diagnostic_rows)
    with (args.output_dir / "time_shift_scan.csv").open(
        "w", encoding="utf-8-sig", newline=""
    ) as output:
        writer = csv.DictWriter(output, fieldnames=list(time_scan[0]) if time_scan else [])
        if time_scan:
            writer.writeheader()
            writer.writerows(time_scan)
    (args.output_dir / "summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
