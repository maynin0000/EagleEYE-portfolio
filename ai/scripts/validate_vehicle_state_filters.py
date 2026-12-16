"""Compare CV and CA vehicle-state filters on locked calibration/validation data."""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from collections import Counter
from pathlib import Path

import numpy as np


AI_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(AI_ROOT / "src"))
sys.path.insert(0, str(AI_ROOT / "feature"))

from runtime.velocity_acceleration_utils import interpolate
from validation import lidar_sample_data_adapter as sample_adapter

from eagleeye_ai.evaluation import GroundTruthMapping, interpolate_ground_truth
from eagleeye_ai.evaluation.dynamic_response import DynamicStateSample, summarize_dynamic_response
from eagleeye_ai.fusion_mapping import (
    ConstantAccelerationTrackFilter,
    ConstantVelocityTrackFilter,
    EgoPose,
    estimate_vehicle_center,
    load_vehicle_center_calibrations,
    load_vehicle_state_filter_config,
    measurement_covariance_from_quality,
    relative_to_map,
    rotate_covariance_to_map,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sample_dir", type=Path)
    parser.add_argument("--associations", type=Path, required=True)
    parser.add_argument(
        "--center-calibration",
        type=Path,
        default=AI_ROOT / "configs" / "fusion_mapping" / "vehicle_center_calibration.json",
    )
    parser.add_argument(
        "--filter-config",
        type=Path,
        default=AI_ROOT / "configs" / "fusion_mapping" / "vehicle_state_filter.json",
    )
    parser.add_argument(
        "--split",
        type=Path,
        default=AI_ROOT / "data_catalog" / "splits" / "sample_data-center-v1.json",
    )
    parser.add_argument(
        "--partition-mode",
        choices=("locked-split", "whole-run"),
        default="locked-split",
        help="Use the locked sample_data split or evaluate the complete MORAI run.",
    )
    parser.add_argument("--acceleration-threshold-mps2", type=float, default=0.5)
    parser.add_argument("--turn-rate-threshold-radps", type=float, default=0.05)
    parser.add_argument("--output-dir", type=Path, default=AI_ROOT / "runs" / "story156")
    return parser.parse_args()


def _read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(encoding="utf-8-sig", newline="") as source:
        return list(csv.DictReader(source))


def _optional_float(row: dict[str, str], name: str) -> float | None:
    value = row.get(name)
    return None if value in (None, "") else float(value)


def _ego_pose(timestamp_ns, gps_samples, imu_samples, gps_offset) -> EgoPose | None:
    gps = interpolate(gps_samples, timestamp_ns, ["x", "y"])
    imu = interpolate(imu_samples, timestamp_ns, ["yaw"], angle_name="yaw")
    if gps is None or imu is None:
        return None
    heading = imu["yaw"]
    return EgoPose(
        timestamp_ns,
        gps["x"] - (math.cos(heading) * gps_offset[0] - math.sin(heading) * gps_offset[1]),
        gps["y"] - (math.sin(heading) * gps_offset[0] + math.cos(heading) * gps_offset[1]),
        heading,
    )


def _ground_truth(sample_dir: Path) -> tuple[tuple[GroundTruthMapping, ...], tuple[dict, ...]]:
    rows = []
    dynamics = []
    for row in _read_csv(sample_dir / "target_gt" / "gt.csv"):
        timestamp_ns = int(row["t_sim_us"]) * 1000
        velocity_x = float(row["sus_vx"]) / 3.6
        velocity_y = float(row["sus_vy"]) / 3.6
        rows.append(
            GroundTruthMapping(
                timestamp_ns=timestamp_ns,
                relative_x=float(row["rel_x"]),
                relative_y=float(row["rel_y"]),
                position_x=float(row["sus_x"]),
                position_y=float(row["sus_y"]),
                velocity_x=velocity_x,
                velocity_y=velocity_y,
                heading_rad=math.radians(float(row["sus_yaw"])),
            )
        )
        dynamics.append(
            {
                "timestamp_ns": timestamp_ns,
                "speed_mps": math.hypot(velocity_x, velocity_y),
                "acceleration_mps2": math.hypot(float(row["sus_ax"]), float(row["sus_ay"])),
                "yaw_rate_radps": abs(float(row["sus_yaw_rate"])),
                "motion_heading_rad": (
                    math.atan2(velocity_y, velocity_x)
                    if math.hypot(velocity_x, velocity_y) >= 0.05
                    else math.radians(float(row["sus_yaw"]))
                ),
            }
        )
    return tuple(rows), tuple(dynamics)


def _meta_path(sample_dir: Path) -> Path:
    for path in (sample_dir / "context" / "meta.json", sample_dir / "meta.json"):
        if path.exists():
            return path
    raise FileNotFoundError(f"run metadata not found under {sample_dir}")


def _center_observation(row, calibrations, vehicle_profile):
    center_x = _optional_float(row, "center_relative_x")
    if center_x is not None:
        covariance = tuple(
            float(row[name])
            for name in (
                "center_covariance_xx",
                "center_covariance_xy",
                "center_covariance_yx",
                "center_covariance_yy",
            )
        )
        return center_x, float(row["center_relative_y"]), covariance
    estimate = estimate_vehicle_center(
        (float(row["relative_x"]), float(row["relative_y"]), float(row["relative_z"])),
        point_count=int(row["point_count"]),
        range_std_m=float(row["range_std_m"]),
        association_confidence=float(row["confidence"]),
        calibrations=calibrations,
        vehicle_profile=vehicle_profile,
    )
    return estimate.center_x, estimate.center_y, estimate.covariance_xy


def _create_filter(model, track_id, config):
    policy = config.constant_velocity if model == "CV" else config.constant_acceleration
    common = {
        "measurement_position_std": config.measurement_noise.fallback_position_std_m,
        "max_prediction_gap_seconds": policy.max_prediction_gap_seconds,
        "min_initialization_dt_seconds": policy.min_initialization_dt_seconds,
        "max_initialization_dt_seconds": policy.max_initialization_dt_seconds,
        "max_initial_speed_mps": policy.max_initial_speed_mps,
        "innovation_gate_threshold": policy.innovation_gate_threshold,
    }
    if model == "CV":
        return ConstantVelocityTrackFilter(
            track_id,
            process_acceleration_std=policy.process_noise_std,
            **common,
        )
    return ConstantAccelerationTrackFilter(
        track_id,
        process_jerk_std=policy.process_noise_std,
        **common,
    )


def _metrics(rows):
    rows = tuple(rows)
    position_errors = [row["position_error_m"] for row in rows if row["position_error_m"] is not None]
    speed_errors = [row["speed_error_mps"] for row in rows if row["speed_error_mps"] is not None]

    def summarize(values):
        if not values:
            return None
        return {
            "count": len(values),
            "mae": float(np.mean(values)),
            "p95": float(np.percentile(values, 95)),
            "max": float(np.max(values)),
        }

    return {
        "position_m": summarize(position_errors),
        "speed_mps": summarize(speed_errors),
        "status_counts": dict(Counter(row["tracking_status"] for row in rows)),
        "rejected_measurement_count": sum(
            row["filter_reason"] == "INNOVATION_REJECTED" for row in rows
        ),
        "velocity_invalid_count": sum(not row["velocity_valid"] for row in rows),
    }


def main() -> int:
    args = parse_args()
    center_calibrations = load_vehicle_center_calibrations(args.center_calibration)
    filter_config = load_vehicle_state_filter_config(args.filter_config)
    split = json.loads(args.split.read_text(encoding="utf-8"))
    if split["split_id"] != center_calibrations.split_id:
        raise ValueError("center calibration and validation split IDs do not match")
    validation_start = int(split["validation"]["row_start_inclusive"])

    sample_meta = json.loads(
        _meta_path(args.sample_dir).read_text(encoding="utf-8")
    )
    vehicle_profile = sample_meta.get("vehicle_model", {}).get("suspect")
    if vehicle_profile is None:
        vehicle_profile = center_calibrations.default_profile
    sample_adapter.DATA_DIR = args.sample_dir
    origin = json.loads(
        (args.sample_dir / "context" / "mgeo" / "global_info.json").read_text(encoding="utf-8")
    )["local_origin_in_global"][:2]
    sensors = json.loads(
        (args.sample_dir / "context" / "sensors.json").read_text(encoding="utf-8")
    )
    gps_samples = sample_adapter.load_gps(origin)
    imu_samples = sample_adapter.load_imu()
    gps_offset = sample_adapter.find_sensor_offset(sensors, "GPSList", 2)
    ground_truth, ground_truth_dynamics = _ground_truth(args.sample_dir)
    associations = sorted(_read_csv(args.associations), key=lambda row: int(row["timestamp_ns"]))

    output_rows = []
    filters = {model: {} for model in ("CV", "CA")}
    matched_index = -1
    for association in associations:
        timestamp_ns = int(association["timestamp_ns"])
        ego = _ego_pose(timestamp_ns, gps_samples, imu_samples, gps_offset)
        if ego is None:
            continue
        lidar_matched = association["lidar_matched"].lower() == "true"
        measurement = None
        measurement_covariance = None
        if lidar_matched:
            matched_index += 1
            center_x, center_y, center_covariance = _center_observation(
                association,
                center_calibrations,
                vehicle_profile,
            )
            measurement = relative_to_map(center_x, center_y, ego)
            ego_covariance = measurement_covariance_from_quality(
                center_covariance_xy=center_covariance,
                point_count=int(association["point_count"]),
                range_std_m=float(association["range_std_m"]),
                association_confidence=float(association["confidence"]),
                policy=filter_config.measurement_noise,
            )
            measurement_covariance = rotate_covariance_to_map(
                ego_covariance,
                ego.heading_rad,
            )
        partition = (
            "validation"
            if args.partition_mode == "whole-run" or matched_index >= validation_start
            else "calibration"
        )
        gt = interpolate_ground_truth(ground_truth, timestamp_ns)
        gt_dynamic = interpolate(
            ground_truth_dynamics,
            timestamp_ns,
            ["speed_mps", "acceleration_mps2", "yaw_rate_radps", "motion_heading_rad"],
            angle_name="motion_heading_rad",
        )
        track_id = int(association["track_id"])
        for model in ("CV", "CA"):
            if track_id not in filters[model]:
                filters[model][track_id] = _create_filter(model, track_id, filter_config)
            track_filter = filters[model][track_id]
            state = track_filter.update(
                timestamp_ns,
                measurement,
                measurement_covariance=measurement_covariance,
            )
            position_error = None
            speed_error = None
            if gt is not None and state.position_x is not None:
                position_error = math.hypot(
                    state.position_x - gt.value.position_x,
                    state.position_y - gt.value.position_y,
                )
            if gt is not None and state.velocity_valid:
                speed_error = abs(
                    math.hypot(state.velocity_x, state.velocity_y)
                    - math.hypot(gt.value.velocity_x, gt.value.velocity_y)
                )
            estimated_speed = (
                math.hypot(state.velocity_x, state.velocity_y) if state.velocity_valid else None
            )
            estimated_heading = (
                math.atan2(state.velocity_y, state.velocity_x)
                if estimated_speed is not None and estimated_speed >= 0.05
                else None
            )
            output_rows.append(
                {
                    "model": model,
                    "partition": partition,
                    "matched_index": matched_index if lidar_matched else None,
                    "timestamp_ns": timestamp_ns,
                    "track_id": track_id,
                    "position_x": state.position_x,
                    "position_y": state.position_y,
                    "velocity_x": state.velocity_x,
                    "velocity_y": state.velocity_y,
                    "acceleration_x": state.acceleration_x,
                    "acceleration_y": state.acceleration_y,
                    "velocity_valid": state.velocity_valid,
                    "tracking_status": state.tracking_status,
                    "measurement_accepted": state.measurement_accepted,
                    "innovation_mahalanobis_sq": state.innovation_mahalanobis_sq,
                    "filter_reason": state.filter_reason,
                    "position_error_m": position_error,
                    "speed_error_mps": speed_error,
                    "gt_speed_mps": None if gt_dynamic is None else gt_dynamic["speed_mps"],
                    "gt_acceleration_mps2": (
                        None if gt_dynamic is None else gt_dynamic["acceleration_mps2"]
                    ),
                    "gt_yaw_rate_radps": (
                        None if gt_dynamic is None else gt_dynamic["yaw_rate_radps"]
                    ),
                    "gt_motion_heading_rad": (
                        None if gt_dynamic is None else gt_dynamic["motion_heading_rad"]
                    ),
                    "estimated_speed_mps": estimated_speed,
                    "estimated_motion_heading_rad": estimated_heading,
                }
            )

    calibration_metrics = {
        model: _metrics(
            row for row in output_rows if row["model"] == model and row["partition"] == "calibration"
        )
        for model in ("CV", "CA")
    }
    def calibration_score(model):
        position = calibration_metrics[model]["position_m"]
        speed = calibration_metrics[model]["speed_mps"]
        return float("inf") if position is None or speed is None else position["mae"] + speed["mae"]

    selected_model = (
        filter_config.active_model
        if args.partition_mode == "whole-run"
        else min(("CV", "CA"), key=calibration_score)
    )
    validation_metrics = {
        model: _metrics(
            row for row in output_rows if row["model"] == model and row["partition"] == "validation"
        )
        for model in ("CV", "CA")
    }
    selected = validation_metrics[selected_model]
    dynamic_response = {}
    for model in ("CV", "CA"):
        samples_by_track = {}
        for row in output_rows:
            if row["model"] != model or row["gt_speed_mps"] is None:
                continue
            samples_by_track.setdefault(row["track_id"], []).append(
                DynamicStateSample(
                    timestamp_ns=row["timestamp_ns"],
                    gt_speed_mps=row["gt_speed_mps"],
                    estimated_speed_mps=row["estimated_speed_mps"],
                    gt_heading_rad=row["gt_motion_heading_rad"],
                    estimated_heading_rad=row["estimated_motion_heading_rad"],
                    gt_acceleration_mps2=row["gt_acceleration_mps2"],
                    gt_yaw_rate_radps=row["gt_yaw_rate_radps"],
                )
            )
        track_metrics = {
            str(track_id): summarize_dynamic_response(
                samples,
                acceleration_threshold_mps2=args.acceleration_threshold_mps2,
                turn_rate_threshold_radps=args.turn_rate_threshold_radps,
            )
            for track_id, samples in sorted(samples_by_track.items())
        }
        primary_track_id = (
            max(samples_by_track, key=lambda track_id: len(samples_by_track[track_id]))
            if samples_by_track
            else None
        )
        dynamic_response[model] = {
            "primary_track_id": primary_track_id,
            "primary": None if primary_track_id is None else track_metrics[str(primary_track_id)],
            "tracks": track_metrics,
        }
    passed = (
        selected["position_m"] is not None
        and selected["position_m"]["mae"] <= 0.3
        and selected["speed_mps"] is not None
        and selected["speed_mps"]["mae"] <= 0.5
    )
    selection_rule = (
        "configured active model; whole-run analysis does not tune"
        if args.partition_mode == "whole-run"
        else "lowest calibration position MAE + speed MAE"
    )
    summary = {
        "filter_config_version": filter_config.version,
        "split_id": center_calibrations.split_id,
        "selection_rule": selection_rule,
        "partition_mode": args.partition_mode,
        "selected_model": selected_model,
        "configured_active_model": filter_config.active_model,
        "selection_matches_config": selected_model == filter_config.active_model,
        "calibration": calibration_metrics,
        "validation": validation_metrics,
        "dynamic_response": dynamic_response,
        "acceptance": {
            "position_mae_threshold_m": 0.3,
            "speed_mae_threshold_mps": 0.5,
            "passed": passed,
        },
    }
    args.output_dir.mkdir(parents=True, exist_ok=True)
    rows_path = args.output_dir / "filter_comparison.csv"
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
