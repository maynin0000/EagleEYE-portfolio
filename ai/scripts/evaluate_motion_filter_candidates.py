"""Replay development runs with isolated CA process-noise candidates and GT gates."""

from __future__ import annotations

import argparse
import csv
import json
import math
import subprocess
import sys
from collections import Counter
from copy import deepcopy
from itertools import product
from pathlib import Path

import numpy as np


AI_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(AI_ROOT / "src"))
sys.path.insert(0, str(AI_ROOT))

from feature.runtime.velocity_acceleration_calculator import PositionMotionCalculator
from eagleeye_ai.evaluation.dynamic_response import (
    DynamicStateSample, summarize_dynamic_response,
)


def _rows(path: Path) -> list[dict[str, str]]:
    with path.open(encoding="utf-8-sig", newline="") as source:
        return list(csv.DictReader(source))


def _metric(values: list[float]) -> dict[str, float | int] | None:
    if not values:
        return None
    return {
        "n": len(values), "mae": float(np.mean(values)),
        "p95": float(np.percentile(values, 95)), "max": float(np.max(values)),
    }


def _evaluate(states: list[dict[str, str]], gt: list[dict[str, str]],
              gt_motion: list[dict[str, str]]) -> dict[str, object]:
    gt_by_key = {(row["timestamp_ns"], row["track_id"]): row for row in gt}
    position_errors, speed_errors, innovations = [], [], []
    differentiated_speed_errors, paired_filter_speed_errors = [], []
    filter_acceleration_errors, differentiated_acceleration_errors = [], []
    signed_speed_errors = []
    active_gt_accelerations, active_filter_accelerations = [], []
    dynamic_samples = []
    status_counts = Counter()
    position_history: dict[str, list[tuple[int, float, float]]] = {}
    velocity_history: dict[str, list[tuple[int, float, float]]] = {}
    last_timestamp: dict[str, int] = {}
    matched = 0
    gt_timestamps = np.asarray([int(row["t_sim_us"]) * 1000 for row in gt_motion], dtype=np.int64)
    gt_accelerations = np.asarray([
        math.hypot(float(row["sus_ax"]), float(row["sus_ay"])) for row in gt_motion
    ], dtype=np.float64)
    gt_ax = np.asarray([float(row["sus_ax"]) for row in gt_motion], dtype=np.float64)
    gt_ay = np.asarray([float(row["sus_ay"]) for row in gt_motion], dtype=np.float64)
    for state in states:
        status_counts[state["tracking_status"]] += 1
        timestamp_ns = int(state["timestamp_ns"])
        track_id = state["track_id"]
        if track_id in last_timestamp and timestamp_ns - last_timestamp[track_id] > 600_000_000:
            position_history.pop(track_id, None)
            velocity_history.pop(track_id, None)
        last_timestamp[track_id] = timestamp_ns
        derived_speed = None
        derived_acceleration = None
        if state["position_x"] and state["position_y"]:
            history = position_history.setdefault(track_id, [])
            history.append((timestamp_ns, float(state["position_x"]), float(state["position_y"])))
            history[:] = [item for item in history if timestamp_ns - item[0] <= 500_000_000]
            if len(history) >= 2:
                times = [(item[0] - timestamp_ns) / 1e9 for item in history]
                vx = PositionMotionCalculator._slope(times, [item[1] for item in history])
                vy = PositionMotionCalculator._slope(times, [item[2] for item in history])
                derived_speed = math.hypot(vx, vy)
                velocities = velocity_history.setdefault(track_id, [])
                velocities.append((timestamp_ns, vx, vy))
                velocities[:] = [item for item in velocities if timestamp_ns - item[0] <= 1_000_000_000]
                if len(velocities) >= 2:
                    times = [(item[0] - timestamp_ns) / 1e9 for item in velocities]
                    derived_acceleration = (
                        PositionMotionCalculator._slope(times, [item[1] for item in velocities]),
                        PositionMotionCalculator._slope(times, [item[2] for item in velocities]),
                    )
        error = gt_by_key.get((state["timestamp_ns"], state["track_id"]))
        if error is None:
            continue
        matched += 1
        if state["position_x"] and state["position_y"] and error["gt_x"] and error["gt_y"]:
            position_errors.append(math.hypot(
                float(state["position_x"]) - float(error["gt_x"]),
                float(state["position_y"]) - float(error["gt_y"]),
            ))
        if state["speed_mps"] and error["gt_speed_mps"]:
            signed_error = float(state["speed_mps"]) - float(error["gt_speed_mps"])
            speed_errors.append(abs(signed_error))
            signed_speed_errors.append(signed_error)
        if derived_speed is not None and error["gt_speed_mps"]:
            differentiated_speed_errors.append(abs(derived_speed - float(error["gt_speed_mps"])))
            if state["speed_mps"]:
                paired_filter_speed_errors.append(abs(
                    float(state["speed_mps"]) - float(error["gt_speed_mps"])
                ))
        if error["gt_speed_mps"] and float(error["gt_speed_mps"]) >= 0.8:
            true_ax = float(np.interp(timestamp_ns, gt_timestamps, gt_ax))
            true_ay = float(np.interp(timestamp_ns, gt_timestamps, gt_ay))
            if state["acceleration_x"] and state["acceleration_y"]:
                if math.hypot(true_ax, true_ay) >= 0.5:
                    active_gt_accelerations.append(math.hypot(true_ax, true_ay))
                    active_filter_accelerations.append(math.hypot(
                        float(state["acceleration_x"]), float(state["acceleration_y"])
                    ))
                filter_acceleration_errors.append(math.hypot(
                    float(state["acceleration_x"]) - true_ax,
                    float(state["acceleration_y"]) - true_ay,
                ))
            if derived_acceleration is not None:
                differentiated_acceleration_errors.append(math.hypot(
                    derived_acceleration[0] - true_ax, derived_acceleration[1] - true_ay,
                ))
        if error["gt_speed_mps"]:
            dynamic_samples.append(DynamicStateSample(
                timestamp_ns=timestamp_ns,
                gt_speed_mps=float(error["gt_speed_mps"]),
                estimated_speed_mps=float(state["speed_mps"]) if state["speed_mps"] else None,
                gt_heading_rad=None, estimated_heading_rad=None,
                gt_acceleration_mps2=float(np.interp(timestamp_ns, gt_timestamps, gt_accelerations)),
                gt_yaw_rate_radps=0.0,
            ))
        if state["innovation_mahalanobis_sq"]:
            innovations.append(float(state["innovation_mahalanobis_sq"]))
    return {
        "state_rows": len(states), "gt_matched_rows": matched,
        "position_m": _metric(position_errors), "speed_mps": _metric(speed_errors),
        "position_diff_speed_mps": _metric(differentiated_speed_errors),
        "filter_speed_on_position_diff_rows_mps": _metric(paired_filter_speed_errors),
        "filter_acceleration_vector_mps2": _metric(filter_acceleration_errors),
        "double_diff_acceleration_vector_mps2": _metric(differentiated_acceleration_errors),
        "signed_speed_bias_mps": float(np.mean(signed_speed_errors)) if signed_speed_errors else None,
        "signed_speed_error_min_mps": min(signed_speed_errors) if signed_speed_errors else None,
        "signed_speed_error_max_mps": max(signed_speed_errors) if signed_speed_errors else None,
        "active_acceleration_peak_gt_mps2": max(active_gt_accelerations) if active_gt_accelerations else None,
        "active_acceleration_peak_filter_mps2": max(active_filter_accelerations) if active_filter_accelerations else None,
        "dynamic_response": summarize_dynamic_response(
            list({sample.timestamp_ns: sample for sample in dynamic_samples}.values())
        )["speed"],
        "status_counts": dict(status_counts),
        "innovation_mahalanobis_sq": _metric(innovations),
        "innovation_rejected": sum(
            row["filter_reason"] == "INNOVATION_REJECTED" for row in states
        ),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--jerk-std", type=float, nargs="+", default=[10, 20, 30, 40])
    parser.add_argument("--position-std-floor-m", type=float, nargs="+", default=[0.05])
    parser.add_argument("--run-id", action="append", help="Repeat to limit the development runs")
    args = parser.parse_args()
    root = args.data_root.resolve()
    output = args.output.resolve()
    work_dir = output.parent / "candidate_states"
    work_dir.mkdir(parents=True, exist_ok=True)
    summary = json.loads((root / "ai/runs/p1-heading-recovery-20260921/summary.json").read_text(encoding="utf-8"))
    inventory = {
        item["run_id"]: item for item in json.loads(
            (root / "ai/runs/s10-validation-20260921/recording_inventory.json").read_text(encoding="utf-8")
        )
    }
    selected = [run for run in summary["runs"] if args.run_id is None or run["run_id"] in args.run_id]
    if args.run_id and len(selected) != len(set(args.run_id)):
        raise ValueError("one or more requested run IDs are unknown")
    base = json.loads((AI_ROOT / "configs/fusion_mapping/vehicle_state_filter.json").read_text(encoding="utf-8"))
    if base["active_model"] != "CA":
        raise ValueError("this experiment requires the active CA filter")
    results = []
    for jerk_std, position_std_floor_m in product(args.jerk_std, args.position_std_floor_m):
        if not math.isfinite(jerk_std) or jerk_std <= 0:
            raise ValueError("jerk standard deviation must be positive and finite")
        if (not math.isfinite(position_std_floor_m) or position_std_floor_m <= 0
                or position_std_floor_m > base["measurement_noise"]["position_std_ceiling_m"]):
            raise ValueError("measurement standard deviation floor is invalid")
        config = deepcopy(base)
        config["constant_acceleration"]["process_noise_std"] = jerk_std
        config["measurement_noise"]["position_std_floor_m"] = position_std_floor_m
        config["filter_config_version"] = (
            f"p4-development-jerk-{jerk_std:g}-floor-{position_std_floor_m:g}"
        )
        tag = f"jerk-{jerk_std:g}-floor-{position_std_floor_m:g}"
        config_path = work_dir / f"{tag}.json"
        config_path.write_text(json.dumps(config, ensure_ascii=False, indent=2), encoding="utf-8")
        for run in selected:
            run_id = run["run_id"]
            raw_dir = root / inventory[run_id]["raw_path"]
            association = root / "ai/runs/s10-validation-20260921" / run_id / "lidar_vehicle_associations.csv"
            state_path = work_dir / tag / run_id / "vehicle_states.csv"
            state_path.parent.mkdir(parents=True, exist_ok=True)
            subprocess.run([
                sys.executable, str(AI_ROOT / "scripts/validate_vehicle_state.py"),
                str(raw_dir), "--associations", str(association),
                "--time-policy", "legacy",
                "--filter-config", str(config_path), "--output", str(state_path),
            ], check=True, capture_output=True, text=True)
            gt = _rows(root / "ai/runs/s10-validation-20260921" / run_id / "gt_errors.csv")
            gt_motion = _rows(raw_dir / "target_gt/gt.csv")
            result = _evaluate(_rows(state_path), gt, gt_motion)
            position, speed = result["position_m"], result["speed_mps"]
            position_pass = bool(position and position["mae"] <= 0.3 and position["p95"] <= 0.6)
            speed_pass = bool(speed and speed["mae"] <= 0.5 and speed["p95"] <= 1.0)
            result["gate"] = {
                "position": position_pass, "speed": speed_pass,
                "both": position_pass and speed_pass,
            }
            results.append({"run_id": run_id, "condition": run["condition"],
                            "jerk_std": jerk_std, "position_std_floor_m": position_std_floor_m,
                            **result})
            print(f"{tag} {run_id} done", flush=True)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps({
        "basis": "development S10 associations and GT; legacy Ego time policy fixed for every CA candidate",
        "base_config_version": base["filter_config_version"], "results": results,
    }, ensure_ascii=False, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()
