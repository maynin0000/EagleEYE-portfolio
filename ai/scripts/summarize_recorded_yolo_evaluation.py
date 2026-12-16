"""GT-only evaluation of fixed-rate outputs; never supplies GT to the estimator.

Current recordings have one suspect GT. Runs with simultaneous multiple tracks
require an explicit identity annotation and are not scored as single-target data.
"""

import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "ai/src"))
from eagleeye_ai.evaluation.sensor_mapping import GroundTruthMapping, interpolate_ground_truth


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def stats(values):
    values = [x for x in values if x is not None]
    return {"n": len(values), "mae": float(np.mean(values)), "p95": float(np.percentile(values, 95)),
            "max": float(max(values))} if values else None


def angle_error(a, b):
    return abs(math.degrees((a - b + math.pi) % (2 * math.pi) - math.pi))


def summarize(entry, target):
    raw = ROOT / "ros2/runs" / entry["batch"] / entry["run_id"]
    states = read_csv(target / "vehicle_states.csv")
    ticks = read_csv(target / "vehicle_states.ticks.csv")
    performance = json.loads((target / "processing_performance.json").read_text(encoding="utf-8"))
    gt = [GroundTruthMapping(
        int(r["t_sim_us"]) * 1000, float(r["rel_x"]), float(r["rel_y"]),
        float(r["sus_x"]), float(r["sus_y"]), float(r["sus_vx"]) / 3.6,
        float(r["sus_vy"]) / 3.6, math.radians(float(r["sus_yaw"])))
        for r in read_csv(raw / "target_gt/gt.csv")]
    duplicate_gt = len(gt) != len({r.timestamp_ns for r in gt})
    result = {"run_id": entry["run_id"], "kind": entry["kind"], "common_seconds": entry["common_seconds"],
              "gt_reversals": entry["gt_reversals"], "duplicate_gt": duplicate_gt,
              "maximum_camera_tracks": performance["lidar_mapping"]["maximum_tracks_observed"],
              "output_period_ms": sorted(set((int(b["timestamp_ns"]) - int(a["timestamp_ns"])) / 1e6 for a, b in zip(ticks, ticks[1:]))),
              "camera_latency_ms": performance["camera_tracking"]["steady_state_latency_ms"],
              "fusion_latency_ms": performance["lidar_mapping"]["latency_ms"],
              "identity_basis": "single visible tracked vehicle; suspect-only GT; verify annotated video"}
    localized_ids = {r["track_id"] for r in states if r["position_x"]}
    result["localized_fusion_ids"] = sorted(localized_ids)
    association_path = target / "lidar_vehicle_associations.csv"
    matched_per_frame = Counter(r["timestamp_ns"] for r in read_csv(association_path)
                                if r["lidar_matched"].lower() == "true") if association_path.exists() else None
    result["maximum_simultaneous_lidar_targets"] = (
        max(matched_per_frame.values(), default=0) if matched_per_frame is not None else result["maximum_camera_tracks"])
    if duplicate_gt or result["maximum_simultaneous_lidar_targets"] > 1:
        result["status"] = "NEEDS_GT_IDENTITY_OR_TIME_REVIEW"
        return result
    references = {int(t["timestamp_ns"]): interpolate_ground_truth(gt, int(t["timestamp_ns"])) for t in ticks}
    references = {t: g.value for t, g in references.items() if g is not None}
    errors, assignments, estimates = [], [], []
    selected_states = {}
    for row in states:
        if row["position_x"]:
            timestamp = int(row["timestamp_ns"])
            previous = selected_states.get(timestamp)
            if previous is None or int(row["source_timestamp_ns"]) > int(previous["source_timestamp_ns"]):
                selected_states[timestamp] = row
    result["overlapping_localized_state_rows"] = sum(bool(r["position_x"]) for r in states) - len(selected_states)
    for row in selected_states.values():
        timestamp = int(row["timestamp_ns"])
        truth = references.get(timestamp)
        if truth is None or not row["position_x"]:
            continue
        px, py = float(row["position_x"]), float(row["position_y"])
        speed_valid = row["velocity_valid"].lower() == "true"
        speed_gt = math.hypot(truth.velocity_x, truth.velocity_y)
        heading_valid = row["heading_valid"].lower() == "true" and speed_gt >= 0.8
        relative = (math.hypot(float(row["relative_x"]) - truth.relative_x,
                               float(row["relative_y"]) - truth.relative_y)
                    if row.get("relative_x") else None)
        error = {"timestamp_ns": timestamp, "track_id": int(row["track_id"]),
                 "position_error_m": math.hypot(px - truth.position_x, py - truth.position_y),
                 "relative_position_error_m": relative,
                 "speed_error_mps": abs(float(row["speed_mps"]) - speed_gt) if speed_valid else None,
                 "heading_body_error_deg": angle_error(float(row["heading_rad"]), truth.heading_rad) if heading_valid else None,
                 "heading_motion_error_deg": angle_error(float(row["heading_rad"]), math.atan2(truth.velocity_y, truth.velocity_x)) if heading_valid else None,
                 "status": row["tracking_status"], "measurement_age_ms": float(row["measurement_age_ms"]),
                 "gt_speed_mps": speed_gt, "estimated_x": px, "estimated_y": py,
                 "gt_x": truth.position_x, "gt_y": truth.position_y}
        errors.append(error)
        if speed_valid and row.get("relative_x"):
            estimates.append({"timestamp_ns": timestamp, "track_id": int(row["track_id"]), "gt_object_id": "suspect",
                              "relative_x": float(row["relative_x"]), "relative_y": float(row["relative_y"]),
                              "position_x": px, "position_y": py, "velocity_x": float(row["velocity_x"]),
                              "velocity_y": float(row["velocity_y"]),
                              "heading_rad": float(row["heading_rad"]) if row["heading_valid"].lower() == "true" else None,
                              "heading_valid": row["heading_valid"].lower() == "true"})
            assignments.append({"timestamp_ns": timestamp, "fusion_track_id": int(row["track_id"]), "gt_object_id": "suspect"})
    # Preserve all errors of the sole visible target: no error-based sample rejection.
    denominator = len(references)
    tracks = [r["track_id"] for r in errors]
    result.update(
        status="DIAGNOSTIC_GT_REVERSAL" if entry["gt_reversals"] else "VALID_DEVELOPMENT_RUN",
        gt_tick_count=denominator, position=stats(r["position_error_m"] for r in errors),
        relative_position=stats(r["relative_position_error_m"] for r in errors),
        speed=stats(r["speed_error_mps"] for r in errors),
        heading_body_deg=stats(r["heading_body_error_deg"] for r in errors),
        heading_motion_deg=stats(r["heading_motion_error_deg"] for r in errors),
        position_coverage=len({r["timestamp_ns"] for r in errors}) / denominator if denominator else 0,
        velocity_coverage=len({e["timestamp_ns"] for e in estimates}) / denominator if denominator else 0,
        fresh_200ms_position_coverage=sum(r["measurement_age_ms"] <= 200 for r in errors) / denominator if denominator else 0,
        fusion_ids=sorted(set(tracks)), id_switches=sum(a != b for a, b in zip(tracks, tracks[1:])),
        output_status_counts=dict(Counter(r["tracking_status"] for r in states)),
        moving_gt_tick_count=sum(math.hypot(g.velocity_x, g.velocity_y) >= 0.8 for g in references.values()),
    )
    gates = json.loads((ROOT / "ai/configs/regression/scenario_regression.json").read_text(encoding="utf-8"))["default_gates"]
    p, s = result["position"], result["speed"]
    result["gate_checks"] = {
        "position_mae": bool(p and p["mae"] <= gates["position_mae_m"]),
        "position_p95": bool(p and p["p95"] <= gates["position_p95_m"]),
        "speed_mae": bool(s and s["mae"] <= gates["speed_mae_mps"]),
        "speed_p95": bool(s and s["p95"] <= gates["speed_p95_mps"]),
        "mapping_rate": result["velocity_coverage"] >= gates["min_mapping_rate"],
        "id_switches": result["id_switches"] <= gates["max_fusion_id_switches"],
        "fusion_latency": result["fusion_latency_ms"]["p95"] <= gates["max_stage_latency_p95_ms"],
    }
    result["passes_baseline_gates"] = all(result["gate_checks"].values()) if not entry["gt_reversals"] else None
    with (target / "gt_errors_5hz.csv").open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(errors[0]) if errors else [])
        writer.writeheader()
        writer.writerows(errors)
    scenario = {"fixture_version": 1, "scenario_id": "MAP-STR-01" if entry["kind"] == "STRAIGHT" else "MAP-CUR-01",
                "description": entry["run_id"] + " recorded development run, fixed 5Hz",
                "source": {"dataset_dir": str(raw), "synthetic": False, "split": "development_validation"},
                "construction": result["identity_basis"], "expected": None,
                "estimate_count": denominator, "estimate_timestamps_ns": list(references),
                "estimates": estimates, "assignments": assignments,
                "ground_truth": [dict(timestamp_ns=g.timestamp_ns, gt_object_id="suspect", relative_x=g.relative_x,
                                      relative_y=g.relative_y, position_x=g.position_x, position_y=g.position_y,
                                      velocity_x=g.velocity_x, velocity_y=g.velocity_y, heading_rad=g.heading_rad) for g in gt],
                "stage_latencies_ms": [], "stage_latency_p95_ms": result["fusion_latency_ms"]["p95"]}
    (target / "scenario_input.json").write_text(json.dumps(scenario, indent=2), encoding="utf-8")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    provenance = json.loads((args.directory / "provenance.json").read_text(encoding="utf-8"))
    results = []
    for entry in provenance["runs"]:
        if entry.get("completed"):
            result = summarize(entry, args.directory / entry["run_id"])
            results.append(result)
            (args.directory / entry["run_id"] / "metrics_5hz.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    (args.directory / "summary_5hz.json").write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
