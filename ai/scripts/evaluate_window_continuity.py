"""Compare 5 Hz prediction-age candidates on development states without TCN scores."""

from __future__ import annotations

import argparse
import csv
import json
import sys
from collections import Counter, defaultdict
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

AI_ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(AI_ROOT), str(AI_ROOT / "src"), str(AI_ROOT.parent / "ros2" / "eagleeye_anomaly")]

from feature.runtime import FEATURE_NAMES, FeatureSampleCalculator
from feature.runtime.velocity_acceleration_utils import find_lane, make_lane_segments
from eagleeye_anomaly.stream_adapter import build_observation
from eagleeye_ai.anomaly.streaming import StreamingAnomalyPipeline, StreamingContract


class WindowProbe:
    """Validate window shape and count opportunities; no model or fake score is reported."""

    def __init__(self) -> None:
        self.count = 0

    def predict(self, values, features):
        if values.shape != (1, 25, 7) or tuple(features) != tuple(FEATURE_NAMES):
            raise ValueError("TCN input shape mismatch")
        self.count += 1
        return {
            "model_version": "window-probe-no-model",
            "anomaly_score": [0.0], "raw_error": [0.0], "above_threshold": [False],
        }


class RecordingCalculator(FeatureSampleCalculator):
    def __init__(self, links):
        super().__init__(links)
        self.valid_keys: set[tuple[int, int]] = set()
        self.invalid_reasons: Counter[str] = Counter()

    def calculate(self, observation):
        result = super().calculate(observation)
        key = int(observation["timestamp_ns"]), int(observation["tracking_id"])
        if result["valid"]:
            self.valid_keys.add(key)
        else:
            self.invalid_reasons.update(
                reason for reason in result.get("reasons", {}).values() if reason
            )
        return result


def _rows(path: Path) -> list[dict[str, str]]:
    with path.open(encoding="utf-8-sig", newline="") as source:
        return list(csv.DictReader(source))


def _bool(value: str) -> bool:
    return value.lower() == "true"


def _observation(row, age_ns):
    timestamp_ns = int(row["timestamp_ns"])
    position_valid = row["position_x"] != "" and row["position_y"] != ""
    velocity_valid = _bool(row["velocity_valid"])
    heading_valid = _bool(row["heading_valid"])
    measurement_ns = timestamp_ns - age_ns
    obj = SimpleNamespace(
        id=int(row["track_id"]),
        position_valid=position_valid,
        velocity_valid=velocity_valid,
        heading_valid=heading_valid,
        position=SimpleNamespace(x=float(row["position_x"] or 0), y=float(row["position_y"] or 0)),
        velocity=SimpleNamespace(x=float(row["velocity_x"] or 0), y=float(row["velocity_y"] or 0)),
        heading=float(row["heading_rad"] or 0),
        measurement_stamp=SimpleNamespace(
            sec=measurement_ns // 1_000_000_000,
            nanosec=measurement_ns % 1_000_000_000,
        ),
        measurement_accepted=_bool(row["measurement_accepted"]),
        tracking_status=row["tracking_status"],
        confidence={"MEASURED": 1.0, "INITIALIZING": 0.6, "PREDICTED": 0.4, "LOST": 0.0}.get(
            row["tracking_status"], 0.0
        ),
        position_std_m=float(row["position_std_m"]) if row.get("position_std_m") else None,
        position_uncertainty_valid=bool(row.get("position_std_m")),
    )
    return obj, timestamp_ns


def _read_run(data_root: Path, item: dict, inventory: dict, use_covariance_states: bool):
    run_id = item["run_id"]
    raw_dir = data_root / inventory[run_id]
    links = json.loads((raw_dir / "context" / "mgeo" / "link_set.json").read_text(encoding="utf-8"))
    segments = make_lane_segments(links)
    states_path = (
        Path("ai/runs/p3-window-continuity-20260921/covariance") / run_id / "vehicle_states.csv"
        if use_covariance_states else
        data_root / "ai" / "runs" / "p1-heading-recovery-20260921" / run_id / "vehicle_states.csv"
    )
    states = _rows(states_path)
    errors = _rows(data_root / "ai" / "runs" / "s10-validation-20260921" / run_id / "gt_errors.csv")
    error_by_key = {
        (int(row["timestamp_ns"]), int(row["track_id"])): row for row in errors
    }
    prepared = []
    regular_streak = defaultdict(int)
    last_stamp = {}
    potential_windows = 0
    potential_after_motion_warmup = 0
    steady_eligible: set[tuple[int, int]] = set()
    for row in sorted(states, key=lambda value: (int(value["timestamp_ns"]), int(value["track_id"]))):
        age_ns = round(float(row["measurement_age_ms"]) * 1_000_000)
        obj, stamp = _observation(row, age_ns)
        lane = find_lane(obj.position.x, obj.position.y, segments) if obj.position_valid else None
        lane_valid = lane is not None and lane["distance_m"] <= 3.5
        track_id = obj.id
        eligible = (
            obj.position_valid and obj.velocity_valid and obj.heading_valid and lane_valid
            and obj.tracking_status in {"MEASURED", "PREDICTED"}
        )
        if not eligible or (track_id in last_stamp and stamp - last_stamp[track_id] != 200_000_000):
            regular_streak[track_id] = 0
        if eligible:
            regular_streak[track_id] += 1
            potential_windows += regular_streak[track_id] >= 25
            potential_after_motion_warmup += regular_streak[track_id] >= 30
            if regular_streak[track_id] >= 30:
                steady_eligible.add((stamp, track_id))
        last_stamp[track_id] = stamp
        prepared.append((row, lane, obj, stamp))
    return links, prepared, error_by_key, potential_windows, potential_after_motion_warmup, steady_eligible


def evaluate_run(item, data_root: Path, inventory: dict, ages_ms: tuple[int, ...], base_contract,
                 position_std_cap_m: float | None, use_covariance_states: bool):
    links, prepared, error_by_key, potential_windows, potential_after_motion_warmup, steady_eligible = _read_run(
        data_root, item, inventory, use_covariance_states,
    )
    results = []
    for max_age_ms in ages_ms:
        probe = WindowProbe()
        calculator = RecordingCalculator(links)
        contract = replace(
            base_contract, max_prediction_age_ns=max_age_ms * 1_000_000,
            max_prediction_position_std_m=(
                position_std_cap_m if position_std_cap_m is not None else float("inf")
            ),
        )
        pipeline = StreamingAnomalyPipeline(calculator, probe, contract)
        rejections = Counter()
        window_end = []
        steady_windows = 0
        quality_streak = defaultdict(int)
        quality_last_stamp = {}
        quality_eligible: set[tuple[int, int]] = set()
        for row, lane, obj, stamp in prepared:
            age_ms = float(row["measurement_age_ms"])
            quality_ok = (
                obj.position_valid and obj.velocity_valid and obj.heading_valid
                and lane is not None and lane["distance_m"] <= 3.5
                and 0 <= age_ms <= max_age_ms
                and (
                    (obj.tracking_status == "MEASURED" and obj.measurement_accepted)
                    or (obj.tracking_status == "PREDICTED" and (
                        position_std_cap_m is None
                        or (obj.position_uncertainty_valid
                            and obj.position_std_m <= position_std_cap_m)
                    ))
                )
            )
            if not quality_ok or (obj.id in quality_last_stamp
                                  and stamp - quality_last_stamp[obj.id] != 200_000_000):
                quality_streak[obj.id] = 0
            if quality_ok:
                quality_streak[obj.id] += 1
                if quality_streak[obj.id] >= 30:
                    quality_eligible.add((stamp, obj.id))
            quality_last_stamp[obj.id] = stamp
            observation = build_observation(
                obj, stamp, lane, max_lane_distance_m=3.5,
                max_prediction_age_ns=contract.max_prediction_age_ns,
                max_prediction_position_std_m=position_std_cap_m,
            )
            result = pipeline.ingest(observation)
            if result is not None:
                window_end.append((stamp, obj.id))
                steady_windows += (stamp, obj.id) in steady_eligible
            if obj.id in pipeline.last_rejection:
                rejections[pipeline.last_rejection[obj.id]] += 1
            pipeline.prune(stamp)
        predicted_errors = []
        for row, _, obj, stamp in prepared:
            if obj.tracking_status != "PREDICTED" or (stamp, obj.id) not in calculator.valid_keys:
                continue
            error = error_by_key.get((stamp, obj.id))
            if error is not None:
                predicted_errors.append(error)
        def error_stat(name):
            values = [abs(float(row[name])) for row in predicted_errors if row.get(name) not in (None, "")]
            return {"n": len(values), "mae": sum(values) / len(values) if values else None,
                    "max": max(values) if values else None}
        results.append({
            "run_id": item["run_id"], "condition": item["condition"],
            "max_prediction_age_ms": max_age_ms, "state_rows": len(prepared),
            "max_prediction_position_std_m": position_std_cap_m,
            "candidate_independent_potential_windows": potential_windows,
            "potential_windows_after_motion_warmup": potential_after_motion_warmup,
            "complete_25x7_windows": probe.count,
            "steady_windows": steady_windows,
            "quality_eligible_steady_ticks": len(quality_eligible),
            "quality_steady_windows": sum(key in quality_eligible for key in window_end),
            "first_window_at_ns": window_end[0][0] if window_end else None,
            "valid_feature_samples": len(calculator.valid_keys),
            "rejections": dict(rejections),
            "invalid_feature_reasons": dict(calculator.invalid_reasons),
            "accepted_predicted_position_error_m": error_stat("position_error_m"),
            "accepted_predicted_speed_error_mps": error_stat("speed_error_mps"),
        })
    return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data-root", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--ages-ms", type=int, nargs="+", default=(200, 300, 400))
    parser.add_argument("--position-std-cap-m", type=float)
    parser.add_argument("--use-covariance-states", action="store_true")
    args = parser.parse_args()
    data_root = args.data_root.resolve()
    summary = json.loads((data_root / "ai" / "runs" / "p1-heading-recovery-20260921" / "summary.json").read_text(encoding="utf-8"))
    inventory = {
        item["run_id"]: item["raw_path"] for item in json.loads(
            (data_root / "ai" / "runs" / "s10-validation-20260921" / "recording_inventory.json").read_text(encoding="utf-8")
        )
    }
    contract = StreamingContract.load(AI_ROOT / "configs" / "pipelines" / "active_model.yaml", FEATURE_NAMES)
    rows = []
    for item in summary["runs"]:
        rows.extend(evaluate_run(
            item, data_root, inventory, tuple(args.ages_ms), contract,
            args.position_std_cap_m, args.use_covariance_states,
        ))
        print(f"{item['run_id']} done", flush=True)
    output = {"basis": "P1 states and S10 associations, development data only; window probe, no TCN score",
              "rows": rows}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(output, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({age: {"runs_with_windows": sum(row["complete_25x7_windows"] > 0 for row in rows if row["max_prediction_age_ms"] == age),
                            "total_windows": sum(row["complete_25x7_windows"] for row in rows if row["max_prediction_age_ms"] == age)}
                      for age in args.ages_ms}, ensure_ascii=False))


if __name__ == "__main__":
    main()
