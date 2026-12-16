#!/usr/bin/env python3
"""Evaluate S09 1/2/5-vehicle realtime metrics without changing thresholds."""

from __future__ import annotations

import argparse
import json
from pathlib import Path


EXPECTED_COUNTS = (1, 2, 5)


def _parse_run(value: str) -> tuple[int, Path]:
    try:
        count_text, path_text = value.split("=", 1)
        count = int(count_text)
    except (ValueError, TypeError) as error:
        raise argparse.ArgumentTypeError("--run 형식은 차량수=metrics.json 입니다") from error
    if count not in EXPECTED_COUNTS:
        raise argparse.ArgumentTypeError("차량수는 1, 2, 5 중 하나여야 합니다")
    return count, Path(path_text)


def evaluate(
    runs: dict[int, dict],
    *,
    minimum_seconds: float,
    maximum_deadline_miss_rate: float,
    anomaly_runs: dict[int, dict] | None = None,
) -> dict:
    anomaly_runs = anomaly_runs or {}
    rows = []
    for expected in EXPECTED_COUNTS:
        document = runs.get(expected)
        if document is None:
            rows.append({"expected_vehicles": expected, "passed": False, "reasons": ["missing_run"]})
            continue
        runtime = document["runtime"]
        anomaly = anomaly_runs.get(expected)
        reasons = []
        if float(runtime.get("elapsed_seconds", 0.0)) < minimum_seconds:
            reasons.append("duration_below_minimum")
        if int(runtime.get("maximum_simultaneous_tracks", 0)) < expected:
            reasons.append("insufficient_simultaneous_tracks")
        if float(runtime.get("deadline_miss_rate", 1.0)) > maximum_deadline_miss_rate:
            reasons.append("deadline_miss_rate_exceeded")
        if int(runtime.get("latency_clock_valid_count", 0)) == 0:
            reasons.append("end_to_end_clock_not_validated")
        sensor_ages = runtime.get("sensor_age_ms", {})
        for sensor in ("camera", "lidar", "pose", "end_to_end"):
            if not sensor_ages.get(sensor):
                reasons.append(f"missing_{sensor}_latency")
        fusion_total = (runtime.get("stage_latency_ms") or {}).get("fusion_total")
        if not fusion_total:
            reasons.append("missing_fusion_stage_latency")
        elif float(fusion_total["p95"]) > 200.0:
            reasons.append("fusion_stage_p95_exceeded")
        if anomaly is None:
            reasons.append("missing_anomaly_runtime")
            anomaly_runtime = {}
        else:
            anomaly_runtime = anomaly.get("runtime") or {}
            model = anomaly.get("model") or {}
            if not model.get("checkpoint_sha256") or not model.get("version"):
                reasons.append("missing_model_provenance")
            if float(anomaly_runtime.get("elapsed_seconds", 0)) < minimum_seconds:
                reasons.append("anomaly_duration_below_minimum")
            if int(anomaly_runtime.get("inference_count", 0)) == 0:
                reasons.append("no_tcn_inference")
            feature_by_track = anomaly_runtime.get("valid_feature_by_track") or {}
            inference_by_track = anomaly_runtime.get("inference_by_track") or {}
            if len(feature_by_track) < expected:
                reasons.append("insufficient_feature_tracks")
            if len(inference_by_track) < expected:
                reasons.append("insufficient_inference_tracks")
            if not anomaly_runtime.get("callback_processing_p95_ms"):
                reasons.append("missing_anomaly_processing_latency")
            if anomaly_runtime.get("queue_wait_ms") is None:
                reasons.append("queue_wait_not_measured")
            if anomaly_runtime.get("queue_depth") is None:
                reasons.append("queue_depth_not_measured")
        rows.append(
            {
                "expected_vehicles": expected,
                "passed": not reasons,
                "reasons": reasons,
                "elapsed_seconds": runtime.get("elapsed_seconds"),
                "maximum_simultaneous_tracks": runtime.get("maximum_simultaneous_tracks"),
                "publish_interval_ms": runtime.get("publish_interval_ms"),
                "publish_jitter_ms": runtime.get("publish_jitter_ms"),
                "deadline_miss_rate": runtime.get("deadline_miss_rate"),
                "sensor_age_ms": sensor_ages,
                "dropped": runtime.get("dropped"),
                "fusion_total_p95_ms": None if not fusion_total else fusion_total["p95"],
                "anomaly_runtime": anomaly_runtime,
            }
        )
    return {
        "story": "S15P21A205-216",
        "criteria": {
            "minimum_seconds": minimum_seconds,
            "maximum_deadline_miss_rate": maximum_deadline_miss_rate,
            "required_vehicle_counts": list(EXPECTED_COUNTS),
            "requires_valid_end_to_end_clock": True,
            "requires_real_checkpoint_and_tcn_inference": True,
            "max_fusion_stage_p95_ms": 200.0,
        },
        "passed": all(row["passed"] for row in rows),
        "runs": rows,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--run", action="append", type=_parse_run, required=True)
    parser.add_argument("--anomaly-run", action="append", type=_parse_run, default=[])
    parser.add_argument("--minimum-seconds", type=float, default=15.0)
    parser.add_argument("--maximum-deadline-miss-rate", type=float, default=0.01)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.minimum_seconds <= 0 or not 0 <= args.maximum_deadline_miss_rate <= 1:
        parser.error("평가 기준 범위가 올바르지 않습니다")
    paths = dict(args.run)
    if len(paths) != len(args.run):
        parser.error("같은 차량수의 --run을 중복 지정할 수 없습니다")
    anomaly_paths = dict(args.anomaly_run)
    if len(anomaly_paths) != len(args.anomaly_run):
        parser.error("같은 차량수의 --anomaly-run을 중복 지정할 수 없습니다")
    documents = {
        count: json.loads(path.read_text(encoding="utf-8"))
        for count, path in paths.items()
    }
    report = evaluate(
        documents,
        minimum_seconds=args.minimum_seconds,
        maximum_deadline_miss_rate=args.maximum_deadline_miss_rate,
        anomaly_runs={count: json.loads(path.read_text(encoding="utf-8"))
                      for count, path in anomaly_paths.items()},
    )
    rendered = json.dumps(report, ensure_ascii=False, indent=2)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered + "\n", encoding="utf-8")
    print(rendered)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
