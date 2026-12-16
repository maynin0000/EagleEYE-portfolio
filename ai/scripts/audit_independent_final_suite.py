#!/usr/bin/env python3
"""Fail-closed P7 manifest and frozen-version readiness audit."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

from validate_multi_vehicle_run import validate


REQUIRED_SCENARIOS = (
    "straight", "left_curve", "right_curve", "acceleration", "deceleration",
    "multi_vehicle", "occlusion_3s", "overtake", "oncoming", "stop_start",
)
REQUIRED_LOCK_FIELDS = (
    "code_commit", "model_sha256", "config_sha256", "evaluation_sha256",
    "frozen_at",
)
REQUIRED_RESULT_GROUPS = (
    "position", "speed", "heading", "features_7", "identity",
    "sensor_gaps", "window_supply", "latency",
)


def _inside(root: Path, relative: str) -> Path:
    candidate = (root / relative).resolve()
    if not candidate.is_relative_to(root.resolve()):
        raise ValueError("manifest path escapes data root")
    return candidate


def audit(manifest: dict, lock: dict, development_manifests: list[dict],
          *, raw_root: Path, export_root: Path, result_report: dict | None = None,
          check_raw: bool = True) -> dict:
    if manifest.get("schema_version") != 1:
        raise ValueError("unsupported final-suite manifest schema")
    dev_ids = {row["run_id"] for document in development_manifests
               for row in document.get("runs", [])}
    dev_batches = {document.get("batch_id") for document in development_manifests}
    runs = manifest.get("runs") or []
    run_ids = [row.get("run_id") for row in runs]
    reasons = []
    if len(run_ids) != len(set(run_ids)):
        reasons.append("duplicate_run_id")
    missing_lock = [name for name in REQUIRED_LOCK_FIELDS if not lock.get(name)]
    if missing_lock or lock.get("status") != "frozen":
        reasons.append("versions_not_frozen")
    if not lock.get("development_gates_passed"):
        reasons.append("development_gates_not_passed")
    by_scenario = {scenario: 0 for scenario in REQUIRED_SCENARIOS}
    result_rows = {row.get("run_id"): row for row in (result_report or {}).get("runs", [])}
    details = []
    for row in runs:
        run_reasons = []
        run_id, batch_id, scenario = row.get("run_id"), row.get("batch_id"), row.get("scenario")
        if scenario not in by_scenario:
            run_reasons.append("unknown_scenario")
        else:
            by_scenario[scenario] += 1
        if run_id in dev_ids or batch_id in dev_batches:
            run_reasons.append("development_data_reused")
        if row.get("split") != "test":
            run_reasons.append("not_test_split")
        if row.get("tuned_on_this_run") is not False:
            run_reasons.append("tuning_separation_unverified")
        if not run_id or not batch_id or not row.get("raw_path") or not row.get("input_path"):
            run_reasons.append("missing_run_provenance")
        elif check_raw:
            raw = _inside(raw_root, row["raw_path"])
            if not raw.is_dir():
                run_reasons.append("raw_run_missing")
            else:
                capture = validate(
                    raw, minimum_common_s=15.0, checksums=False,
                    minimum_targets=2 if scenario in
                    {"multi_vehicle", "occlusion_3s", "overtake", "oncoming"} else 1,
                )
                if not capture["passed"]:
                    run_reasons.append("raw_capture_quality_failed")
            export = _inside(export_root, row["input_path"])
            if not export.is_file():
                run_reasons.append("mapping_export_missing")
            elif hashlib.sha256(export.read_bytes()).hexdigest() != row.get("input_sha256"):
                run_reasons.append("mapping_export_hash_mismatch")
        result = result_rows.get(run_id)
        if result is None:
            run_reasons.append("evaluation_result_missing")
        else:
            if result.get("passed") is not True:
                run_reasons.append("evaluation_not_passed")
            missing = [name for name in REQUIRED_RESULT_GROUPS
                       if result.get("metrics", {}).get(name) is None]
            if missing:
                run_reasons.append("unmeasured:" + ",".join(missing))
        details.append({"run_id": run_id, "scenario": scenario,
                        "passed": not run_reasons, "reasons": run_reasons})
    coverage = {scenario: {"run_count": count, "minimum": 2,
                           "passed": count >= 2} for scenario, count in by_scenario.items()}
    if not all(row["passed"] for row in coverage.values()):
        reasons.append("scenario_coverage_incomplete")
    if not runs:
        reasons.append("no_independent_test_runs")
    if any(not row["passed"] for row in details):
        reasons.append("run_validation_failed")
    return {"story": "S15P21A205-217", "passed": not reasons,
            "reasons": reasons, "coverage": coverage, "runs": details,
            "measured_run_count": sum(row["passed"] for row in details),
            "required_run_count": 20}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", required=True, type=Path)
    parser.add_argument("--lock", required=True, type=Path)
    parser.add_argument("--development-manifest", action="append", type=Path, default=[])
    parser.add_argument("--raw-root", required=True, type=Path)
    parser.add_argument("--export-root", required=True, type=Path)
    parser.add_argument("--result-report", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    read = lambda path: json.loads(path.read_text(encoding="utf-8-sig"))
    report = audit(read(args.manifest), read(args.lock),
                   [read(path) for path in args.development_manifest],
                   raw_root=args.raw_root, export_root=args.export_root,
                   result_report=read(args.result_report) if args.result_report else None)
    rendered = json.dumps(report, ensure_ascii=False, indent=2) + "\n"
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered, encoding="utf-8")
    print(rendered)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
