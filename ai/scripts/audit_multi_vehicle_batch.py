#!/usr/bin/env python3
"""Audit raw multi-object GT capture quality without claiming identity accuracy."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

from validate_multi_vehicle_run import validate


def audit(batch: Path, *, minimum_common_s: float = 15.0) -> dict:
    if not batch.is_dir():
        raise ValueError(f"batch directory does not exist: {batch}")
    runs = []
    for run in sorted(path for path in batch.iterdir() if path.is_dir()):
        report = validate(run, minimum_common_s=minimum_common_s, checksums=False)
        gt_path = run / "npc_gt" / "gt.csv"
        with gt_path.open(encoding="utf-8-sig", newline="") as stream:
            npc_ids = sorted({row["npc_id"] for row in csv.DictReader(stream)})
        runs.append({
            "run_id": run.name,
            "purpose": "development",
            "gt_object_ids": ["suspect", *npc_ids],
            "capture_quality_passed": report["passed"],
            "common_interval_s": report.get("common_interval_s"),
            "failed_checks": [row["name"] for row in report["checks"] if not row["passed"]],
            "identity_evaluation_status": "pending_sensor_estimates_and_manual_visibility",
        })
    return {
        "schema_version": 1,
        "batch_id": batch.name,
        "purpose": "development_only_not_independent_test",
        "minimum_common_s": minimum_common_s,
        "run_count": len(runs),
        "capture_quality_pass_count": sum(row["capture_quality_passed"] for row in runs),
        "runs": runs,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("batch", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    report = audit(args.batch)
    rendered = json.dumps(report, ensure_ascii=False, indent=2) + "\n"
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(rendered, encoding="utf-8")
    print(rendered)
    return 0 if report["run_count"] and report["capture_quality_pass_count"] == report["run_count"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
