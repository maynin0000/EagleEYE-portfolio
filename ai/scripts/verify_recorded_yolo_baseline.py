"""Verify the frozen recorded-data baseline and optionally compare a candidate result."""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parents[2]
DEFAULT_BASELINE = ROOT / "ai/configs/evaluation/yolo11n_recorded_baseline_20260918.json"


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def read_results(path: Path) -> dict[str, dict[str, str]]:
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    return {row["run_id"]: row for row in rows}


def check_equal(actual, expected, label: str, errors: list[str]) -> None:
    if actual != expected:
        errors.append(f"{label}: expected {expected!r}, got {actual!r}")


def verify(config: dict, verify_input_content: bool, check_current_sources: bool) -> list[str]:
    errors: list[str] = []

    for relative, expected in config["locked_artifacts"].items():
        path = ROOT / relative
        if not path.is_file():
            errors.append(f"locked artifact missing: {relative}")
            continue
        check_equal(path.stat().st_size, expected["bytes"], f"artifact size {relative}", errors)
        check_equal(sha256(path), expected["sha256"], f"artifact sha256 {relative}", errors)

    model_path = ROOT / config["model"]["path"]
    if not model_path.is_file():
        errors.append(f"model missing: {config['model']['path']}")
    else:
        check_equal(sha256(model_path), config["model"]["sha256"], "model sha256", errors)

    gates = json.loads((ROOT / config["gates_path"]).read_text(encoding="utf-8"))["default_gates"]
    check_equal(gates, config["gates"], "default gates", errors)

    input_manifest = json.loads((ROOT / config["input_hash_manifest"]).read_text(encoding="utf-8"))
    check_equal(len(input_manifest), config["expected_input_file_count"], "input file count", errors)
    for relative, expected in input_manifest.items():
        path = ROOT / relative
        if not path.is_file():
            errors.append(f"recorded input missing: {relative}")
            continue
        check_equal(path.stat().st_size, expected["bytes"], f"input size {relative}", errors)
        if verify_input_content:
            check_equal(sha256(path), expected["sha256"], f"input sha256 {relative}", errors)

    provenance = json.loads((ROOT / config["provenance_path"]).read_text(encoding="utf-8"))
    check_equal(provenance["camera_frame_count"], config["expected_camera_frame_count"], "camera frame count", errors)
    check_equal(provenance["lidar_frame_count"], config["expected_lidar_frame_count"], "lidar frame count", errors)
    check_equal(provenance["tests_passed"], config["expected_tests_passed"], "recorded test count", errors)
    if check_current_sources:
        for relative, expected_hash in provenance["source_sha256"].items():
            path = ROOT / relative
            if not path.is_file():
                errors.append(f"baseline source missing: {relative}")
            else:
                check_equal(sha256(path), expected_hash, f"current source sha256 {relative}", errors)

    results = read_results(ROOT / config["results_path"])
    valid = set(config["valid_development_runs"])
    diagnostic = set(config["diagnostic_gt_reversal_runs"])
    check_equal(set(results), valid | diagnostic, "result run IDs", errors)
    check_equal(sum(int(row["gt_reversals"]) == 0 for row in results.values()), len(valid), "valid run count", errors)
    check_equal(sum(int(row["gt_reversals"]) > 0 for row in results.values()), len(diagnostic), "diagnostic run count", errors)
    check_equal(sum(row["status"] == "통과" for run_id, row in results.items() if run_id in valid),
                config["aggregate_expectations"]["valid_runs_passing_all_gates"],
                "valid runs passing all gates", errors)

    for case in config["failure_cases"]:
        evidence = ROOT / case["evidence"]
        if not evidence.is_file():
            errors.append(f"failure evidence missing ({case['case_id']}): {case['evidence']}")
        referenced = ([case["run_id"]] if "run_id" in case else case.get("run_ids", []))
        for run_id in referenced:
            if run_id not in results:
                errors.append(f"failure case {case['case_id']} references unknown run: {run_id}")
    return errors


def compare(config: dict, candidate_path: Path) -> list[str]:
    baseline = read_results(ROOT / config["results_path"])
    candidate = read_results(candidate_path)
    errors: list[str] = []
    check_equal(set(candidate), set(baseline), "candidate run IDs", errors)
    if errors:
        return errors

    print("run_id,metric,baseline,candidate,delta,preferred_direction")
    for run_id in sorted(baseline):
        for metric, direction in config["comparison_metrics"].items():
            before = float(baseline[run_id][metric])
            after = float(candidate[run_id][metric])
            print(f"{run_id},{metric},{before:.9g},{after:.9g},{after - before:.9g},{direction}")
    return []


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", type=Path, default=DEFAULT_BASELINE)
    parser.add_argument("--verify-input-content", action="store_true",
                        help="Hash all recorded sensor inputs. Default verification checks their sizes and the locked manifest hash.")
    parser.add_argument("--skip-current-source-check", action="store_true",
                        help="Allow intentional source/config changes while still verifying the frozen inputs and baseline artifacts.")
    parser.add_argument("--candidate-results", type=Path,
                        help="Optional candidate results.csv with exactly the same run IDs; emits metric deltas.")
    args = parser.parse_args()

    config = json.loads(args.baseline.read_text(encoding="utf-8"))
    errors = verify(config, args.verify_input_content, not args.skip_current_source_check)
    if not errors and args.candidate_results:
        errors.extend(compare(config, args.candidate_results))
    if errors:
        for error in errors:
            print(f"FAIL: {error}", file=sys.stderr)
        return 1
    print(f"PASS: {config['baseline_id']}")
    print(f"valid development runs: {len(config['valid_development_runs'])}")
    print(f"diagnostic GT-reversal runs: {len(config['diagnostic_gt_reversal_runs'])}")
    print(f"fixed failure cases: {len(config['failure_cases'])}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
