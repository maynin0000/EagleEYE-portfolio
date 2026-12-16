"""Run scenario regression gates over sensor mapping fixtures or exported runs."""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

AI_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(AI_ROOT / "src"))

from eagleeye_ai.evaluation import (
    EstimatedMapping,
    GroundTruthMapping,
    IndependentRunPlan,
    TrackAssignment,
    evaluate_scenario,
    load_independent_run_plan,
    load_scenario_regression_config,
    match_and_measure,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config",
        type=Path,
        default=AI_ROOT / "configs" / "regression" / "scenario_regression.json",
    )
    parser.add_argument(
        "--fixtures",
        type=Path,
        default=AI_ROOT / "tests" / "fixtures" / "scenario_regression",
        help="시나리오 입력 JSON 디렉터리. 하위 디렉터리는 훑지 않는다.",
    )
    parser.add_argument("--fixture", type=Path, action="append", default=None, help="개별 입력 JSON")
    parser.add_argument(
        "--run-manifest",
        type=Path,
        help="보정에 사용하지 않은 실제 run 목록. 지정하면 fixtures 대신 이 목록만 평가한다.",
    )
    parser.add_argument(
        "--data-root",
        type=Path,
        default=AI_ROOT / "datasets",
        help="run manifest의 상대 input_path 기준 디렉터리",
    )
    parser.add_argument("--output-dir", type=Path, default=AI_ROOT / "runs" / "story158")
    return parser.parse_args()


def _inputs(
    args: argparse.Namespace,
) -> tuple[list[tuple[str | None, str | None, Path]], IndependentRunPlan | None]:
    if args.run_manifest:
        plan = load_independent_run_plan(args.run_manifest, data_root=args.data_root)
        return (
            [(run.run_id, run.scenario_id, run.input_path) for run in plan.runs],
            plan,
        )
    if args.fixture:
        return ([(None, None, path) for path in sorted(args.fixture)], None)
    return ([(None, None, path) for path in sorted(args.fixtures.glob("*.json"))], None)


def _load(path: Path) -> dict:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if payload.get("fixture_version") != 1:
        raise ValueError(f"unsupported fixture version: {path}")
    return payload


def _estimates(
    payload: dict,
    assignments: list[TrackAssignment],
) -> list[EstimatedMapping]:
    assignment_by_track = {
        (row.timestamp_ns, row.fusion_track_id): row.gt_object_id for row in assignments
    }
    return [
        EstimatedMapping(
            timestamp_ns=row["timestamp_ns"],
            track_id=row["track_id"],
            relative_x=row["relative_x"],
            relative_y=row["relative_y"],
            position_x=row["position_x"],
            position_y=row["position_y"],
            velocity_x=row["velocity_x"],
            velocity_y=row["velocity_y"],
            gt_object_id=(
                row.get("gt_object_id")
                or assignment_by_track.get((row["timestamp_ns"], row["track_id"]))
            ),
        )
        for row in payload["estimates"]
    ]


def _ground_truth(payload: dict) -> list[GroundTruthMapping]:
    return [
        GroundTruthMapping(
            timestamp_ns=row["timestamp_ns"],
            relative_x=row["relative_x"],
            relative_y=row["relative_y"],
            position_x=row["position_x"],
            position_y=row["position_y"],
            velocity_x=row["velocity_x"],
            velocity_y=row["velocity_y"],
            heading_rad=row["heading_rad"],
            gt_object_id=row.get("gt_object_id", "suspect"),
        )
        for row in payload["ground_truth"]
    ]


def _assignments(payload: dict) -> list[TrackAssignment]:
    return [
        TrackAssignment(
            timestamp_ns=row["timestamp_ns"],
            gt_object_id=row["gt_object_id"],
            fusion_track_id=row["fusion_track_id"],
        )
        for row in payload["assignments"]
    ]


def main() -> int:
    args = parse_args()
    config = load_scenario_regression_config(args.config)
    paths, independent_plan = _inputs(args)
    if not paths:
        print("no scenario input found", file=sys.stderr)
        return 2

    rows: list[dict[str, object]] = []
    scenarios: list[dict[str, object]] = []
    for run_id, declared_scenario_id, path in paths:
        payload = _load(path)
        if declared_scenario_id and payload["scenario_id"] != declared_scenario_id:
            raise ValueError(
                f"run manifest scenario mismatch for {run_id}: "
                f"declared={declared_scenario_id}, input={payload['scenario_id']}"
            )
        definition = config.scenario(payload["scenario_id"])
        assignments = _assignments(payload)
        errors = match_and_measure(_estimates(payload, assignments), _ground_truth(payload))
        result = evaluate_scenario(
            definition,
            errors,
            estimate_count=payload["estimate_count"],
            estimate_timestamps_ns=payload["estimate_timestamps_ns"],
            assignments=assignments,
            stage_latencies_ms=payload["stage_latencies_ms"],
            stage_latency_p95_ms=payload.get("stage_latency_p95_ms"),
        )
        for gate in result.gate_results:
            rows.append(
                {
                    "scenario_id": result.scenario_id,
                    "source": path.name,
                    "run_id": run_id or "",
                    "gate": gate.name,
                    "measured": "" if gate.measured is None else gate.measured,
                    "comparison": gate.comparison,
                    "limit": gate.limit,
                    "passed": gate.passed,
                    "note": gate.note or "",
                }
            )
        scenarios.append(
            {
                "scenario_id": result.scenario_id,
                "source": path.name,
                "run_id": run_id,
                "data_status": definition.data_status,
                "requirements": list(definition.requirements),
                "passed": result.passed,
                "failed_gates": [gate.name for gate in result.failed_gates()],
                "failure_timestamps_ns": list(result.failure_timestamps_ns),
                "metrics": result.metrics,
            }
        )

    passed = all(entry["passed"] for entry in scenarios)
    independent_summary = None
    if independent_plan is not None:
        passed_count = sum(bool(entry["passed"]) for entry in scenarios)
        independent_summary = {
            **independent_plan.coverage(),
            "passed_run_count": passed_count,
            "pass_rate": passed_count / len(scenarios),
        }
    summary = {
        "regression_config_version": config.version,
        "id_switch_basis": config.id_switch_basis,
        "latency_scope": config.latency_scope,
        "unverified_requirements": config.unverified_requirements,
        "scenario_count": len(scenarios),
        "independent_run_manifest": str(args.run_manifest.resolve()) if args.run_manifest else None,
        "independent_run_summary": independent_summary,
        "passed": passed,
        "scenarios": scenarios,
    }

    args.output_dir.mkdir(parents=True, exist_ok=True)
    results_path = args.output_dir / "scenario_results.csv"
    summary_path = args.output_dir / "summary.json"
    with results_path.open("w", encoding="utf-8-sig", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")

    for entry in scenarios:
        mark = "PASS" if entry["passed"] else "FAIL"
        print(f"{mark} {entry['scenario_id']} ({entry['source']}, data_status={entry['data_status']})")
        for gate in entry["failed_gates"]:
            print(f"     failed gate: {gate}")
        outliers = entry["failure_timestamps_ns"]
        if outliers:
            label = "reproduce at" if not entry["passed"] else "gate 초과 개별 행"
            print(f"     {label} timestamp_ns ({len(outliers)}건): {outliers[:5]}")
    print(f"results={results_path.resolve()}")
    print(f"summary={summary_path.resolve()}")
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
