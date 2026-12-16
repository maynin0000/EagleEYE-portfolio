"""Validation plan for calibration-independent sensor-mapping runs."""

from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path


@dataclass(frozen=True, slots=True)
class IndependentRun:
    run_id: str
    scenario_id: str
    split: str
    input_path: Path
    calibration_versions: dict[str, str]


@dataclass(frozen=True, slots=True)
class IndependentRunPlan:
    suite_id: str
    calibration_run_ids: tuple[str, ...]
    minimum_independent_runs: int
    required_scenarios: tuple[str, ...]
    runs: tuple[IndependentRun, ...]

    def coverage(self) -> dict[str, object]:
        observed = {run.scenario_id for run in self.runs}
        missing = tuple(sorted(set(self.required_scenarios) - observed))
        return {
            "run_count": len(self.runs),
            "minimum_independent_runs": self.minimum_independent_runs,
            "required_scenarios": list(self.required_scenarios),
            "observed_scenarios": sorted(observed),
            "missing_scenarios": list(missing),
            "ready": len(self.runs) >= self.minimum_independent_runs and not missing,
        }


def load_independent_run_plan(
    path: Path,
    *,
    data_root: Path | None = None,
    require_inputs: bool = True,
) -> IndependentRunPlan:
    """Load a run plan and reject calibration leakage or incomplete coverage."""

    manifest_path = Path(path).resolve()
    payload = json.loads(manifest_path.read_text(encoding="utf-8"))
    if payload.get("schema_version") != 1:
        raise ValueError("unsupported independent-run manifest schema version")

    minimum = int(payload["minimum_independent_runs"])
    if minimum <= 0:
        raise ValueError("minimum_independent_runs must be positive")
    required_scenarios = tuple(payload["required_scenarios"])
    if not required_scenarios or len(required_scenarios) != len(set(required_scenarios)):
        raise ValueError("required_scenarios must be non-empty and unique")

    calibration_ids = tuple(payload["calibration_run_ids"])
    if len(calibration_ids) != len(set(calibration_ids)):
        raise ValueError("calibration run IDs must be unique")
    calibration_set = set(calibration_ids)
    root = Path(data_root).resolve() if data_root else manifest_path.parent.resolve()
    runs = []
    for entry in payload["runs"]:
        run_id = str(entry["run_id"])
        scenario_id = str(entry["scenario_id"])
        if not run_id or not scenario_id:
            raise ValueError("run_id and scenario_id must not be empty")
        if run_id in calibration_set:
            raise ValueError(f"calibration run cannot be used for independent evaluation: {run_id}")
        split = str(entry["split"])
        if split not in {"validation", "test"}:
            raise ValueError(f"independent run split must be validation or test: {run_id}")
        versions = dict(entry.get("calibration_versions") or {})
        if not versions or any(not key or not value for key, value in versions.items()):
            raise ValueError(f"calibration_versions must be recorded for run: {run_id}")
        input_path = Path(entry["input_path"])
        if input_path.is_absolute():
            raise ValueError(f"input_path must be relative to data root: {run_id}")
        resolved_input = (root / input_path).resolve()
        if root not in resolved_input.parents:
            raise ValueError(f"input_path escapes data root: {run_id}")
        if require_inputs and not resolved_input.is_file():
            raise FileNotFoundError(f"independent run input not found: {resolved_input}")
        runs.append(
            IndependentRun(
                run_id=run_id,
                scenario_id=scenario_id,
                split=split,
                input_path=resolved_input,
                calibration_versions=versions,
            )
        )

    run_ids = [run.run_id for run in runs]
    if len(run_ids) != len(set(run_ids)):
        raise ValueError("independent run IDs must be unique")
    plan = IndependentRunPlan(
        suite_id=str(payload["suite_id"]),
        calibration_run_ids=calibration_ids,
        minimum_independent_runs=minimum,
        required_scenarios=required_scenarios,
        runs=tuple(runs),
    )
    coverage = plan.coverage()
    if not coverage["ready"]:
        raise ValueError(
            "independent-run coverage incomplete: "
            f"runs={coverage['run_count']}/{minimum}, "
            f"missing_scenarios={coverage['missing_scenarios']}"
        )
    return plan
