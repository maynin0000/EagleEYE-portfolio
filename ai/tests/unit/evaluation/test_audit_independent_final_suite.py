import importlib.util
from pathlib import Path
import sys


SCRIPT = Path(__file__).resolve().parents[3] / "scripts" / "audit_independent_final_suite.py"
sys.path.insert(0, str(SCRIPT.parent))
SPEC = importlib.util.spec_from_file_location("audit_independent_final_suite", SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
SPEC.loader.exec_module(MODULE)


LOCK = {"status": "frozen", "development_gates_passed": True,
        "code_commit": "abc", "model_sha256": "model", "config_sha256": "config",
        "evaluation_sha256": "evaluation", "frozen_at": "2026-09-21T00:00:00Z"}


def test_empty_manifest_fails_coverage_and_frozen_versions(tmp_path):
    result = MODULE.audit({"schema_version": 1, "runs": []}, {}, [],
                          raw_root=tmp_path, export_root=tmp_path)
    assert not result["passed"]
    assert "no_independent_test_runs" in result["reasons"]
    assert "versions_not_frozen" in result["reasons"]


def test_development_run_cannot_be_promoted_to_final_test(tmp_path):
    run = {"run_id": "used", "batch_id": "dev", "scenario": "straight",
           "split": "test", "tuned_on_this_run": False,
           "raw_path": "used", "input_path": "used.json"}
    result = MODULE.audit({"schema_version": 1, "runs": [run]}, LOCK,
                          [{"batch_id": "dev", "runs": [{"run_id": "used"}]}],
                          raw_root=tmp_path, export_root=tmp_path, check_raw=False)
    assert "development_data_reused" in result["runs"][0]["reasons"]


def test_complete_contract_requires_measured_metrics(tmp_path):
    runs = [{"run_id": f"{name}-{index}", "batch_id": f"new-{name}-{index}",
             "scenario": name, "split": "test", "tuned_on_this_run": False,
             "raw_path": name, "input_path": name + ".json"}
            for name in MODULE.REQUIRED_SCENARIOS for index in (1, 2)]
    results = {"runs": [{"run_id": row["run_id"], "passed": True,
                         "metrics": {group: {"count": 1} for group in MODULE.REQUIRED_RESULT_GROUPS}}
                        for row in runs]}
    report = MODULE.audit({"schema_version": 1, "runs": runs}, LOCK, [],
                          raw_root=tmp_path, export_root=tmp_path,
                          result_report=results, check_raw=False)
    assert report["passed"]
    results["runs"][0]["metrics"]["identity"] = None
    report = MODULE.audit({"schema_version": 1, "runs": runs}, LOCK, [],
                          raw_root=tmp_path, export_root=tmp_path,
                          result_report=results, check_raw=False)
    assert not report["passed"]
    assert "unmeasured:identity" in report["runs"][0]["reasons"]
