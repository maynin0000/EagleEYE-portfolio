import json
import tempfile
import unittest
from pathlib import Path

from eagleeye_ai.evaluation import load_independent_run_plan


class IndependentRunPlanTest(unittest.TestCase):
    def setUp(self):
        self.temp_dir = tempfile.TemporaryDirectory()
        self.root = Path(self.temp_dir.name)
        for name in ("straight.json", "curve.json"):
            (self.root / name).write_text("{}", encoding="utf-8")

    def tearDown(self):
        self.temp_dir.cleanup()

    def write_manifest(self, **overrides):
        payload = {
            "schema_version": 1,
            "suite_id": "independent-v1",
            "calibration_run_ids": ["calibration-01"],
            "minimum_independent_runs": 2,
            "required_scenarios": ["MAP-STR-01", "MAP-CUR-01"],
            "runs": [
                {
                    "run_id": "holdout-01",
                    "scenario_id": "MAP-STR-01",
                    "split": "validation",
                    "input_path": "straight.json",
                    "calibration_versions": {"vehicle_state_filter": "v1"},
                },
                {
                    "run_id": "holdout-02",
                    "scenario_id": "MAP-CUR-01",
                    "split": "test",
                    "input_path": "curve.json",
                    "calibration_versions": {"vehicle_state_filter": "v1"},
                },
            ],
        }
        payload.update(overrides)
        path = self.root / "manifest.json"
        path.write_text(json.dumps(payload), encoding="utf-8")
        return path

    def test_loads_complete_independent_plan(self):
        plan = load_independent_run_plan(self.write_manifest(), data_root=self.root)

        self.assertTrue(plan.coverage()["ready"])
        self.assertEqual([run.run_id for run in plan.runs], ["holdout-01", "holdout-02"])

    def test_rejects_calibration_run_leakage(self):
        runs = json.loads(self.write_manifest().read_text(encoding="utf-8"))["runs"]
        runs[0]["run_id"] = "calibration-01"
        with self.assertRaisesRegex(ValueError, "calibration run"):
            load_independent_run_plan(self.write_manifest(runs=runs), data_root=self.root)

    def test_rejects_incomplete_scenario_coverage(self):
        runs = json.loads(self.write_manifest().read_text(encoding="utf-8"))["runs"][:1]
        with self.assertRaisesRegex(ValueError, "coverage incomplete"):
            load_independent_run_plan(self.write_manifest(runs=runs), data_root=self.root)

    def test_rejects_missing_input_file(self):
        runs = json.loads(self.write_manifest().read_text(encoding="utf-8"))["runs"]
        runs[1]["input_path"] = "missing.json"
        with self.assertRaises(FileNotFoundError):
            load_independent_run_plan(self.write_manifest(runs=runs), data_root=self.root)

    def test_rejects_path_outside_data_root(self):
        runs = json.loads(self.write_manifest().read_text(encoding="utf-8"))["runs"]
        runs[1]["input_path"] = "../outside.json"
        with self.assertRaisesRegex(ValueError, "escapes data root"):
            load_independent_run_plan(
                self.write_manifest(runs=runs), data_root=self.root, require_inputs=False
            )


if __name__ == "__main__":
    unittest.main()
