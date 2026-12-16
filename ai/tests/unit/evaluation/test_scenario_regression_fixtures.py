import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from eagleeye_ai.evaluation import (
    EstimatedMapping,
    GroundTruthMapping,
    TrackAssignment,
    evaluate_scenario,
    load_scenario_regression_config,
    match_and_measure,
)

AI_ROOT = Path(__file__).resolve().parents[3]
CONFIG_PATH = AI_ROOT / "configs" / "regression" / "scenario_regression.json"
FIXTURE_DIR = AI_ROOT / "tests" / "fixtures" / "scenario_regression"
VIOLATION_DIR = FIXTURE_DIR / "violations"
CLI_PATH = AI_ROOT / "scripts" / "run_scenario_regression.py"


def load_fixture(path):
    return json.loads(path.read_text(encoding="utf-8"))


def run_fixture(payload):
    config = load_scenario_regression_config(CONFIG_PATH)
    estimates = [
        EstimatedMapping(
            row["timestamp_ns"],
            row["track_id"],
            row["relative_x"],
            row["relative_y"],
            row["position_x"],
            row["position_y"],
            row["velocity_x"],
            row["velocity_y"],
            row.get("gt_object_id"),
        )
        for row in payload["estimates"]
    ]
    ground_truth = [
        GroundTruthMapping(
            row["timestamp_ns"],
            row["relative_x"],
            row["relative_y"],
            row["position_x"],
            row["position_y"],
            row["velocity_x"],
            row["velocity_y"],
            row["heading_rad"],
            row.get("gt_object_id", "suspect"),
        )
        for row in payload["ground_truth"]
    ]
    assignments = [
        TrackAssignment(row["timestamp_ns"], row["gt_object_id"], row["fusion_track_id"])
        for row in payload["assignments"]
    ]
    return evaluate_scenario(
        config.scenario(payload["scenario_id"]),
        match_and_measure(estimates, ground_truth),
        estimate_count=payload["estimate_count"],
        estimate_timestamps_ns=payload["estimate_timestamps_ns"],
        assignments=assignments,
        stage_latencies_ms=payload["stage_latencies_ms"],
    )


def run_cli(*arguments):
    with tempfile.TemporaryDirectory() as output_dir:
        return subprocess.run(
            [sys.executable, str(CLI_PATH), "--output-dir", output_dir, *arguments],
            capture_output=True,
            text=True,
        )


class ScenarioFixtureTest(unittest.TestCase):
    def test_every_core_scenario_has_a_baseline_fixture(self):
        config = load_scenario_regression_config(CONFIG_PATH)
        fixture_ids = {load_fixture(path)["scenario_id"] for path in FIXTURE_DIR.glob("*.json")}

        for definition in config.scenarios:
            self.assertIn(definition.scenario_id, fixture_ids)

    def test_baseline_fixtures_meet_their_gates(self):
        paths = sorted(FIXTURE_DIR.glob("*.json"))
        self.assertTrue(paths)

        for path in paths:
            with self.subTest(fixture=path.name):
                payload = load_fixture(path)
                self.assertTrue(payload["expected"]["passed"])
                result = run_fixture(payload)
                self.assertTrue(result.passed, result.failed_gates())

    def test_violation_fixture_fails_its_gate_and_records_timestamps(self):
        paths = sorted(VIOLATION_DIR.glob("*.json"))
        self.assertTrue(paths)

        for path in paths:
            with self.subTest(fixture=path.name):
                payload = load_fixture(path)
                self.assertFalse(payload["expected"]["passed"])
                result = run_fixture(payload)
                self.assertFalse(result.passed)
                self.assertTrue(result.failed_gates())
                self.assertTrue(result.failure_timestamps_ns)


class ScenarioRegressionCliTest(unittest.TestCase):
    def test_exits_zero_when_every_baseline_scenario_passes(self):
        completed = run_cli("--fixtures", str(FIXTURE_DIR))

        self.assertEqual(completed.returncode, 0, completed.stdout + completed.stderr)

    def test_exits_one_when_a_gate_is_violated(self):
        violation = sorted(VIOLATION_DIR.glob("*.json"))[0]

        completed = run_cli("--fixture", str(violation))

        self.assertEqual(completed.returncode, 1, completed.stdout + completed.stderr)
        self.assertIn("max_fusion_id_switches", completed.stdout)

    def test_does_not_pick_up_violation_fixtures_from_the_baseline_directory(self):
        completed = run_cli("--fixtures", str(FIXTURE_DIR))

        self.assertNotIn("violation", completed.stdout)

    def test_rejects_manifest_scenario_that_disagrees_with_input(self):
        with tempfile.TemporaryDirectory() as manifest_dir:
            manifest_path = Path(manifest_dir) / "manifest.json"
            manifest_path.write_text(
                json.dumps(
                    {
                        "schema_version": 1,
                        "suite_id": "mismatch",
                        "calibration_run_ids": ["calibration"],
                        "minimum_independent_runs": 1,
                        "required_scenarios": ["MAP-CUR-01"],
                        "runs": [
                            {
                                "run_id": "independent-01",
                                "scenario_id": "MAP-CUR-01",
                                "split": "test",
                                "input_path": "map_str_01.json",
                                "calibration_versions": {"vehicle_state_filter": "v1"},
                            }
                        ],
                    }
                ),
                encoding="utf-8",
            )

            completed = run_cli(
                "--run-manifest",
                str(manifest_path),
                "--data-root",
                str(FIXTURE_DIR),
            )

        self.assertNotEqual(completed.returncode, 0)
        self.assertIn("scenario mismatch", completed.stderr)


if __name__ == "__main__":
    unittest.main()
