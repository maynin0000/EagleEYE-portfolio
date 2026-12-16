import json
import tempfile
import unittest
from pathlib import Path

from eagleeye_ai.evaluation import (
    MappingError,
    ScenarioDefinition,
    ScenarioGates,
    TrackAssignment,
    count_fusion_id_switches,
    evaluate_scenario,
    load_scenario_regression_config,
)

CONFIG_PATH = Path(__file__).resolve().parents[3] / "configs" / "regression" / "scenario_regression.json"


def gates(**overrides):
    values = {
        "position_mae_m": 0.3,
        "position_p95_m": 0.6,
        "speed_mae_mps": 0.5,
        "speed_p95_mps": 1.0,
        "max_fusion_id_switches": 2,
        "min_mapping_rate": 0.8,
        "max_stage_latency_p95_ms": 200.0,
    }
    values.update(overrides)
    return ScenarioGates(**values)


def definition(gate_values=None):
    return ScenarioDefinition(
        scenario_id="MAP-TEST-01",
        name="test",
        description="단위 테스트용 시나리오",
        requirements=("SIM-03",),
        gates=gate_values or gates(),
        data_status="fixture",
    )


def mapping_error(timestamp_ns, position_error=0.1, speed_error=0.2, track_id=1):
    return MappingError(
        estimated_timestamp_ns=timestamp_ns,
        gt_timestamp_ns=timestamp_ns,
        nearest_gt_timestamp_ns=timestamp_ns,
        nearest_gt_delta_ms=0.0,
        interpolation_span_ms=200.0,
        track_id=track_id,
        relative_position_error_m=position_error,
        map_position_error_m=position_error,
        speed_error_mps=speed_error,
        heading_error_rad=None,
    )


def write_config(payload):
    handle = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False, encoding="utf-8")
    with handle as output:
        json.dump(payload, output)
    return Path(handle.name)


def minimal_payload(**overrides):
    payload = {
        "schema_version": 1,
        "regression_config_version": "test-v1",
        "id_switch_basis": "fusion_track_id",
        "latency_scope": "fusion_mapping",
        "default_gates": {
            "position_mae_m": 0.3,
            "position_p95_m": 0.6,
            "speed_mae_mps": 0.5,
            "speed_p95_mps": 1.0,
            "max_fusion_id_switches": 2,
            "min_mapping_rate": 0.8,
            "max_stage_latency_p95_ms": 200.0,
        },
        "scenarios": [
            {
                "scenario_id": "MAP-A-01",
                "name": "a",
                "description": "a",
                "requirements": [],
                "gate_overrides": {},
                "data_status": "pending_collection",
            }
        ],
    }
    payload.update(overrides)
    return payload


class ScenarioRegressionConfigTest(unittest.TestCase):
    def test_merges_scenario_gate_overrides_onto_defaults(self):
        config = load_scenario_regression_config(CONFIG_PATH)

        occlusion = config.scenario("MAP-OCC-01")
        lane_change = config.scenario("MAP-LC-01")

        self.assertEqual(occlusion.gates.min_mapping_rate, 0.6)
        self.assertEqual(lane_change.gates.min_mapping_rate, 0.8)
        self.assertEqual(occlusion.gates.position_mae_m, lane_change.gates.position_mae_m)

    def test_counts_id_switches_against_fusion_track_id(self):
        config = load_scenario_regression_config(CONFIG_PATH)

        self.assertEqual(config.id_switch_basis, "fusion_track_id")

    def test_keeps_end_to_end_latency_out_of_the_verified_set(self):
        config = load_scenario_regression_config(CONFIG_PATH)

        self.assertIn("NFR-01", config.unverified_requirements)

    def test_raises_for_unknown_scenario_id(self):
        config = load_scenario_regression_config(CONFIG_PATH)

        with self.assertRaises(KeyError):
            config.scenario("MAP-MISSING-01")

    def test_rejects_unsupported_schema_version(self):
        path = write_config(minimal_payload(schema_version=2))

        with self.assertRaises(ValueError):
            load_scenario_regression_config(path)

    def test_rejects_duplicate_scenario_ids(self):
        payload = minimal_payload()
        payload["scenarios"] = payload["scenarios"] * 2
        path = write_config(payload)

        with self.assertRaises(ValueError):
            load_scenario_regression_config(path)

    def test_rejects_empty_scenario_list(self):
        path = write_config(minimal_payload(scenarios=[]))

        with self.assertRaises(ValueError):
            load_scenario_regression_config(path)


class ScenarioGatesTest(unittest.TestCase):
    def test_rejects_mapping_rate_outside_unit_range(self):
        with self.assertRaises(ValueError):
            gates(min_mapping_rate=1.4)

    def test_rejects_negative_id_switch_gate(self):
        with self.assertRaises(ValueError):
            gates(max_fusion_id_switches=-1)

    def test_rejects_non_positive_error_gate(self):
        with self.assertRaises(ValueError):
            gates(position_mae_m=0.0)


class FusionIdSwitchTest(unittest.TestCase):
    def test_counts_switches_within_each_ground_truth_object(self):
        assignments = (
            TrackAssignment(100, "suspect", 1),
            TrackAssignment(100, "npc", 2),
            TrackAssignment(200, "suspect", 1),
            TrackAssignment(200, "npc", 3),
            TrackAssignment(300, "suspect", 4),
        )

        switches, timestamps = count_fusion_id_switches(assignments)

        self.assertEqual(switches, 2)
        self.assertEqual(timestamps, (200, 300))

    def test_does_not_count_a_change_between_two_different_objects(self):
        assignments = (
            TrackAssignment(100, "suspect", 1),
            TrackAssignment(200, "npc", 9),
        )

        switches, timestamps = count_fusion_id_switches(assignments)

        self.assertEqual(switches, 0)
        self.assertEqual(timestamps, ())

    def test_rejects_two_assignments_for_one_object_at_one_timestamp(self):
        assignments = (
            TrackAssignment(100, "suspect", 1),
            TrackAssignment(100, "suspect", 2),
        )

        with self.assertRaises(ValueError):
            count_fusion_id_switches(assignments)

    def test_returns_zero_for_no_assignment(self):
        self.assertEqual(count_fusion_id_switches(()), (0, ()))


class EvaluateScenarioTest(unittest.TestCase):
    def test_passes_when_every_gate_is_met(self):
        timestamps = tuple(range(100, 1100, 100))
        errors = tuple(mapping_error(timestamp) for timestamp in timestamps)
        assignments = tuple(TrackAssignment(timestamp, "suspect", 1) for timestamp in timestamps)

        result = evaluate_scenario(
            definition(),
            errors,
            estimate_count=len(timestamps),
            estimate_timestamps_ns=timestamps,
            assignments=assignments,
            stage_latencies_ms=[50.0] * len(timestamps),
        )

        self.assertTrue(result.passed)
        self.assertEqual(result.failed_gates(), ())
        self.assertEqual(result.failure_timestamps_ns, ())
        self.assertEqual(result.metrics["fusion_id_switches"], 0)

    def test_fails_and_records_timestamp_when_position_error_exceeds_gate(self):
        timestamps = tuple(range(100, 1100, 100))
        errors = tuple(
            mapping_error(timestamp, position_error=5.0 if timestamp == 500 else 0.1)
            for timestamp in timestamps
        )
        assignments = tuple(TrackAssignment(timestamp, "suspect", 1) for timestamp in timestamps)

        result = evaluate_scenario(
            definition(),
            errors,
            estimate_count=len(timestamps),
            estimate_timestamps_ns=timestamps,
            assignments=assignments,
            stage_latencies_ms=[50.0] * len(timestamps),
        )

        self.assertFalse(result.passed)
        self.assertIn(500, result.failure_timestamps_ns)
        self.assertIn("position_p95_m", {gate.name for gate in result.failed_gates()})

    def test_fails_when_id_switch_exceeds_sim_03_threshold(self):
        timestamps = (100, 200, 300, 400)
        errors = tuple(mapping_error(timestamp) for timestamp in timestamps)
        assignments = (
            TrackAssignment(100, "suspect", 1),
            TrackAssignment(200, "suspect", 2),
            TrackAssignment(300, "suspect", 3),
            TrackAssignment(400, "suspect", 4),
        )

        result = evaluate_scenario(
            definition(),
            errors,
            estimate_count=len(timestamps),
            estimate_timestamps_ns=timestamps,
            assignments=assignments,
            stage_latencies_ms=[50.0] * len(timestamps),
        )

        self.assertFalse(result.passed)
        self.assertEqual(result.metrics["fusion_id_switches"], 3)
        self.assertEqual(result.failure_timestamps_ns, (200, 300, 400))

    def test_fails_when_latency_percentile_exceeds_gate(self):
        timestamps = (100, 200)
        errors = tuple(mapping_error(timestamp) for timestamp in timestamps)

        result = evaluate_scenario(
            definition(),
            errors,
            estimate_count=len(timestamps),
            estimate_timestamps_ns=timestamps,
            assignments=tuple(TrackAssignment(t, "suspect", 1) for t in timestamps),
            stage_latencies_ms=[500.0, 600.0],
        )

        self.assertFalse(result.passed)
        self.assertIn("max_stage_latency_p95_ms", {gate.name for gate in result.failed_gates()})

    def test_fails_without_claiming_a_pass_when_nothing_was_measured(self):
        result = evaluate_scenario(
            definition(),
            (),
            estimate_count=0,
            estimate_timestamps_ns=(),
            assignments=(),
            stage_latencies_ms=(),
        )

        self.assertFalse(result.passed)
        unmeasured = {gate.name for gate in result.failed_gates() if gate.measured is None}
        self.assertIn("position_mae_m", unmeasured)
        self.assertIn("max_stage_latency_p95_ms", unmeasured)

    def test_aggregate_latency_takes_precedence_over_samples(self):
        timestamps = (100, 200)
        errors = tuple(mapping_error(timestamp) for timestamp in timestamps)

        result = evaluate_scenario(
            definition(),
            errors,
            estimate_count=len(timestamps),
            estimate_timestamps_ns=timestamps,
            assignments=tuple(TrackAssignment(t, "suspect", 1) for t in timestamps),
            stage_latencies_ms=[500.0, 600.0],
            stage_latency_p95_ms=12.0,
        )

        self.assertEqual(result.metrics["stage_latency_ms"]["p95"], 12.0)
        self.assertEqual(result.metrics["stage_latency_ms"]["source"], "aggregate")
        self.assertNotIn("max_stage_latency_p95_ms", {gate.name for gate in result.failed_gates()})

    def test_measures_latency_gate_from_aggregate_when_no_sample_exists(self):
        timestamps = (100, 200)
        errors = tuple(mapping_error(timestamp) for timestamp in timestamps)

        result = evaluate_scenario(
            definition(),
            errors,
            estimate_count=len(timestamps),
            estimate_timestamps_ns=timestamps,
            assignments=tuple(TrackAssignment(t, "suspect", 1) for t in timestamps),
            stage_latencies_ms=(),
            stage_latency_p95_ms=10.35,
        )

        self.assertTrue(result.passed)

    def test_rejects_negative_aggregate_latency(self):
        with self.assertRaises(ValueError):
            evaluate_scenario(
                definition(),
                (mapping_error(100),),
                estimate_count=1,
                estimate_timestamps_ns=(100,),
                assignments=(TrackAssignment(100, "suspect", 1),),
                stage_latency_p95_ms=-1.0,
            )

    def test_applies_scenario_gate_override(self):
        timestamps = tuple(range(100, 1100, 100))
        errors = tuple(mapping_error(timestamp) for timestamp in timestamps[:7])
        assignments = tuple(TrackAssignment(timestamp, "suspect", 1) for timestamp in timestamps[:7])

        strict = evaluate_scenario(
            definition(),
            errors,
            estimate_count=len(timestamps),
            estimate_timestamps_ns=timestamps,
            assignments=assignments,
            stage_latencies_ms=[50.0] * 7,
        )
        relaxed = evaluate_scenario(
            definition(gates(min_mapping_rate=0.6)),
            errors,
            estimate_count=len(timestamps),
            estimate_timestamps_ns=timestamps,
            assignments=assignments,
            stage_latencies_ms=[50.0] * 7,
        )

        self.assertFalse(strict.passed)
        self.assertTrue(relaxed.passed)


if __name__ == "__main__":
    unittest.main()
