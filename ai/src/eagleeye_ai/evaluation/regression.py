"""Scenario regression gates for sensor mapping runs."""

from __future__ import annotations

from dataclasses import dataclass
import json
from math import isfinite
from pathlib import Path
from typing import Iterable, Sequence

import numpy as np

from .sensor_mapping import MappingError, summarize_mapping_errors


@dataclass(frozen=True, slots=True)
class ScenarioGates:
    """Pass criteria applied to one scenario."""

    position_mae_m: float
    position_p95_m: float
    speed_mae_mps: float
    speed_p95_mps: float
    max_fusion_id_switches: int
    min_mapping_rate: float
    max_stage_latency_p95_ms: float

    def __post_init__(self) -> None:
        positive = (
            self.position_mae_m,
            self.position_p95_m,
            self.speed_mae_mps,
            self.speed_p95_mps,
            self.max_stage_latency_p95_ms,
        )
        if any(value <= 0 or not isfinite(value) for value in positive):
            raise ValueError("error and latency gates must be finite and positive")
        if self.max_fusion_id_switches < 0:
            raise ValueError("fusion ID switch gate must be non-negative")
        if not 0 <= self.min_mapping_rate <= 1:
            raise ValueError("mapping rate gate must be in [0, 1]")


@dataclass(frozen=True, slots=True)
class ScenarioDefinition:
    scenario_id: str
    name: str
    description: str
    requirements: tuple[str, ...]
    gates: ScenarioGates
    data_status: str


@dataclass(frozen=True, slots=True)
class ScenarioRegressionConfig:
    version: str
    id_switch_basis: str
    latency_scope: str
    unverified_requirements: dict[str, str]
    scenarios: tuple[ScenarioDefinition, ...]

    def scenario(self, scenario_id: str) -> ScenarioDefinition:
        for definition in self.scenarios:
            if definition.scenario_id == scenario_id:
                return definition
        raise KeyError(f"unknown scenario ID: {scenario_id}")


@dataclass(frozen=True, slots=True)
class TrackAssignment:
    """Which fusion track carried one ground-truth object at one timestamp."""

    timestamp_ns: int
    gt_object_id: str
    fusion_track_id: int

    def __post_init__(self) -> None:
        if self.fusion_track_id < 0:
            raise ValueError("fusion track ID must be non-negative")
        if not self.gt_object_id:
            raise ValueError("ground-truth object ID must not be empty")


@dataclass(frozen=True, slots=True)
class GateResult:
    name: str
    measured: float | None
    limit: float
    comparison: str
    passed: bool
    note: str | None = None


@dataclass(frozen=True, slots=True)
class ScenarioResult:
    scenario_id: str
    passed: bool
    metrics: dict[str, object]
    gate_results: tuple[GateResult, ...]
    failure_timestamps_ns: tuple[int, ...]

    def failed_gates(self) -> tuple[GateResult, ...]:
        return tuple(gate for gate in self.gate_results if not gate.passed)


def load_scenario_regression_config(path: Path) -> ScenarioRegressionConfig:
    """Read the versioned scenario regression config and merge per-scenario overrides."""

    payload = json.loads(Path(path).read_text(encoding="utf-8"))
    if payload.get("schema_version") != 1:
        raise ValueError("unsupported scenario regression schema version")
    defaults = payload["default_gates"]
    scenarios = []
    for entry in payload["scenarios"]:
        merged = dict(defaults)
        merged.update(entry.get("gate_overrides") or {})
        scenarios.append(
            ScenarioDefinition(
                scenario_id=entry["scenario_id"],
                name=entry["name"],
                description=entry["description"],
                requirements=tuple(entry.get("requirements", ())),
                gates=ScenarioGates(**merged),
                data_status=entry["data_status"],
            )
        )
    if not scenarios:
        raise ValueError("scenario regression config must define at least one scenario")
    ids = [definition.scenario_id for definition in scenarios]
    if len(ids) != len(set(ids)):
        raise ValueError("scenario IDs must be unique")
    return ScenarioRegressionConfig(
        version=payload["regression_config_version"],
        id_switch_basis=payload["id_switch_basis"],
        latency_scope=payload["latency_scope"],
        unverified_requirements=dict(payload.get("unverified_requirements", {})),
        scenarios=tuple(scenarios),
    )


def count_fusion_id_switches(assignments: Iterable[TrackAssignment]) -> tuple[int, tuple[int, ...]]:
    """Count fusion track ID changes per ground-truth object, not across objects."""

    rows = sorted(assignments, key=lambda row: (row.gt_object_id, row.timestamp_ns))
    if len({(row.gt_object_id, row.timestamp_ns) for row in rows}) != len(rows):
        raise ValueError("one ground-truth object must not have two assignments at one timestamp")
    switches = 0
    timestamps: list[int] = []
    for previous, current in zip(rows, rows[1:]):
        if previous.gt_object_id != current.gt_object_id:
            continue
        if previous.fusion_track_id != current.fusion_track_id:
            switches += 1
            timestamps.append(current.timestamp_ns)
    return switches, tuple(sorted(timestamps))


def _percentile(values: Sequence[float], percentile: float) -> float | None:
    if not values:
        return None
    return float(np.percentile(values, percentile))


def _gate(name: str, measured: float | None, limit: float, comparison: str) -> GateResult:
    if measured is None:
        return GateResult(name, None, limit, comparison, False, "측정값 없음")
    passed = measured <= limit if comparison == "<=" else measured >= limit
    return GateResult(name, measured, limit, comparison, passed, None)


def evaluate_scenario(
    definition: ScenarioDefinition,
    errors: Iterable[MappingError],
    *,
    estimate_count: int,
    estimate_timestamps_ns: Iterable[int] = (),
    assignments: Iterable[TrackAssignment] = (),
    stage_latencies_ms: Sequence[float] = (),
    stage_latency_p95_ms: float | None = None,
) -> ScenarioResult:
    """Measure one scenario and decide pass or fail against its gates.

    Runs that persist only an aggregate stage latency pass it as
    ``stage_latency_p95_ms``; it takes precedence over ``stage_latencies_ms``.
    """

    error_rows = tuple(errors)
    summary = summarize_mapping_errors(
        error_rows,
        estimate_count=estimate_count,
        estimate_timestamps_ns=estimate_timestamps_ns,
    )
    switches, switch_timestamps = count_fusion_id_switches(assignments)
    latency_p50 = _percentile(stage_latencies_ms, 50)
    latency_p95 = _percentile(stage_latencies_ms, 95)
    if stage_latency_p95_ms is not None:
        if not isfinite(stage_latency_p95_ms) or stage_latency_p95_ms < 0:
            raise ValueError("stage latency p95 must be finite and non-negative")
        latency_p95 = float(stage_latency_p95_ms)

    position = summary["map_position_m"]
    speed = summary["speed_mps"]
    gates = definition.gates
    gate_results = (
        _gate("position_mae_m", position["mae"] if position else None, gates.position_mae_m, "<="),
        _gate("position_p95_m", position["p95"] if position else None, gates.position_p95_m, "<="),
        _gate("speed_mae_mps", speed["mae"] if speed else None, gates.speed_mae_mps, "<="),
        _gate("speed_p95_mps", speed["p95"] if speed else None, gates.speed_p95_mps, "<="),
        _gate("max_fusion_id_switches", float(switches), float(gates.max_fusion_id_switches), "<="),
        _gate("min_mapping_rate", float(summary["match_rate"]), gates.min_mapping_rate, ">="),
        _gate("max_stage_latency_p95_ms", latency_p95, gates.max_stage_latency_p95_ms, "<="),
    )

    over_position = tuple(
        row.estimated_timestamp_ns
        for row in error_rows
        if row.map_position_error_m > gates.position_p95_m
    )
    over_speed = tuple(
        row.estimated_timestamp_ns for row in error_rows if row.speed_error_mps > gates.speed_p95_mps
    )
    failure_timestamps = tuple(sorted(set(over_position + over_speed + switch_timestamps)))

    metrics = dict(summary)
    metrics["fusion_id_switches"] = switches
    metrics["fusion_id_switch_timestamps_ns"] = list(switch_timestamps)
    metrics["stage_latency_ms"] = (
        None
        if latency_p95 is None
        else {
            "p50": latency_p50,
            "p95": latency_p95,
            "count": len(stage_latencies_ms),
            "source": "aggregate" if stage_latency_p95_ms is not None else "samples",
        }
    )
    return ScenarioResult(
        scenario_id=definition.scenario_id,
        passed=all(gate.passed for gate in gate_results),
        metrics=metrics,
        gate_results=gate_results,
        failure_timestamps_ns=failure_timestamps,
    )
