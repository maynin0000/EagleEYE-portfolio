"""Validate map-state track reassociation with deterministic occlusion scenarios."""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path


AI_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(AI_ROOT / "src"))

from eagleeye_ai.fusion_mapping import (
    MapStateTrackReassociator,
    TrackObservation,
    load_track_reassociation_config,
    load_vehicle_state_filter_config,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--config",
        type=Path,
        default=AI_ROOT / "configs" / "fusion_mapping" / "track_reassociation.json",
    )
    parser.add_argument(
        "--filter-config",
        type=Path,
        default=AI_ROOT / "configs" / "fusion_mapping" / "vehicle_state_filter.json",
    )
    parser.add_argument("--output-dir", type=Path, default=AI_ROOT / "runs" / "story157")
    return parser.parse_args()


def _record(rows, scenario, logical_ids, decisions):
    for logical_id, decision in zip(logical_ids, decisions):
        rows.append(
            {
                "scenario": scenario,
                "timestamp_ns": decision.timestamp_ns,
                "logical_target_id": logical_id,
                "camera_track_id": decision.camera_track_id,
                "fusion_track_id": decision.fusion_track_id,
                "previous_camera_track_id": decision.previous_camera_track_id,
                "reassociated": decision.reassociated,
                "is_new_track": decision.is_new_track,
                "score": decision.score,
                "predicted_distance_m": decision.predicted_distance_m,
                "prediction_gate_m": decision.prediction_gate_m,
                "memory_age_ms": decision.memory_age_ms,
                "appearance_distance": decision.appearance_distance,
                "reason": decision.reason,
            }
        )


def main() -> int:
    args = parse_args()
    config = load_track_reassociation_config(args.config)
    filter_config = load_vehicle_state_filter_config(args.filter_config)
    active_filter = (
        filter_config.constant_velocity
        if filter_config.active_model == "CV"
        else filter_config.constant_acceleration
    )
    state_prediction_seconds = active_filter.max_prediction_gap_seconds
    rows = []
    appearance_a = (1.0, 0.0)
    appearance_b = (0.0, 1.0)

    gap_results = {}
    for index, gap_seconds in enumerate((0.5, 1.0, 2.0, 3.0), start=1):
        manager = MapStateTrackReassociator(config.policy)
        initial = manager.assign(
            0,
            [TrackObservation(10, 0.0, 0.0, 2.0, 0.0, "A", 0.0, appearance_a)],
        )[0]
        recovered = manager.assign(
            round(gap_seconds * 1_000_000_000),
            [
                TrackObservation(
                    100 + index,
                    2.0 * gap_seconds,
                    0.0,
                    2.0,
                    0.0,
                    "A",
                    0.0,
                    appearance_a,
                )
            ],
        )[0]
        scenario = f"gap_{gap_seconds:.1f}s"
        _record(rows, scenario, ("vehicle-a",), (initial,))
        _record(rows, scenario, ("vehicle-a",), (recovered,))
        gap_results[f"{gap_seconds:.1f}"] = {
            "same_fusion_id": recovered.fusion_track_id == initial.fusion_track_id,
            "reassociated": recovered.reassociated,
            "memory_age_ms": recovered.memory_age_ms,
        }

    timeout = MapStateTrackReassociator(config.policy)
    timeout_initial = timeout.assign(
        0,
        [TrackObservation(1, 0.0, 0.0, appearance=appearance_a)],
    )[0]
    timeout_late = timeout.assign(
        3_001_000_000,
        [TrackObservation(2, 0.0, 0.0, appearance=appearance_a)],
    )[0]
    _record(rows, "gap_over_3s", ("vehicle-a",), (timeout_initial,))
    _record(rows, "gap_over_3s", ("vehicle-a",), (timeout_late,))

    crossing = MapStateTrackReassociator(config.policy)
    crossing_initial = crossing.assign(
        0,
        [
            TrackObservation(10, -3.0, 0.0, 1.0, 0.0, "A", 0.0, appearance_a),
            TrackObservation(20, 3.0, 0.0, -1.0, 0.0, "A", 3.141592653589793, appearance_b),
        ],
    )
    _record(rows, "three_second_crossing", ("vehicle-a", "vehicle-b"), crossing_initial)
    crossing_recovered = crossing.assign(
        3_000_000_000,
        [
            TrackObservation(220, 0.0, 0.0, -1.0, 0.0, "A", 3.141592653589793, appearance_b),
            TrackObservation(110, 0.0, 0.0, 1.0, 0.0, "A", 0.0, appearance_a),
        ],
    )
    _record(rows, "three_second_crossing", ("vehicle-b", "vehicle-a"), crossing_recovered)
    crossing_correct = (
        crossing_recovered[0].fusion_track_id == crossing_initial[1].fusion_track_id
        and crossing_recovered[1].fusion_track_id == crossing_initial[0].fusion_track_id
    )

    appearance_gate = MapStateTrackReassociator(config.policy)
    appearance_initial = appearance_gate.assign(
        0,
        [TrackObservation(1, 0.0, 0.0, appearance=appearance_a)],
    )[0]
    appearance_rejected = appearance_gate.assign(
        2_000_000_000,
        [TrackObservation(2, 0.0, 0.0, appearance=(-1.0, 0.0))],
    )[0]
    _record(rows, "appearance_rejection", ("vehicle-a",), (appearance_initial,))
    _record(rows, "appearance_rejection", ("different-vehicle",), (appearance_rejected,))

    ambiguous = MapStateTrackReassociator(config.policy)
    ambiguous_initial = ambiguous.assign(
        0,
        [TrackObservation(1, -1.0, 0.0), TrackObservation(2, 1.0, 0.0)],
    )
    ambiguous_observation = ambiguous.assign(
        2_000_000_000,
        [TrackObservation(3, 0.0, 0.0)],
    )[0]
    _record(rows, "ambiguous_rejection", ("vehicle-a", "vehicle-b"), ambiguous_initial)
    _record(rows, "ambiguous_rejection", ("unknown-vehicle",), (ambiguous_observation,))

    recovered_gap_count = sum(
        result["same_fusion_id"] and result["reassociated"]
        for result in gap_results.values()
    )
    crossing_ids = {decision.fusion_track_id for decision in crossing_recovered}
    summary = {
        "reassociation_config_version": config.version,
        "max_missing_seconds": config.policy.max_missing_seconds,
        "retirement_seconds": config.policy.retirement_seconds,
        "physical_state_prediction_seconds": state_prediction_seconds,
        "kinematic_reinitialization_seconds": (
            config.policy.kinematic_reinitialization_seconds
        ),
        "max_prediction_distance_m": config.policy.max_prediction_distance_m,
        "prediction_distance_growth_mps": (
            config.policy.prediction_distance_growth_mps
        ),
        "max_appearance_distance": config.policy.max_appearance_distance,
        "gap_results": gap_results,
        "required_gap_recovery_count": recovered_gap_count,
        "required_gap_case_count": len(gap_results),
        "three_second_boundary_inclusive": gap_results["3.0"]["same_fusion_id"],
        "over_three_seconds_creates_new_id": (
            timeout_late.fusion_track_id != timeout_initial.fusion_track_id
        ),
        "crossing_ids_correct": crossing_correct,
        "one_to_one_assignment": len(crossing_ids) == len(crossing_recovered),
        "different_appearance_rejected": (
            appearance_rejected.fusion_track_id != appearance_initial.fusion_track_id
        ),
        "ambiguous_candidate_rejected": ambiguous_observation.reason
        == "AMBIGUOUS_CANDIDATES_NEW_TRACK",
        "synthetic_false_reassociation_count": sum(
            (
                timeout_late.fusion_track_id == timeout_initial.fusion_track_id,
                appearance_rejected.fusion_track_id == appearance_initial.fusion_track_id,
                not crossing_correct,
                ambiguous_observation.reason != "AMBIGUOUS_CANDIDATES_NEW_TRACK",
            )
        ),
        "identity_memory_is_longer_than_state_prediction": (
            config.policy.max_missing_seconds > state_prediction_seconds
        ),
        "lifecycle_thresholds_ordered": (
            state_prediction_seconds
            < config.policy.kinematic_reinitialization_seconds
            <= config.policy.max_missing_seconds
            <= config.policy.retirement_seconds
        ),
    }
    summary["passed"] = (
        summary["required_gap_recovery_count"] == summary["required_gap_case_count"]
        and summary["three_second_boundary_inclusive"]
        and summary["over_three_seconds_creates_new_id"]
        and summary["crossing_ids_correct"]
        and summary["one_to_one_assignment"]
        and summary["different_appearance_rejected"]
        and summary["ambiguous_candidate_rejected"]
        and summary["synthetic_false_reassociation_count"] == 0
        and summary["identity_memory_is_longer_than_state_prediction"]
        and summary["lifecycle_thresholds_ordered"]
    )

    args.output_dir.mkdir(parents=True, exist_ok=True)
    timeline_path = args.output_dir / "reassociation_timeline.csv"
    summary_path = args.output_dir / "summary.json"
    with timeline_path.open("w", encoding="utf-8-sig", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    summary_path.write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps(summary, ensure_ascii=False, indent=2))
    print(f"timeline={timeline_path.resolve()}")
    print(f"summary={summary_path.resolve()}")
    return 0 if summary["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
