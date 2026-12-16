#!/usr/bin/env python3
"""Evaluate a multi-vehicle scenario input with per-object GT metrics."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import sys

AI_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(AI_ROOT / "src"))

from eagleeye_ai.evaluation import (
    EstimatedMapping,
    GroundTruthMapping,
    VisibilitySample,
    evaluate_multi_vehicle,
    load_multi_vehicle_evaluation_config,
    summarize_detection_associations,
)


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="export_scenario_input.py가 만든 JSON")
    parser.add_argument("--annotations", type=Path, help="수동 검수한 GT 객체별 평가·가시성 시간 구간 JSON")
    parser.add_argument(
        "--associations",
        type=Path,
        help="카메라 추적 차량별 LiDAR 연결 결과 CSV (기본: 입력 JSON 옆 파일 자동 검색)",
    )
    parser.add_argument(
        "--frame-sync",
        type=Path,
        help="Camera-LiDAR 동기화 CSV (기본: associations 옆 frame_sync.csv)",
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=AI_ROOT / "configs" / "regression" / "multi_vehicle_evaluation.json",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=AI_ROOT / "runs" / "story214",
    )
    return parser.parse_args(argv)


def _estimates(payload: dict) -> list[EstimatedMapping]:
    return [
        EstimatedMapping(
            timestamp_ns=int(row["timestamp_ns"]),
            track_id=int(row["track_id"]),
            relative_x=float(row["relative_x"]),
            relative_y=float(row["relative_y"]),
            position_x=float(row["position_x"]),
            position_y=float(row["position_y"]),
            velocity_x=float(row["velocity_x"]),
            velocity_y=float(row["velocity_y"]),
            heading_rad=(
                None if row.get("heading_rad") in (None, "") else float(row["heading_rad"])
            ),
            heading_valid=(
                None if row.get("heading_valid") is None else bool(row["heading_valid"])
            ),
        )
        for row in payload["estimates"]
    ]


def _ground_truth(payload: dict) -> list[GroundTruthMapping]:
    return [
        GroundTruthMapping(
            timestamp_ns=int(row["timestamp_ns"]),
            relative_x=float(row["relative_x"]),
            relative_y=float(row["relative_y"]),
            position_x=float(row["position_x"]),
            position_y=float(row["position_y"]),
            velocity_x=float(row["velocity_x"]),
            velocity_y=float(row["velocity_y"]),
            heading_rad=float(row["heading_rad"]),
            gt_object_id=str(row["gt_object_id"]),
        )
        for row in payload["ground_truth"]
    ]


def _visibility(payload: dict) -> list[VisibilitySample]:
    return [
        VisibilitySample(
            timestamp_ns=int(row["timestamp_ns"]),
            gt_object_id=str(row["gt_object_id"]),
            visible=bool(row["visible"]),
        )
        for row in payload.get("visibility", ())
    ]


def _interval_annotations(payload: dict, annotations: dict):
    if annotations.get("schema_version") != 1:
        raise ValueError("unsupported annotation schema version")
    intervals = annotations.get("intervals")
    if not isinstance(intervals, list) or not intervals:
        raise ValueError("annotations require nonempty intervals")
    known_ids = {str(row["gt_object_id"]) for row in payload["ground_truth"]}
    parsed = []
    for row in intervals:
        object_id = str(row["gt_object_id"])
        start, end = int(row["start_timestamp_ns"]), int(row["end_timestamp_ns"])
        if object_id not in known_ids or start > end:
            raise ValueError("annotation object or interval is invalid")
        if not isinstance(row.get("evaluable"), bool) or not isinstance(row.get("visible"), bool):
            raise ValueError("annotation evaluable and visible must be booleans")
        parsed.append((object_id, start, end, row["evaluable"], row["visible"]))
    frames = sorted(set(payload.get("estimate_timestamps_ns", ())) |
                    {int(row["timestamp_ns"]) for row in payload["estimates"]})
    evaluable = set()
    visibility = []
    for timestamp_ns in frames:
        for object_id in known_ids:
            matches = [row for row in parsed
                       if row[0] == object_id and row[1] <= timestamp_ns <= row[2]]
            if len(matches) > 1:
                raise ValueError(f"overlapping annotations for {object_id} at {timestamp_ns}")
            if matches and matches[0][3]:
                evaluable.add((timestamp_ns, object_id))
                visibility.append(VisibilitySample(timestamp_ns, object_id, matches[0][4]))
    if not evaluable:
        raise ValueError("no evaluable GT frames covered by annotations")
    return evaluable, visibility


def _object_rows(summary: dict) -> list[dict[str, object]]:
    rows = []
    for object_id, result in summary["objects"].items():
        def metric(group: str, field: str):
            values = result.get(group)
            return None if values is None else values[field]

        rows.append(
            {
                "gt_object_id": object_id,
                "expected_sample_count": result["expected_sample_count"],
                "matched_sample_count": result["matched_sample_count"],
                "mapping_rate": result["mapping_rate"],
                "gt_vehicle_state_coverage_rate": result["gt_vehicle_state_coverage_rate"],
                "observable_mapping_rate": result["observable_mapping_rate"],
                "position_mae_m": metric("map_position_m", "mae"),
                "position_p95_m": metric("map_position_m", "p95"),
                "position_max_m": metric("map_position_m", "max"),
                "speed_mae_mps": metric("speed_mps", "mae"),
                "speed_p95_mps": metric("speed_mps", "p95"),
                "speed_max_mps": metric("speed_mps", "max"),
                "heading_mae_deg": metric("heading_deg", "mae"),
                "heading_p95_deg": metric("heading_deg", "p95"),
                "heading_max_deg": metric("heading_deg", "max"),
                "id_switch_count": result["id_switch_count"],
                "fragment_count": result["fragment_count"],
                "short_gap_recovery_rate": result["short_gap_recovery"]["rate"],
                "occlusion_recovery_rate": result["occlusion_recovery"]["rate"],
            }
        )
    return rows


def _write_csv(path: Path, rows: list[dict[str, object]], fieldnames: list[str]) -> None:
    with path.open("w", encoding="utf-8-sig", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def _read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(encoding="utf-8-sig", newline="") as source:
        return list(csv.DictReader(source))


def _association_paths(args: argparse.Namespace) -> tuple[Path, Path] | None:
    associations = args.associations or args.input.with_name("lidar_vehicle_associations.csv")
    frame_sync = args.frame_sync or associations.with_name("frame_sync.csv")
    available = associations.is_file(), frame_sync.is_file()
    if available == (False, False) and args.associations is None and args.frame_sync is None:
        return None
    if not all(available):
        missing = associations if not available[0] else frame_sync
        raise FileNotFoundError(f"Camera-LiDAR evaluation input is missing: {missing}")
    return associations, frame_sync


def main(argv=None) -> int:
    args = parse_args(argv)
    payload = json.loads(args.input.read_text(encoding="utf-8-sig"))
    if payload.get("fixture_version") != 1:
        raise ValueError("unsupported scenario input version")
    config = load_multi_vehicle_evaluation_config(args.config)
    evaluable = None
    visibility = _visibility(payload)
    if args.annotations:
        evaluable, visibility = _interval_annotations(
            payload, json.loads(args.annotations.read_text(encoding="utf-8-sig"))
        )
    summary = evaluate_multi_vehicle(
        _estimates(payload),
        _ground_truth(payload),
        frame_timestamps_ns=payload.get("estimate_timestamps_ns", ()),
        visibility_samples=visibility,
        evaluable_samples=evaluable,
        config=config,
    )
    summary["camera_lidar_association"] = None
    association_paths = _association_paths(args)
    if association_paths is not None:
        associations, frame_sync = association_paths
        summary["camera_lidar_association"] = summarize_detection_associations(
            _read_csv(associations), _read_csv(frame_sync)
        )
    summary["source"] = {
        "input": str(args.input.resolve()),
        "scenario_id": payload.get("scenario_id"),
        "run_id": (payload.get("source") or {}).get("dataset_dir"),
        "synthetic": (payload.get("source") or {}).get("synthetic"),
        "annotations": str(args.annotations.resolve()) if args.annotations else None,
        "associations": str(association_paths[0].resolve()) if association_paths else None,
        "frame_sync": str(association_paths[1].resolve()) if association_paths else None,
    }

    args.output_dir.mkdir(parents=True, exist_ok=True)
    summary_path = args.output_dir / "summary.json"
    assignments_path = args.output_dir / "assignments.csv"
    objects_path = args.output_dir / "objects.csv"
    summary_path.write_text(
        json.dumps(summary, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    _write_csv(
        assignments_path,
        summary["assignments"],
        ["timestamp_ns", "gt_object_id", "fusion_track_id", "distance_m"],
    )
    object_rows = _object_rows(summary)
    _write_csv(objects_path, object_rows, list(object_rows[0]) if object_rows else ["gt_object_id"])

    print(f"objects={summary['gt_object_count']} frames={summary['frame_count']}")
    association = summary["camera_lidar_association"]
    if association is None:
        print("camera_lidar_association_rate=None: association/sync CSV not provided")
    elif association["association_rate"] is None:
        print("camera_lidar_association_rate=None: no tracked camera vehicles on valid sync frames")
    else:
        print(
            f"camera_lidar_association_rate={association['association_rate']:.6f} "
            f"matched={association['lidar_matched_sample_count']}/"
            f"{association['detected_vehicle_sample_count']}"
        )
    print(
        f"gt_vehicle_state_coverage_rate={summary['gt_vehicle_state_coverage_rate']:.6f} "
        f"id_switches={summary['fusion_id_switch_count']} "
        f"false_tracks={summary['false_track_sample_count']}"
    )
    if summary["observable_mapping_rate"] is None:
        print("observable_mapping_rate=None: visibility annotation not provided")
    else:
        print(f"observable_mapping_rate={summary['observable_mapping_rate']:.6f}")
    print(f"summary={summary_path.resolve()}")
    print(f"objects_csv={objects_path.resolve()}")
    print(f"assignments={assignments_path.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
