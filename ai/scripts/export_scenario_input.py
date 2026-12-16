"""Convert one recorded run into the scenario regression input format."""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

AI_ROOT = Path(__file__).resolve().parents[1]


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sample_dir", type=Path)
    parser.add_argument("--scenario-id", required=True)
    parser.add_argument("--associations", type=Path, required=True)
    parser.add_argument("--states", type=Path, required=True)
    parser.add_argument(
        "--ground-truth",
        type=Path,
        default=None,
        help=(
            "다중 객체 표준 GT CSV. columns: timestamp_ns, gt_object_id, relative_x, "
            "relative_y, position_x, position_y, velocity_x, velocity_y, heading_rad"
        ),
    )
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--manifest-id", default=None, help="재현에 사용한 data catalog manifest ID")
    parser.add_argument(
        "--performance",
        type=Path,
        default=None,
        help="processing_performance.json. lidar_mapping 단계의 집계 p95 지연을 읽는다.",
    )
    parser.add_argument(
        "--gt-object-id",
        default="suspect",
        help="gt.csv의 sus_* 열이 가리키는 대상 객체 ID",
    )
    parser.add_argument(
        "--gt-track-map",
        action="append",
        default=[],
        metavar="FUSION_TRACK_ID=GT_OBJECT_ID",
        help="다중 차량 run에서 Fusion Track ID와 GT 객체 ID를 연결한다. 반복 지정 가능.",
    )
    parser.add_argument("--description", default="")
    return parser.parse_args()


def _read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(encoding="utf-8-sig", newline="") as source:
        return list(csv.DictReader(source))


def _ground_truth(
    sample_dir: Path,
    path: Path | None,
    default_object_id: str,
) -> list[dict[str, object]]:
    """Read explicit standard GT or the scenario panel's native GT layout."""

    if path is not None:
        return [
            {
                "timestamp_ns": int(row["timestamp_ns"]),
                "gt_object_id": row["gt_object_id"],
                "relative_x": float(row["relative_x"]),
                "relative_y": float(row["relative_y"]),
                "position_x": float(row["position_x"]),
                "position_y": float(row["position_y"]),
                "velocity_x": float(row["velocity_x"]),
                "velocity_y": float(row["velocity_y"]),
                "heading_rad": float(row["heading_rad"]),
            }
            for row in _read_csv(path)
        ]

    rows = []
    for row in _read_csv(sample_dir / "target_gt" / "gt.csv"):
        rows.append(
            {
                "timestamp_ns": int(row["t_sim_us"]) * 1000,
                "relative_x": float(row["rel_x"]),
                "relative_y": float(row["rel_y"]),
                "position_x": float(row["sus_x"]),
                "position_y": float(row["sus_y"]),
                "velocity_x": float(row["sus_vx"]) / 3.6,
                "velocity_y": float(row["sus_vy"]) / 3.6,
                "heading_rad": math.radians(float(row["sus_yaw"])),
                "gt_object_id": default_object_id,
            }
        )

    npc_path = sample_dir / "npc_gt" / "gt.csv"
    if npc_path.is_file():
        for row in _read_csv(npc_path):
            rows.append(
                {
                    "timestamp_ns": int(row["t_sim_us"]) * 1000,
                    "relative_x": float(row["rel_x"]),
                    "relative_y": float(row["rel_y"]),
                    "position_x": float(row["npc_x"]),
                    "position_y": float(row["npc_y"]),
                    "velocity_x": float(row["npc_vx"]) / 3.6,
                    "velocity_y": float(row["npc_vy"]) / 3.6,
                    "heading_rad": math.radians(float(row["npc_yaw"])),
                    "gt_object_id": row["npc_id"],
                }
            )
    return sorted(rows, key=lambda row: (int(row["timestamp_ns"]), str(row["gt_object_id"])))


def _ground_truth_description(sample_dir: Path, explicit: Path | None) -> str:
    if explicit is not None:
        return explicit.name
    sources = ["target_gt/gt.csv"]
    if (sample_dir / "npc_gt" / "gt.csv").is_file():
        sources.append("npc_gt/gt.csv")
    return "+".join(sources)


def _stage_latency_p95_ms(path: Path | None) -> float | None:
    """Read the fusion mapping stage latency. Runs keep only the aggregate."""

    if path is None:
        return None
    payload = json.loads(path.read_text(encoding="utf-8"))
    return payload["lidar_mapping"]["latency_ms"]["p95"]


def _gt_track_map(values: list[str]) -> dict[int, str]:
    mapping: dict[int, str] = {}
    for value in values:
        track_id_text, separator, object_id = value.partition("=")
        if not separator or not object_id:
            raise ValueError(f"invalid --gt-track-map value: {value!r}")
        track_id = int(track_id_text)
        if track_id in mapping:
            raise ValueError(f"duplicate Fusion Track ID in --gt-track-map: {track_id}")
        mapping[track_id] = object_id
    return mapping


def main() -> int:
    args = parse_args()
    association_rows = _read_csv(args.associations)
    associations = {
        (int(row["timestamp_ns"]), int(row["track_id"])): row
        for row in association_rows
    }
    states = _read_csv(args.states)
    ground_truth_rows = _ground_truth(args.sample_dir, args.ground_truth, args.gt_object_id)
    ground_truth_object_ids = {str(row["gt_object_id"]) for row in ground_truth_rows}
    if not states:
        print("no vehicle state row found", flush=True)
        return 2

    ticks_path = args.states.with_suffix(".ticks.csv")
    cycle_timestamps = sorted({int(row["timestamp_ns"]) for row in
                               (_read_csv(ticks_path) if ticks_path.exists() else states)})
    estimates: list[dict[str, object]] = []
    assignments: list[dict[str, object]] = []
    unmatched = 0
    initializing = 0
    gt_track_map = _gt_track_map(args.gt_track_map)
    for state in states:
        timestamp_ns = int(state["timestamp_ns"])
        camera_track_id = int(state.get("camera_track_id") or state["track_id"])
        source_timestamp_ns = int(state.get("source_timestamp_ns") or timestamp_ns)
        association = associations.get((source_timestamp_ns, camera_track_id))
        fixed_rate_state = bool(state.get("source_timestamp_ns"))
        if fixed_rate_state:
            matched = state.get("relative_x") not in (None, "") and state.get("relative_y") not in (None, "")
        else:
            matched = association is not None and association["lidar_matched"].lower() == "true"
        if not matched:
            unmatched += 1
            continue
        if state["velocity_x"] == "" or state["velocity_y"] == "":
            # 첫 관측은 velocity_valid=false 다. 0 으로 채우면 속도 오차가 왜곡된다.
            initializing += 1
            continue
        fusion_track_id = int(state.get("fusion_track_id", state["track_id"]))
        gt_object_id = gt_track_map.get(fusion_track_id)
        if gt_object_id is None and len(ground_truth_object_ids) == 1:
            gt_object_id = next(iter(ground_truth_object_ids))
        estimate = {
            "timestamp_ns": timestamp_ns,
            "track_id": fusion_track_id,
            "relative_x": float(state["relative_x"] if state.get("relative_x") not in (None, "") else association["center_relative_x"]),
            "relative_y": float(state["relative_y"] if state.get("relative_y") not in (None, "") else association["center_relative_y"]),
            "position_x": float(state["position_x"]),
            "position_y": float(state["position_y"]),
            "velocity_x": float(state["velocity_x"]),
            "velocity_y": float(state["velocity_y"]),
        }
        if state.get("heading_rad") not in (None, ""):
            estimate["heading_rad"] = float(state["heading_rad"])
            if state.get("heading_valid") not in (None, ""):
                estimate["heading_valid"] = state["heading_valid"].lower() == "true"
        if gt_object_id is not None:
            estimate["gt_object_id"] = gt_object_id
        estimates.append(estimate)
        if gt_object_id is not None:
            assignments.append(
                {
                    "timestamp_ns": timestamp_ns,
                    "gt_object_id": gt_object_id,
                    "fusion_track_id": fusion_track_id,
                }
            )

    payload = {
        "fixture_version": 1,
        "scenario_id": args.scenario_id,
        "description": args.description or f"{args.sample_dir.name} 실측 run",
        "construction": (
            f"associations={args.associations.name}, states={args.states.name}, "
            f"gt={_ground_truth_description(args.sample_dir, args.ground_truth)}. "
            f"단위 변환은 evaluate_sensor_mapping.py와 동일하다."
        ),
        "source": {
            "dataset_dir": args.sample_dir.name,
            "manifest_id": args.manifest_id,
            "synthetic": False,
        },
        "expected": None,
        "estimate_count": len(states),
        "estimate_timestamps_ns": cycle_timestamps,
        "estimates": estimates,
        "ground_truth": ground_truth_rows,
        "assignments": assignments,
        "stage_latencies_ms": [],
        "stage_latency_p95_ms": _stage_latency_p95_ms(args.performance),
    }

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"scenario_id={args.scenario_id}")
    print(
        f"cycles={len(cycle_timestamps)} estimates={len(estimates)} "
        f"unmatched={unmatched} initializing={initializing}"
    )
    print(f"ground_truth_rows={len(payload['ground_truth'])}")
    latency = payload["stage_latency_p95_ms"]
    if latency is None:
        print("stage_latency_p95_ms=None: 지연 게이트는 미측정으로 실패 처리된다")
    else:
        print(f"stage_latency_p95_ms={latency} (집계값)")
    print(f"output={args.output.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
