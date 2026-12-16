"""Assign sample vehicle states to MGeo lanes and select analysis targets."""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from collections import Counter
from pathlib import Path


AI_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(AI_ROOT / "src"))

from eagleeye_ai.fusion_mapping import assign_lane, segments_from_mgeo, select_target


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sample_dir", type=Path)
    parser.add_argument("--states", type=Path, default=AI_ROOT / "runs" / "story110" / "vehicle_states.csv")
    parser.add_argument("--output", type=Path, default=AI_ROOT / "runs" / "story111" / "target_selection.csv")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    links = json.loads((args.sample_dir / "context" / "mgeo" / "link_set.json").read_text(encoding="utf-8"))
    segments = segments_from_mgeo(links)
    with args.states.open(encoding="utf-8-sig", newline="") as source:
        states = list(csv.DictReader(source))

    previous_vehicle_lane: dict[int, str] = {}
    previous_patrol_lane = None
    rows = []
    for state in states:
        track_id = int(state["track_id"])
        velocity_x = float(state["velocity_x"])
        velocity_y = float(state["velocity_y"])
        speed = math.hypot(velocity_x, velocity_y)
        vehicle_heading = math.atan2(velocity_y, velocity_x) if speed >= 1.0 else None
        vehicle_lane = assign_lane(
            float(state["position_x"]),
            float(state["position_y"]),
            segments,
            heading_rad=vehicle_heading,
            previous_lane_id=previous_vehicle_lane.get(track_id),
        )
        patrol_lane = assign_lane(
            float(state["ego_x"]),
            float(state["ego_y"]),
            segments,
            heading_rad=float(state["ego_heading_rad"]),
            previous_lane_id=previous_patrol_lane,
        )
        decision = select_target(vehicle_lane, patrol_lane)
        if vehicle_lane.lane_id is not None:
            previous_vehicle_lane[track_id] = vehicle_lane.lane_id
        if patrol_lane.lane_id is not None:
            previous_patrol_lane = patrol_lane.lane_id
        rows.append({
            "timestamp_ns": state["timestamp_ns"],
            "track_id": track_id,
            "lane_id": vehicle_lane.lane_id,
            "lane_distance_m": vehicle_lane.distance_m,
            "signed_lateral_distance_m": vehicle_lane.signed_lateral_distance_m,
            "lane_confidence": vehicle_lane.confidence,
            "target_status": decision.status,
            "reason": decision.reason,
            "patrol_lane_id": patrol_lane.lane_id,
        })

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", encoding="utf-8-sig", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]) if rows else [])
        if rows:
            writer.writeheader()
            writer.writerows(rows)
    counts = Counter(row["target_status"] for row in rows)
    lane_changes = sum(a["lane_id"] != b["lane_id"] for a, b in zip(rows, rows[1:]))
    print(f"states={len(rows)} statuses={dict(counts)} lane_changes={lane_changes}")
    print(f"csv={args.output.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
