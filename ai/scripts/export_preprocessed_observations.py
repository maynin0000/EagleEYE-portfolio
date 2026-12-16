"""Export sensor-mapping CSV outputs to the common preprocessing JSONL contract."""

from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path


AI_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(AI_ROOT / "src"))

from eagleeye_ai.contracts import join_pipeline_rows, write_observations_jsonl


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--states", type=Path, required=True, help="vehicle_states.csv")
    parser.add_argument("--associations", type=Path, required=True, help="lidar_vehicle_associations.csv")
    parser.add_argument("--output", type=Path, required=True, help="output JSONL path")
    parser.add_argument("--minimum-heading-speed", type=float, default=0.8)
    return parser.parse_args()


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(encoding="utf-8-sig", newline="") as file:
        return list(csv.DictReader(file))


def main() -> int:
    args = parse_args()
    if args.minimum_heading_speed < 0:
        raise ValueError("minimum heading speed must be non-negative")
    observations = join_pipeline_rows(
        read_csv(args.states),
        read_csv(args.associations),
        minimum_heading_speed_mps=args.minimum_heading_speed,
    )
    write_observations_jsonl(args.output, observations)
    print(f"observations={len(observations)}")
    print(f"tracks={len({item.tracking_id for item in observations})}")
    print(f"position_valid={sum(item.position_valid for item in observations)}")
    print(f"speed_valid={sum(item.speed_valid for item in observations)}")
    print(f"heading_valid={sum(item.heading_valid for item in observations)}")
    print(f"output={args.output.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
