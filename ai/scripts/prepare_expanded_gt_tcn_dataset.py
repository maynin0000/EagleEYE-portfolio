"""Apply the original GT TCN feature pipeline to all current normal sensor runs.

Uses the run catalog only to select the same collected runs and road-group splits.
All feature values come from target_gt/gt.csv and MGeo, never sensor observations.
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from collections import Counter
from dataclasses import asdict
from pathlib import Path

AI_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(AI_ROOT / "src"))
sys.path.insert(0, str(AI_ROOT / "feature"))

from eagleeye_ai.anomaly import FEATURES, UNITS, load_manifest
from validation.gt_tcn_dataset import PreparationConfig, convert_run, read_json, sha, write_json
from validation.sensor_tcn_dataset import split_groups


def discover(observations_root: Path) -> list[dict]:
    runs = []
    for source_path in sorted(observations_root.glob("*/source.json")):
        source = read_json(source_path)
        if source.get("disturbance", "NONE") != "NONE":
            continue
        run_dir = Path(source["run_dir"])
        if not (run_dir / "target_gt" / "gt.csv").is_file():
            raise ValueError(f"Missing GT for {source_path.parent.name}: {run_dir}")
        with (run_dir / "target_gt" / "gt.csv").open(encoding="utf-8-sig", newline="") as handle:
            gt_rows = list(csv.DictReader(handle))
        meta = read_json(run_dir / "meta.json")
        if meta["batch"]["picked"].get("disturbance", "NONE") != "NONE":
            raise ValueError(f"Source/metadata disturbance mismatch: {run_dir}")
        runs.append({
            "id": source_path.parent.name,
            "path": run_dir,
            "rows": gt_rows,
            "meta": meta,
            "kind": source["kind"],
            "turn_side": source.get("turn_side"),
            "map": source["map"],
            "links": source["links"],
            "gt_links": sorted({row["sus_link"] for row in gt_rows if row.get("sus_link")}),
        })
    if not runs or len({run["id"] for run in runs}) != len(runs):
        raise ValueError("Need normal runs with unique batch-qualified IDs")
    return runs


def prepare(observations_root: Path, output: Path, config: PreparationConfig) -> dict:
    if output.exists() and any(output.iterdir()):
        raise ValueError("Use a new or empty output directory")
    runs = discover(observations_root)
    grouping = split_groups(runs, config.seed)
    output.mkdir(parents=True, exist_ok=True)
    (output / "features").mkdir(exist_ok=True)
    manifest = {
        "source_domain": "gt",
        "normal_label_policy": "disturbance NONE candidate normal; review required",
        "source_run_catalog": str(observations_root.resolve()),
        "sample_hz": 5,
        "feature_order": list(FEATURES),
        "units": list(UNITS),
        "runs": [],
    }
    reports = []
    for index, run in enumerate(runs, 1):
        # Preserve B's route-link grouping, but let the original GT converter use
        # the links actually named by GT when building lane geometry.
        rows, report = convert_run({**run, "links": run["gt_links"]}, config)
        relative = f"features/{run['id']}.jsonl"
        (output / relative).write_text(
            "".join(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n" for row in rows),
            encoding="utf-8",
        )
        reports.append(report)
        if rows:
            manifest["runs"].append({
                "id": run["id"], "group_id": run["group_id"], "split": run["split"],
                "normal": True, "path": relative, "scenario_kind": run["kind"],
                "turn_side": run["turn_side"], "source_run": str(run["path"]),
                "gt_sha256": report["gt_sha256"],
            })
        if index % 25 == 0:
            print(f"converted {index}/{len(runs)}", flush=True)
    write_json(output / "manifest.json", manifest)
    _, _, stats = load_manifest(output / "manifest.json")
    for report in reports:
        report["windows"] = stats.get(report["run_id"], {}).get("windows", 0)
    manifest["runs"] = [item for item in manifest["runs"] if stats[item["id"]]["windows"] > 0]
    write_json(output / "manifest.json", manifest)
    splits, _, _ = load_manifest(output / "manifest.json")
    summary = {
        "source_root": str(observations_root.resolve()),
        "config": asdict(config),
        "grouping": grouping,
        "selected_runs": len(runs),
        "usable_runs": len(manifest["runs"]),
        "usable_runs_by_split": dict(Counter(item["split"] for item in manifest["runs"])),
        "split_windows": {key: len(value["x"]) for key, value in splits.items()},
        "runs_without_windows": [report["run_id"] for report in reports if report["windows"] == 0],
        "source_issues": dict(sum((Counter(report["source_issues"]) for report in reports), Counter())),
        "exclusions": dict(sum((Counter(report["excluded_grid_points"]) for report in reports), Counter())),
        "reports": reports,
    }
    write_json(output / "quality_report.json", summary)
    print(json.dumps({key: value for key, value in summary.items()
                      if key not in ("reports", "runs_without_windows")}, ensure_ascii=False, indent=2))
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--observations-root", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--config", default=AI_ROOT / "configs/anomaly/gt_dataset_v1.json", type=Path)
    args = parser.parse_args()
    prepare(args.observations_root, args.output, PreparationConfig(**read_json(args.config)))


if __name__ == "__main__":
    main()
