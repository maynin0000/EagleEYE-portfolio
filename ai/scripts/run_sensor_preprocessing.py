"""Run camera/LiDAR/GPS/IMU preprocessing over collected batches, one directory per run.

Produces the common preprocessing JSONL contract only. No GT is read and no feature
is computed here; `prepare_sensor_tcn_dataset.py` turns these observations into windows.
Each run is isolated: a failing run is recorded and the batch continues.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path


AI_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS = AI_ROOT / "scripts"


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--batch", required=True, action="append", type=Path,
                        help="배치 디렉터리 또는 batch.json. 배치마다 반복한다.")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--device", default="0", help="YOLO device. CPU 는 cpu")
    parser.add_argument("--vehicle-profile", default="2021_Hyundai_G80")
    parser.add_argument("--limit", type=int, default=0,
                        help="배치당 최대 run 수. 0 이면 전부. 부분 실험에 쓴다.")
    parser.add_argument("--keep-video", action="store_true",
                        help="run 마다 주석 mp4 를 남긴다. 대량 변환에서는 켜지 않는다.")
    parser.add_argument("--include-failed", action="store_true",
                        help="배치에서 fail 로 기록된 run 도 변환한다.")
    return parser.parse_args()


def read_json(path: Path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def discover(batch_paths, limit: int, include_failed: bool) -> list[dict]:
    """Collect runs from explicitly named batches; never scan the collection root."""

    runs, seen = [], set()
    for batch_path in batch_paths:
        batch_file = batch_path / "batch.json" if batch_path.is_dir() else batch_path
        if not batch_file.is_file():
            raise SystemExit(f"batch.json was not found at {batch_path}")
        batch = read_json(batch_file)
        selected = 0
        for item in batch.get("runs", []):
            result = item.get("result")
            if result != "ok" and not (include_failed and result == "fail"):
                continue
            path = (batch_file.parent / item["run_dir"]).resolve()
            if not path.is_relative_to(batch_file.parent.resolve()):
                raise SystemExit(f"run path escapes its batch directory: {path}")
            if not path.is_dir():
                continue
            # Batches collected in parallel can produce the same run directory name in
            # the same second, so the directory name alone is not a usable dataset id.
            batch_id = batch.get("batch_id") or batch_file.parent.name
            run_id = f"{batch_id}__{path.name}"
            if run_id in seen:
                raise SystemExit(f"duplicate run id across batches: {run_id}")
            seen.add(run_id)
            meta = read_json(path / "meta.json")
            picked = meta["batch"].get("picked", {})
            runs.append({
                "id": run_id,
                "run_name": path.name,
                "run_dir": path,
                "batch_id": batch.get("batch_id"),
                "batch_result": result,
                "kind": meta["batch"]["kind"],
                "map": meta["config"]["map"],
                "links": list(meta.get("route", {}).get("links", [])),
                "disturbance": picked.get("disturbance", "NONE"),
                "turn_side": picked.get("turn_side"),
                "lane_side": picked.get("lane_side"),
                "lane_change_side": picked.get("lane_change_side"),
            })
            selected += 1
            if limit and selected >= limit:
                break
    if not runs:
        raise SystemExit("no runs were selected")
    return runs


def run_step(command: list[str]) -> tuple[bool, str]:
    finished = subprocess.run(command, capture_output=True, text=True, encoding="utf-8", errors="replace")
    output = (finished.stdout or "") + (finished.stderr or "")
    return finished.returncode == 0, output


def process(run: dict, output_root: Path, args: argparse.Namespace) -> dict:
    target = output_root / run["id"]
    observations = target / "sensor_observations.jsonl"
    if observations.is_file():
        return {"run_id": run["id"], "status": "skipped", "reason": "already converted"}
    target.mkdir(parents=True, exist_ok=True)
    associations = target / "lidar_vehicle_associations.csv"
    states = target / "vehicle_states.csv"
    python = sys.executable
    started = time.perf_counter()

    steps = [
        ("association", [python, str(SCRIPTS / "validate_lidar_association.py"), str(run["run_dir"]),
                         "--output-dir", str(target), "--device", args.device,
                         "--vehicle-profile", args.vehicle_profile]
                        + ([] if args.keep_video else ["--no-video"])),
        ("state", [python, str(SCRIPTS / "validate_vehicle_state.py"), str(run["run_dir"]),
                   "--associations", str(associations), "--output", str(states)]),
        ("export", [python, str(SCRIPTS / "export_preprocessed_observations.py"),
                    "--states", str(states), "--associations", str(associations),
                    "--output", str(observations)]),
    ]
    for name, command in steps:
        succeeded, output = run_step(command)
        if not succeeded:
            return {"run_id": run["id"], "status": "failed", "failed_step": name,
                    "seconds": time.perf_counter() - started, "output": output[-2000:]}

    (target / "source.json").write_text(
        json.dumps({key: (str(value) if isinstance(value, Path) else value)
                    for key, value in run.items()}, ensure_ascii=False, indent=2),
        encoding="utf-8")
    count = sum(1 for line in observations.read_text(encoding="utf-8").splitlines() if line.strip())
    return {"run_id": run["id"], "status": "converted", "observations": count,
            "seconds": time.perf_counter() - started}


def main() -> int:
    args = parse_args()
    if args.limit < 0:
        raise SystemExit("--limit must be non-negative")
    runs = discover(args.batch, args.limit, args.include_failed)
    args.output.mkdir(parents=True, exist_ok=True)
    results = []
    started = time.perf_counter()
    for index, run in enumerate(runs, start=1):
        result = process(run, args.output, args)
        results.append(result)
        elapsed = time.perf_counter() - started
        print(f"[{index}/{len(runs)}] {run['id']} {result['status']}"
              f" obs={result.get('observations', '-')}"
              f" {result.get('seconds', 0):.1f}s  elapsed={elapsed / 60:.1f}min", flush=True)

    converted = [r for r in results if r["status"] == "converted"]
    report = {
        "batches": [str(path.resolve()) for path in args.batch],
        "selected_runs": len(runs),
        "converted": len(converted),
        "skipped": sum(r["status"] == "skipped" for r in results),
        "failed": sum(r["status"] == "failed" for r in results),
        "total_observations": sum(r.get("observations", 0) for r in converted),
        "seconds_per_run": (sum(r["seconds"] for r in converted) / len(converted)) if converted else None,
        "total_minutes": (time.perf_counter() - started) / 60,
        "results": results,
    }
    (args.output / "preprocessing_report.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(json.dumps({key: value for key, value in report.items() if key != "results"},
                     ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
