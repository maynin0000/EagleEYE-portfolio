#!/usr/bin/env python3
"""Validate a scenario-panel multi-vehicle run or its legacy GT sidecar."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path
import struct


PACKET_HEADER = struct.Struct("<IQ")
REQUIRED_SENSORS = ("camera-4", "lidar3d-1", "gps-2", "imu-3")


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _packet_timestamps(path: Path) -> tuple[list[int], str | None]:
    stamps: list[int] = []
    try:
        with path.open("rb") as stream:
            while True:
                header = stream.read(PACKET_HEADER.size)
                if not header:
                    break
                if len(header) != PACKET_HEADER.size:
                    return stamps, "truncated packet header"
                size, stamp = PACKET_HEADER.unpack(header)
                if len(stream.read(size)) != size:
                    return stamps, "truncated packet payload"
                stamps.append(stamp)
    except OSError as exc:
        return stamps, str(exc)
    return stamps, None


def _csv_rows(path: Path) -> list[dict[str, str]]:
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def validate(sensor_run: Path, gt_dir: Path | None = None, minimum_common_s: float = 15.0,
             checksums: bool = True, minimum_targets: int = 2) -> dict:
    gt_dir = sensor_run if gt_dir is None else gt_dir
    native = (gt_dir / "target_gt" / "gt.csv").is_file()
    checks: list[dict] = []

    def check(name: str, passed: bool, detail) -> None:
        checks.append({"name": name, "passed": bool(passed), "detail": detail})

    sensor_meta_path = sensor_run / "meta.json"
    capture_path = sensor_run / "context" / "capture_summary.json"
    gt_meta_path = gt_dir / "meta.json"
    for name, path in (("sensor_meta_exists", sensor_meta_path),
                       ("capture_summary_exists", capture_path),
                       ("gt_meta_exists", gt_meta_path)):
        check(name, path.is_file(), str(path))
    if not all(path.is_file() for path in (sensor_meta_path, capture_path, gt_meta_path)):
        return {"passed": False, "minimum_common_s": minimum_common_s, "checks": checks}

    sensor_meta = json.loads(sensor_meta_path.read_text(encoding="utf-8-sig"))
    capture = json.loads(capture_path.read_text(encoding="utf-8-sig"))
    gt_meta = json.loads(gt_meta_path.read_text(encoding="utf-8-sig"))
    cfg = gt_meta.get("config") or {}
    sensor_map = (sensor_meta.get("config") or {}).get("map")
    if native:
        target_gt_path = gt_dir / "target_gt" / "gt.csv"
        gt_objects_path = gt_dir / "npc_gt" / "gt.csv"
        ego_gt_path = None
        actors_path = None
        events_path = gt_dir / "events.jsonl"
        check("target_gt_exists", target_gt_path.is_file(), str(target_gt_path))
        check("npc_gt_exists", gt_objects_path.is_file() or minimum_targets == 1,
              str(gt_objects_path))
        check("events_exists", events_path.is_file(), str(events_path))
        check("map_configured", bool(sensor_map), sensor_map)
        expected_ids = ["suspect"]
        if gt_objects_path.is_file():
            expected_ids.extend(sorted({row["npc_id"] for row in _csv_rows(gt_objects_path)}))
    else:
        expected_ids = [v.get("gt_object_id") for v in cfg.get("vehicles") or []]
        gt_map = cfg.get("map")
        check("run_id_matches", cfg.get("run_id") == sensor_run.name,
              {"sensor_run": sensor_run.name, "gt_run_id": cfg.get("run_id")})
        check("map_matches", bool(sensor_map) and sensor_map == gt_map,
              {"sensor": sensor_map, "gt": gt_map})
        check("gt_status_complete", gt_meta.get("status") == "gt_complete", gt_meta.get("status"))
        missing = gt_meta.get("missing_samples") or {}
        check("no_actor_missing", all(int(missing.get(gid, 0)) == 0 for gid in expected_ids), missing)
        check("no_cleanup_errors", not gt_meta.get("cleanup_errors"), gt_meta.get("cleanup_errors") or [])
        gt_objects_path = gt_dir / "gt_objects.csv"
        ego_gt_path = gt_dir / "ego_gt.csv"
        actors_path = gt_dir / "actors.jsonl"
        events_path = gt_dir / "events.jsonl"
        for name, path in (("gt_objects_exists", gt_objects_path),
                           ("ego_gt_exists", ego_gt_path),
                           ("actors_raw_exists", actors_path),
                           ("events_exists", events_path)):
            check(name, path.is_file(), str(path))
    check("minimum_targets", len(expected_ids) >= minimum_targets, expected_ids)
    check("unique_target_ids", len(expected_ids) == len(set(expected_ids)), expected_ids)

    gt_interval = None
    gt_frames: list[int] = []
    if native and target_gt_path.is_file():
        target_rows = _csv_rows(target_gt_path)
        npc_rows = _csv_rows(gt_objects_path) if gt_objects_path.is_file() else []
        rows = [
            {"timestamp_ns": int(row["t_sim_us"]) * 1000,
             "gt_object_id": "suspect"}
            for row in target_rows
        ]
        rows.extend(
            {"timestamp_ns": int(row["t_sim_us"]) * 1000,
             "gt_object_id": row["npc_id"]}
            for row in npc_rows
        )
    elif gt_objects_path.is_file():
        rows = _csv_rows(gt_objects_path)
    else:
        rows = []

    if rows:
        pairs: set[tuple[int, str]] = set()
        by_frame: dict[int, set[str]] = {}
        duplicate = False
        for row in rows:
            stamp, gid = int(row["timestamp_ns"]), row["gt_object_id"]
            duplicate |= (stamp, gid) in pairs
            pairs.add((stamp, gid))
            by_frame.setdefault(stamp, set()).add(gid)
        gt_frames = list(by_frame)
        monotonic = all(b > a for a, b in zip(gt_frames, gt_frames[1:]))
        complete_frames = all(ids == set(expected_ids) for ids in by_frame.values())
        check("gt_timestamp_monotonic", monotonic, {"frames": len(gt_frames)})
        check("gt_no_duplicate_object_frame", not duplicate, {"rows": len(rows)})
        check("gt_every_frame_has_all_targets", bool(by_frame) and complete_frames,
              {"frames": len(by_frame), "targets": len(expected_ids)})
        if gt_frames:
            gt_interval = (gt_frames[0], gt_frames[-1])
            check("gt_span", (gt_frames[-1] - gt_frames[0]) / 1e9 >= minimum_common_s,
                  round((gt_frames[-1] - gt_frames[0]) / 1e9, 3))

    if ego_gt_path is not None and ego_gt_path.is_file() and gt_frames:
        ego_stamps = [int(row["timestamp_ns"]) for row in _csv_rows(ego_gt_path)]
        check("ego_gt_matches_object_frames", ego_stamps == gt_frames,
              {"ego_frames": len(ego_stamps), "object_frames": len(gt_frames)})

    if actors_path is not None and actors_path.is_file() and gt_frames:
        actor_stamps = []
        with actors_path.open(encoding="utf-8-sig") as stream:
            for line in stream:
                if line.strip():
                    actor_stamps.append(int(json.loads(line)["timestamp_ns"]))
        check("raw_actor_frames_match", actor_stamps == gt_frames,
              {"raw_frames": len(actor_stamps), "gt_frames": len(gt_frames)})

    intervals: dict[str, tuple[int, int]] = {}
    sensor_hashes: dict[str, str] = {}
    streams = capture.get("sensors") or {}
    check("capture_has_no_errors", not capture.get("errors"), capture.get("errors") or [])
    for tag in REQUIRED_SENSORS:
        info = streams.get(tag) or {}
        rel_dir = "ego" if tag.startswith(("gps", "imu")) else "target_measurements"
        filename = info.get("file") or (tag + ".bin")
        path = sensor_run / rel_dir / filename
        declared = int(info.get("packets") or 0)
        check(f"{tag}_received", declared > 0 and path.is_file(),
              {"packets": declared, "file": str(path), "error": info.get("error")})
        if declared <= 0 or not path.is_file():
            continue
        stamps, error = _packet_timestamps(path)
        check(f"{tag}_packet_file_valid", error is None and len(stamps) == declared,
              {"parsed": len(stamps), "declared": declared, "error": error})
        reversals = sum(b < a for a, b in zip(stamps, stamps[1:]))
        check(f"{tag}_timestamp_monotonic", reversals == 0, {"reversals": reversals})
        if stamps:
            intervals[tag] = (stamps[0], stamps[-1])
        if checksums:
            sensor_hashes[str(path.relative_to(sensor_run))] = _sha256(path)

    common_s = None
    all_intervals = dict(intervals)
    if gt_interval:
        all_intervals["gt"] = gt_interval
    if len(intervals) == len(REQUIRED_SENSORS) and gt_interval:
        start = max(value[0] for value in all_intervals.values())
        end = min(value[1] for value in all_intervals.values())
        common_s = max(0.0, (end - start) / 1e9)
    check("common_interval_at_least_minimum", common_s is not None and common_s >= minimum_common_s,
          {"seconds": None if common_s is None else round(common_s, 3),
           "minimum": minimum_common_s})

    gt_hashes: dict[str, str] = {}
    if checksums:
        if native:
            for path in (target_gt_path, gt_objects_path, events_path):
                if path.is_file():
                    gt_hashes[str(path.relative_to(gt_dir))] = _sha256(path)
            check("gt_files_hashable", len(gt_hashes) == 3, sorted(gt_hashes))
        else:
            declared_files = gt_meta.get("files") or {}
            mismatched = []
            for name, declared_info in declared_files.items():
                path = gt_dir / name
                actual = _sha256(path) if path.is_file() else None
                gt_hashes[name] = actual
                if actual != declared_info.get("sha256"):
                    mismatched.append(name)
            check("gt_checksums_match", not mismatched, mismatched)

    return {
        "passed": all(item["passed"] for item in checks),
        "gt_layout": "scenario_panel" if native else "sidecar",
        "sensor_run": str(sensor_run.resolve()),
        "gt_dir": str(gt_dir.resolve()),
        "minimum_common_s": minimum_common_s,
        "common_interval_s": None if common_s is None else round(common_s, 6),
        "target_ids": expected_ids,
        "intervals_ns": {key: {"first": value[0], "last": value[1]}
                         for key, value in all_intervals.items()},
        "checksums": {"sensor": sensor_hashes, "gt": gt_hashes} if checksums else None,
        "checks": checks,
    }


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sensor_run", type=Path)
    parser.add_argument(
        "gt_dir",
        type=Path,
        nargs="?",
        default=None,
        help="legacy sidecar directory; omit for scenario-panel target_gt/npc_gt",
    )
    parser.add_argument("--minimum-common-seconds", type=float, default=15.0)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--skip-checksums", action="store_true")
    args = parser.parse_args(argv)
    if args.minimum_common_seconds <= 0:
        parser.error("--minimum-common-seconds must be positive")
    report = validate(args.sensor_run, args.gt_dir, args.minimum_common_seconds,
                      checksums=not args.skip_checksums)
    text = json.dumps(report, ensure_ascii=False, indent=2)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text + "\n", encoding="utf-8")
    print(text)
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
