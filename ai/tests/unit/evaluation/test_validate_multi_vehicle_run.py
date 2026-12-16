from __future__ import annotations

import csv
import hashlib
import importlib.util
import json
from pathlib import Path
import struct


PATH = Path(__file__).parents[3] / "scripts" / "validate_multi_vehicle_run.py"
SPEC = importlib.util.spec_from_file_location("validate_multi_vehicle_run", PATH)
M = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(M)


def _csv(path, fields, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def _packet_file(path, stamps):
    with path.open("wb") as stream:
        for stamp in stamps:
            stream.write(struct.pack("<IQ", 1, stamp) + b"x")


def fixture(tmp_path, reverse_camera=False):
    run = tmp_path / "run-01"
    gt = tmp_path / "gt"
    (run / "context").mkdir(parents=True)
    (run / "ego").mkdir()
    (run / "target_measurements").mkdir()
    gt.mkdir()
    (run / "meta.json").write_text(json.dumps({"config": {"map": "R_KR_PG_K-City"}}))
    first, last = 1_000_000_000, 17_000_000_000
    sensors = {}
    for tag in M.REQUIRED_SENSORS:
        folder = run / ("ego" if tag.startswith(("gps", "imu")) else "target_measurements")
        stamps = [first, last]
        if tag == "camera-4" and reverse_camera:
            stamps = [last, first]
        _packet_file(folder / f"{tag}.bin", stamps)
        sensors[tag] = {"file": f"{tag}.bin", "packets": 2, "first_ns": first,
                        "last_ns": last, "error": None, "gaps": []}
    (run / "context" / "capture_summary.json").write_text(json.dumps({"sensors": sensors, "errors": []}))
    cfg = {"run_id": run.name, "scenario_id": "MAP-MULTI-01", "split": "validation",
           "map": "R_KR_PG_K-City", "ego_id": "0",
           "vehicles": [{"actor_id": "1", "gt_object_id": "a"},
                        {"actor_id": "2", "gt_object_id": "b"}]}
    frames = [first, last]
    rows = [{"timestamp_ns": stamp, "gt_object_id": gid} for stamp in frames for gid in ("a", "b")]
    _csv(gt / "gt_objects.csv", ["timestamp_ns", "gt_object_id"], rows)
    _csv(gt / "ego_gt.csv", ["timestamp_ns", "gt_object_id"],
         [{"timestamp_ns": stamp, "gt_object_id": "0"} for stamp in frames])
    with (gt / "actors.jsonl").open("w") as stream:
        for stamp in frames:
            stream.write(json.dumps({"timestamp_ns": stamp, "states": {}}) + "\n")
    (gt / "events.jsonl").write_text("")
    files = {}
    for path in gt.iterdir():
        files[path.name] = {"sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                            "size": path.stat().st_size}
    meta = {"status": "gt_complete", "config": cfg, "missing_samples": {"a": 0, "b": 0},
            "cleanup_errors": [], "files": files}
    (gt / "meta.json").write_text(json.dumps(meta))
    return run, gt


def native_fixture(tmp_path, missing_last_npc=False):
    run, _ = fixture(tmp_path)
    (run / "target_gt").mkdir()
    (run / "npc_gt").mkdir()
    frames_us = [1_000_000, 17_000_000]
    _csv(
        run / "target_gt" / "gt.csv",
        ["t_sim_us", "tick"],
        [{"t_sim_us": stamp, "tick": index + 1}
         for index, stamp in enumerate(frames_us)],
    )
    npc_frames = frames_us[:1] if missing_last_npc else frames_us
    _csv(
        run / "npc_gt" / "gt.csv",
        ["t_sim_us", "tick", "npc_id"],
        [{"t_sim_us": stamp, "tick": index + 1, "npc_id": "npc_1"}
         for index, stamp in enumerate(npc_frames)],
    )
    (run / "events.jsonl").write_text("", encoding="utf-8")
    return run


def test_accepts_complete_16_second_multi_vehicle_run(tmp_path):
    run, gt = fixture(tmp_path)
    report = M.validate(run, gt)
    assert report["passed"]
    assert report["common_interval_s"] == 16.0


def test_rejects_sensor_timestamp_reversal(tmp_path):
    run, gt = fixture(tmp_path, reverse_camera=True)
    report = M.validate(run, gt)
    failed = {item["name"] for item in report["checks"] if not item["passed"]}
    assert "camera-4_timestamp_monotonic" in failed
    assert not report["passed"]


def test_rejects_incomplete_object_frame_and_short_overlap(tmp_path):
    run, gt = fixture(tmp_path)
    _csv(gt / "gt_objects.csv", ["timestamp_ns", "gt_object_id"],
         [{"timestamp_ns": 1_000_000_000, "gt_object_id": "a"},
          {"timestamp_ns": 2_000_000_000, "gt_object_id": "a"},
          {"timestamp_ns": 2_000_000_000, "gt_object_id": "b"}])
    report = M.validate(run, gt, checksums=False)
    failed = {item["name"] for item in report["checks"] if not item["passed"]}
    assert "gt_every_frame_has_all_targets" in failed
    assert "common_interval_at_least_minimum" in failed


def test_accepts_scenario_panel_target_and_npc_gt_in_one_run(tmp_path):
    run = native_fixture(tmp_path)
    report = M.validate(run)
    assert report["passed"]
    assert report["gt_layout"] == "scenario_panel"
    assert report["target_ids"] == ["suspect", "npc_1"]
    assert report["common_interval_s"] == 16.0


def test_rejects_scenario_panel_run_when_npc_disappears(tmp_path):
    run = native_fixture(tmp_path, missing_last_npc=True)
    report = M.validate(run, checksums=False)
    failed = {item["name"] for item in report["checks"] if not item["passed"]}
    assert "gt_every_frame_has_all_targets" in failed
    assert not report["passed"]
