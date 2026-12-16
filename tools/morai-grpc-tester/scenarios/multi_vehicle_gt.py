#!/usr/bin/env python3
"""Multi-vehicle spawning and evaluation-only GT for an existing MORAI session.

Sensor recording and panel driving remain in their existing processes.
Use --dry-run to validate a configuration without importing gRPC or connecting.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import time

ACTOR = "morai_sim_api.actor.Actor/"
SIMULATOR = "morai_sim_api.simualtor.Simulator/"
HEADER = ["timestamp_ns", "gt_object_id", "relative_x", "relative_y",
          "position_x", "position_y", "velocity_x", "velocity_y", "heading_rad",
          "bbox_length", "bbox_width", "bbox_height"]


def load_config(path: Path) -> dict:
    cfg = json.loads(path.read_text(encoding="utf-8-sig"))
    for key in ("run_id", "scenario_id", "ego_id"):
        if not isinstance(cfg.get(key), str) or not cfg[key].strip():
            raise ValueError(f"{key}: nonempty string required")
    if cfg.get("split") not in ("calibration", "validation", "test"):
        raise ValueError("split: calibration, validation or test required")
    vehicles = cfg.get("vehicles")
    if not isinstance(vehicles, list) or not vehicles:
        raise ValueError("vehicles: nonempty list required")
    ids = set()
    gt_ids = set()
    for v in vehicles:
        vid = v.get("actor_id")
        gid = v.get("gt_object_id")
        if not all(isinstance(x, str) and x.strip() for x in (vid, gid)):
            raise ValueError("actor_id and gt_object_id must be nonempty strings")
        if vid == cfg["ego_id"] or vid in ids or gid in gt_ids:
            raise ValueError("duplicate ID or ego included as target")
        ids.add(vid)
        gt_ids.add(gid)
        if "spawn" in v:
            sp = v["spawn"]
            if not sp.get("model") or sp.get("mode") not in ("stationary", "npc"):
                raise ValueError("spawn requires model and mode stationary/npc")
            for key in ("position", "rotation"):
                a = sp.get(key)
                if not isinstance(a, list) or len(a) != 3 or not all(
                        isinstance(x, (int, float)) and math.isfinite(x) for x in a):
                    raise ValueError(f"spawn.{key}: three finite numbers required")
            speed = sp.get("speed_kph", 0)
            if not isinstance(speed, (int, float)) or not math.isfinite(speed) or speed < 0:
                raise ValueError("spawn.speed_kph must be finite and nonnegative")
            if sp["mode"] == "stationary" and speed != 0:
                raise ValueError("stationary spawn requires zero speed")
    return cfg


def pose(state):
    transform = state.get("transform")
    if not isinstance(transform, dict) or "location" not in transform or "rotation" not in transform:
        raise ValueError("GT requires transform.location and transform.rotation")
    loc, rot = transform["location"], transform["rotation"]
    return float(loc.get("x", 0)), float(loc.get("y", 0)), math.radians(rot.get("z", 0))


def make_row(stamp, gid, ego, state):
    ex, ey, yaw = pose(ego)
    x, y, heading = pose(state)
    # Do not substitute local velocity for map velocity or invent missing data.
    if "global_velocity" not in state:
        raise ValueError("GT requires global_velocity")
    velocity = state["global_velocity"]
    dx, dy = x - ex, y - ey
    extent = (state.get("bounding_box") or {}).get("extent")
    size = [extent.get(a, 0) * 2 for a in ("y", "x", "z")] if extent is not None else ["", "", ""]
    row = [stamp, gid, dx * math.cos(yaw) + dy * math.sin(yaw),
           -dx * math.sin(yaw) + dy * math.cos(yaw), x, y,
           velocity.get("x", 0) / 3.6, velocity.get("y", 0) / 3.6,
           (heading + math.pi) % (2 * math.pi) - math.pi, *size]
    if any(not math.isfinite(float(v)) for v in row[2:] if v != ""):
        raise ValueError("non-finite GT value")
    return row


def prepare_vehicles(sim, cfg, owned):
    states = sim.states()
    if cfg["ego_id"] not in states:
        raise ValueError(f"ego missing; available actor IDs: {sorted(states)}")
    # Preflight every ID before spawning anything. Never replace existing actors.
    for v in cfg["vehicles"]:
        exists = v["actor_id"] in states
        if "spawn" in v and exists:
            raise ValueError(f"spawn ID already exists: {v['actor_id']}")
        if "spawn" not in v and not exists:
            raise ValueError(f"existing actor missing: {v['actor_id']}")
    for v in cfg["vehicles"]:
        if "spawn" not in v:
            continue
        sp, vid = v["spawn"], v["actor_id"]
        npc = sp["mode"] == "npc"
        sim.call(ACTOR + "SpawnVehicle", {
            "spawn_info": {"actor_info": sim.actor(vid), "model_name": sp["model"],
                           "label": v["gt_object_id"], "is_multi_object_one_mode": False,
                           "transform": {"location": dict(zip("xyz", sp["position"])),
                                         "rotation": dict(zip("xyz", sp["rotation"]))}},
            "velocity": sp.get("speed_kph", 0), "pause": False, "multi_ego": not npc})
        owned.append(vid)
        for method, payload in (("SetPhysics", {"enable": True}),
                                ("SetPause", {"enable": False}),
                                ("SetAI", {"enable": npc}),
                                ("SetVehicleGear", {"gear": "GEAR_MODE_D"})):
            sim.call(ACTOR + method, {"actor_info": sim.actor(vid), **payload})
        if not npc:
            sim.call(ACTOR + "ControlVehicle", {"actor_info": sim.actor(vid),
                     "long_cmd_type": "LONG_CMD_TYPE_THROTTLE", "throttle": 0, "brake": 1})
    deadline = time.monotonic() + 30
    while True:
        states = sim.states()
        missing = [v["actor_id"] for v in cfg["vehicles"] if v["actor_id"] not in states]
        if not missing:
            return
        if time.monotonic() >= deadline:
            raise ValueError(f"spawned actors not visible: {missing}")
        time.sleep(0.2)


class GTWriter:
    def __init__(self, out, cfg):
        self.cfg = cfg
        self.last_stamp = None
        self.frames = 0
        self.counts = {v["gt_object_id"]: 0 for v in cfg["vehicles"]}
        self.missing = dict.fromkeys(self.counts, 0)
        self.files = []
        for name in ("gt_objects.csv", "ego_gt.csv", "actors.jsonl", "events.jsonl"):
            self.files.append((out / name).open("w", encoding="utf-8", newline=""))
        self.objects, self.ego = (csv.writer(f) for f in self.files[:2])
        self.objects.writerow(HEADER)
        self.ego.writerow(HEADER)

    def sample(self, states, before_us, after_us, host_before_ns, host_after_ns):
        if after_us < before_us:
            raise ValueError("simulator clock moved backwards during query")
        stamp = (before_us + after_us) * 500
        if self.last_stamp is not None and stamp <= self.last_stamp:
            raise ValueError("simulator clock stalled or moved backwards")
        self.files[2].write(json.dumps({"timestamp_ns": stamp,
            "sim_before_us": before_us, "sim_after_us": after_us,
            "host_before_ns": host_before_ns, "host_after_ns": host_after_ns,
            "states": states}, ensure_ascii=False) + "\n")
        if self.cfg["ego_id"] not in states:
            raise ValueError("ego disappeared")
        ego = states[self.cfg["ego_id"]]
        ego_row = make_row(stamp, self.cfg["ego_id"], ego, ego)
        rows, absent = [], []
        for v in self.cfg["vehicles"]:
            if v["actor_id"] not in states:
                absent.append(v["gt_object_id"])
            else:
                rows.append(make_row(stamp, v["gt_object_id"], ego, states[v["actor_id"]]))
        self.ego.writerow(ego_row)
        self.objects.writerows(rows)
        for row in rows:
            self.counts[row[1]] += 1
        for gid in absent:
            self.missing[gid] += 1
            self.files[3].write(json.dumps({"timestamp_ns": stamp, "event": "actor_missing",
                                           "gt_object_id": gid}) + "\n")
        self.frames += 1
        self.last_stamp = stamp
        for f in self.files:
            f.flush()

    def close(self):
        for f in self.files:
            f.close()


def run(sim, cfg, out, duration, hz, keep=False):
    out.mkdir(parents=True, exist_ok=False)
    owned, cleanup_errors = [], []
    writer = None
    meta = {"collector_version": "multi-vehicle-gt-v1", "config": cfg,
            "client_key": getattr(sim, "key", None), "target": getattr(sim, "target", None),
            "status": "failed", "sensor_capture": "external; not validated by this tool",
            "units": {"position": "m", "velocity": "m/s", "heading": "rad"},
            "clock": "midpoint of bracketing GetTimestamp epoch microseconds, converted to ns",
            "visibility": "unknown; actor presence is not sensor visibility",
            "requested_hz": hz, "overruns": 0, "started_host_ns": time.time_ns()}
    start = time.monotonic()
    try:
        meta["morai_build"] = sim.call(SIMULATOR + "GetSimulatorVersion").get("value")
        prepare_vehicles(sim, cfg, owned)
        writer = GTWriter(out, cfg)
        start = time.monotonic()
        while time.monotonic() - start < duration:
            tick = time.monotonic()
            host_before = time.time_ns()
            before = int(sim.call(SIMULATOR + "GetTimestamp")["value"])
            states = sim.states()
            after = int(sim.call(SIMULATOR + "GetTimestamp")["value"])
            writer.sample(states, before, after, host_before, time.time_ns())
            elapsed = time.monotonic() - tick
            meta["overruns"] += elapsed > 1 / hz
            time.sleep(max(0, 1 / hz - elapsed))
        meta["status"] = "gt_complete" if all(writer.counts.values()) and not any(writer.missing.values()) else "incomplete"
    except KeyboardInterrupt:
        meta["status"] = "interrupted"
    except Exception as exc:
        meta["error"] = str(exc)
    finally:
        meta["duration_s"] = time.monotonic() - start
        if writer:
            writer.close()
            meta.update(frames=writer.frames, object_samples=writer.counts,
                        missing_samples=writer.missing,
                        actual_hz=writer.frames / max(meta["duration_s"], 1e-9))
        if not keep:
            for vid in reversed(owned):
                try:
                    sim.call(ACTOR + "DestroyActor", sim.actor(vid))
                except Exception as exc:
                    cleanup_errors.append({"actor_id": vid, "error": str(exc)})
        meta.update(spawned_ids=owned, kept_spawned=keep, cleanup_errors=cleanup_errors,
                    finished_host_ns=time.time_ns())
        meta["files"] = {}
        for path in out.iterdir():
            if path.is_file():
                with path.open("rb") as f:
                    digest = hashlib.file_digest(f, "sha256").hexdigest()
                meta["files"][path.name] = {"size": path.stat().st_size, "sha256": digest}
        (out / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")
    return meta


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--target", default="127.0.0.1:7789")
    parser.add_argument("--client-key", required=True)
    parser.add_argument("--duration", type=float, default=60)
    parser.add_argument("--hz", type=float, default=5)
    parser.add_argument("--timeout", type=float, default=2)
    parser.add_argument("--keep-spawned", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args(argv)
    try:
        cfg = load_config(args.config)
        if any(not math.isfinite(v) or v <= 0 for v in (args.duration, args.hz, args.timeout)):
            raise ValueError("duration, hz and timeout must be finite and positive")
    except (ValueError, KeyError, OSError, TypeError) as exc:
        parser.error(str(exc))
    if args.dry_run:
        print(json.dumps(cfg, ensure_ascii=False, indent=2))
        return 0
    import simlib
    sim = simlib.Sim(args.target, args.client_key, args.timeout)
    try:
        meta = run(sim, cfg, args.out, args.duration, args.hz, args.keep_spawned)
        print(json.dumps(meta, ensure_ascii=False, indent=2))
        return 0 if meta["status"] == "gt_complete" and not meta["cleanup_errors"] else 1
    finally:
        sim.close()


if __name__ == "__main__":
    raise SystemExit(main())
