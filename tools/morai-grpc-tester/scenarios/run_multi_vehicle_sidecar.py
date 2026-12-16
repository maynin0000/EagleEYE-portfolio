#!/usr/bin/env python3
"""Wait for a control-panel run, record multi-vehicle GT, then validate both."""
from __future__ import annotations

import argparse
import importlib.util
import json
import os
from pathlib import Path, PurePosixPath
import socket
import subprocess
import sys
import time
from urllib.request import urlopen

import multi_vehicle_gt as gt


REPOSITORY = Path(__file__).resolve().parents[3]


def panel_state(url: str) -> dict:
    with urlopen(url.rstrip("/") + "/api/state", timeout=2) as response:
        return json.load(response)


def local_run_path(value: str) -> Path:
    path = PurePosixPath(value)
    if os.name == "nt" and len(path.parts) >= 3 and path.parts[1] == "mnt":
        return Path(path.parts[2].upper() + ":\\", *path.parts[3:])
    return Path(value)


def target_candidates(requested: str) -> list[str]:
    if requested != "auto":
        return [requested]
    candidates = []
    configured = os.environ.get("MORAI_GRPC_TARGET")
    if configured:
        candidates.append(configured)
    if os.environ.get("WSL_DISTRO_NAME"):
        try:
            route = subprocess.run(
                ["ip", "route", "show", "default"], check=False, capture_output=True,
                text=True, timeout=2).stdout.split()
            if "via" in route:
                candidates.append(route[route.index("via") + 1] + ":7789")
        except (OSError, subprocess.SubprocessError, ValueError):
            pass
        try:
            for line in Path("/etc/resolv.conf").read_text().splitlines():
                if line.startswith("nameserver "):
                    candidates.append(line.split()[1] + ":7789")
                    break
        except OSError:
            pass
    candidates.append("127.0.0.1:7789")
    return list(dict.fromkeys(candidates))


def connect(targets: list[str], client_key: str, timeout: float):
    # Keep dry-run/help and pure tests free of the optional gRPC dependency.
    import simlib

    errors = []
    for target in targets:
        sim = simlib.Sim(target, client_key, timeout)
        try:
            sim.call(gt.SIMULATOR + "GetSimulatorVersion")
            return sim
        except Exception as exc:  # the next candidate may be the Windows host
            errors.append(f"{target}: {exc}")
            sim.close()
    raise RuntimeError("MORAI gRPC connection failed: " + " | ".join(errors))


def wait_for_new_run(panel: str, initial_run: str | None, timeout: float) -> dict:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        state = panel_state(panel)
        if state.get("status") == "RUNNING" and state.get("run_dir") != initial_run:
            return state
        time.sleep(0.2)
    raise TimeoutError(f"no new RUNNING panel session within {timeout:g}s")


def wait_for_finish(panel: str, run_dir: str, timeout: float) -> dict:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        state = panel_state(panel)
        if state.get("run_dir") == run_dir and state.get("status") not in ("STARTING", "RUNNING"):
            return state
        time.sleep(0.5)
    raise TimeoutError(f"panel session did not finish within {timeout:g}s")


def load_validator():
    path = REPOSITORY / "ai" / "scripts" / "validate_multi_vehicle_run.py"
    spec = importlib.util.spec_from_file_location("validate_multi_vehicle_run", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--template", type=Path, required=True)
    parser.add_argument("--panel", default="http://127.0.0.1:8820")
    parser.add_argument("--target", default="auto", help="MORAI host:port or auto")
    parser.add_argument("--client-key", default="eagleeye-scenario")
    parser.add_argument("--duration", type=float, default=20.0)
    parser.add_argument("--hz", type=float, default=5.0)
    parser.add_argument("--start-timeout", type=float, default=180.0)
    parser.add_argument("--finish-timeout", type=float, default=240.0)
    parser.add_argument("--rpc-timeout", type=float, default=2.0)
    parser.add_argument("--output-root", type=Path,
                        default=REPOSITORY / "ai" / "datasets" / "multi_vehicle")
    parser.add_argument("--minimum-common-seconds", type=float, default=15.0)
    args = parser.parse_args(argv)
    if args.duration < args.minimum_common_seconds:
        parser.error("--duration must be at least --minimum-common-seconds")

    config = gt.load_config(args.template)
    initial = panel_state(args.panel)
    if not initial.get("connected"):
        raise RuntimeError("control panel is not connected to MORAI")
    print("waiting for a new panel run; press Start in the control panel", flush=True)
    state = wait_for_new_run(args.panel, initial.get("run_dir"), args.start_timeout)
    sensor_run_value = state["run_dir"]
    run_id = PurePosixPath(sensor_run_value).name
    config["run_id"] = run_id
    # Fail on a dead gRPC session before reserving an output directory.
    sim = connect(target_candidates(args.target), args.client_key, args.rpc_timeout)
    run_root = args.output_root / run_id
    gt_dir = run_root / "target_gt"
    try:
        run_root.mkdir(parents=True, exist_ok=False)
        (run_root / "resolved_config.json").write_text(
            json.dumps(config, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        meta = gt.run(sim, config, gt_dir, args.duration, args.hz)
    finally:
        sim.close()
    print(json.dumps(meta, ensure_ascii=False, indent=2), flush=True)
    if meta.get("status") != "gt_complete" or meta.get("cleanup_errors"):
        return 1

    wait_for_finish(args.panel, sensor_run_value, args.finish_timeout)
    sensor_run = local_run_path(sensor_run_value)
    validator = load_validator()
    report = validator.validate(sensor_run, gt_dir, args.minimum_common_seconds)
    report_path = run_root / "quality_report.json"
    report_path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                           encoding="utf-8")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    print(f"quality report: {report_path}")
    return 0 if report["passed"] else 1


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, ValueError, RuntimeError, TimeoutError, socket.error) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        raise SystemExit(2)
