"""Replay >=15 second development runs without modifying recordings or calibration."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", default="yolo11n.pt")
    parser.add_argument("--run", action="append", help="Optional exact run ID(s)")
    parser.add_argument("--candidate-confidence", type=float, default=0.15)
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument(
        "--center-calibration",
        type=Path,
        default=ROOT / "ai/configs/fusion_mapping/vehicle_center_calibration_v2.json",
    )
    parser.add_argument(
        "--sensor-rig-calibration",
        type=Path,
        default=ROOT / "ai/configs/fusion_mapping/sensor_rig_calibration.json",
    )
    parser.add_argument("--disable-sensor-rig-calibration", action="store_true")
    parser.add_argument(
        "--reassociation-config",
        type=Path,
        default=ROOT / "ai/configs/fusion_mapping/track_reassociation.json",
    )
    args = parser.parse_args()
    if not 0 <= args.candidate_confidence <= 1:
        raise SystemExit("--candidate-confidence must be in the [0, 1] range")
    threshold_suffix = f"conf{round(args.candidate_confidence * 1000):03d}"
    output = args.output_dir or (
        ROOT / "ai/runs/evaluation-20260918" / f"{Path(args.model).stem}-{threshold_suffix}"
    )
    output.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, PYTHONIOENCODING="utf-8", YOLO_CONFIG_DIR=str(output / "ultralytics"),
               MPLCONFIGDIR=str(output / "matplotlib"), YOLO_AUTOINSTALL="false")
    audit = json.loads((ROOT / "ai/runs/audit/run-review-20260918/run_audit.json").read_text(encoding="utf-8"))
    selected = [r for r in audit if r["common_seconds"] >= 15 and (not args.run or r["run_id"] in args.run)]
    selected.sort(key=lambda r: (r["run_id"] < "20260918-163800", r["run_id"]))
    provenance = {"model": args.model, "model_sha256": hashlib.sha256((ROOT / args.model).read_bytes()).hexdigest(),
                  "candidate_confidence": args.candidate_confidence,
                  "center_calibration": str(args.center_calibration),
                  "sensor_rig_calibration": (
                      None if args.disable_sensor_rig_calibration else str(args.sensor_rig_calibration)
                  ),
                  "reassociation_config": str(args.reassociation_config),
                  "device": "cpu", "output_hz": 5, "runs": [], "kind": "development_validation"}
    provenance["packages"] = subprocess.check_output([sys.executable, "-m", "pip", "freeze"], text=True).splitlines()
    for entry in selected:
        run = ROOT / "ros2/runs" / entry["batch"] / entry["run_id"]
        target = output / entry["run_id"]
        target.mkdir(parents=True, exist_ok=True)
        print(f"START {entry['run_id']}", flush=True)
        stages = [
            ["validate_lidar_association.py", str(run), "--model", str(ROOT / args.model), "--device", "cpu",
             "--candidate-confidence", str(args.candidate_confidence),
             "--center-calibration", str(args.center_calibration),
             "--sensor-rig-calibration", str(args.sensor_rig_calibration),
             "--output-dir", str(target)],
            ["validate_vehicle_state.py", str(run), "--associations", str(target / "lidar_vehicle_associations.csv"),
             "--reassociation-config", str(args.reassociation_config),
             "--output", str(target / "vehicle_states.csv")],
        ]
        status = dict(entry)
        for stage in stages:
            script, *arguments = stage
            if script == "validate_lidar_association.py" and args.disable_sensor_rig_calibration:
                arguments.append("--disable-sensor-rig-calibration")
            with (target / f"{Path(script).stem}.log").open("w", encoding="utf-8") as log:
                result = subprocess.run([sys.executable, str(ROOT / "ai/scripts" / script), *arguments],
                                        env=env, stdout=log, stderr=subprocess.STDOUT)
            if result.returncode:
                status["failed_stage"] = script
                print(f"FAIL {entry['run_id']} {script}", flush=True)
                break
        else:
            status["completed"] = True
            print(f"DONE {entry['run_id']}", flush=True)
        provenance["runs"].append(status)
        (output / "provenance.json").write_text(json.dumps(provenance, indent=2, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
