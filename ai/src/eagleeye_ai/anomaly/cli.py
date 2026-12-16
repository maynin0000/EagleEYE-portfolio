"""Small reproducible local experiment CLI, not a ROS deployment node."""
import argparse
import json
from pathlib import Path

import numpy as np
import torch

from .data import load_manifest
from .model import FEATURES, UNITS
from .runtime import Predictor, train


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False), encoding="utf-8")


def make_demo(output):
    """Artificial signals only: successful demo does not validate road performance."""
    output = Path(output)
    if output.exists() and any(output.iterdir()):
        raise ValueError("Demo output must be a new or empty directory")
    output.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(2026)
    runs = []
    for index, split in enumerate(["train"] * 6 + ["validation"] * 2 + ["test"] * 4):
        normal = index < 10
        t = np.arange(160) * .2
        phase = rng.uniform(0, 6)
        d = .1 * np.sin(t * .3 + phase)
        longitudinal = 8 + rng.uniform(-2, 2) + .3 * np.sin(t * .2 + phase)
        if not normal:
            d = 2 * np.sin(t * 2 + phase)
            longitudinal += 5 * np.sin(t * 2)
        v_lat = np.gradient(d, .2)
        values = np.column_stack([d, longitudinal, v_lat, np.gradient(longitudinal, .2),
                                  np.gradient(v_lat, .2), np.arctan2(v_lat, longitudinal),
                                  np.zeros(len(t))])
        rows = [{"timestamp_ns": index * 100_000_000_000 + n * 200_000_000,
                 "tracking_id": "demo-car", "features": dict(zip(FEATURES, row.tolist())),
                 "valid": dict.fromkeys(FEATURES, True), "behavior": -1}
                for n, row in enumerate(values)]
        name = f"demo-{index}.jsonl"
        (output / name).write_text("\n".join(json.dumps(row) for row in rows) + "\n", encoding="utf-8")
        runs.append({"id": f"demo-{index}", "group_id": f"demo-{index}", "split": split,
                     "normal": normal, "path": name})
    manifest = {"synthetic": True, "sample_hz": 5, "feature_order": list(FEATURES),
                "units": list(UNITS), "runs": runs}
    write_json(output / "manifest.json", manifest)
    return output / "manifest.json"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    demo = commands.add_parser("demo-data")
    demo.add_argument("--output", required=True, type=Path)
    fitting = commands.add_parser("train")
    fitting.add_argument("--manifest", required=True, type=Path)
    fitting.add_argument("--config", required=True, type=Path)
    fitting.add_argument("--output", required=True, type=Path)
    fitting.add_argument("--version", required=True)
    fitting.add_argument("--device", default="auto")
    fitting.add_argument("--epochs", type=int)
    predict = commands.add_parser("infer")
    predict.add_argument("--checkpoint", required=True, type=Path)
    predict.add_argument("--manifest", required=True, type=Path)
    predict.add_argument("--split", choices=["train", "validation", "test"], default="test")
    predict.add_argument("--output", required=True, type=Path)
    predict.add_argument("--device", default="auto")
    predict.add_argument("--threads", default=1, type=int)
    args = parser.parse_args(argv)
    if args.command == "demo-data":
        print(make_demo(args.output))
    elif args.command == "train":
        config = json.loads(args.config.read_text(encoding="utf-8-sig"))
        if args.epochs is not None:
            config["epochs"] = args.epochs
        report = train(args.manifest, args.output, config, args.device, args.version)
        print(json.dumps({k: report[k] for k in ("parameters", "split_windows", "threshold", "device")}, indent=2))
        print(args.output / "metrics.json")
    else:
        if args.threads < 1:
            raise ValueError("threads must be positive")
        torch.set_num_threads(args.threads)
        splits, _, _ = load_manifest(args.manifest)
        bucket = splits[args.split]
        predictor = Predictor(args.checkpoint, args.device)
        result = predictor.predict(bucket["x"], FEATURES)
        result["run_ids"] = bucket["run_ids"]
        result["benchmark"] = predictor.benchmark(bucket["x"][:1], FEATURES)
        write_json(args.output, result)
        print(json.dumps(result["benchmark"], indent=2))
        print(args.output)


if __name__ == "__main__":
    main()
