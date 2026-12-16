"""Explicit run splits and strict 5 Hz feature windows; no raw sensor/GT access."""
import hashlib
import json
from pathlib import Path

import numpy as np

from .model import FEATURES, UNITS


def validate_windows(x):
    x = np.asarray(x, dtype=np.float32)
    if x.ndim != 3 or x.shape[1:] != (25, 7) or len(x) == 0:
        raise ValueError("Expected nonempty [N, 25, 7] windows")
    if not np.isfinite(x).all():
        raise ValueError("Missing/NaN/Inf features are not accepted")
    return x


class Standardizer:
    def __init__(self, mean, scale):
        self.mean = np.asarray(mean, dtype=np.float32)
        self.scale = np.asarray(scale, dtype=np.float32)
        if self.mean.shape != (7,) or self.scale.shape != (7,):
            raise ValueError("Scaler must have seven channels")
        if not np.isfinite(self.mean).all() or not np.isfinite(self.scale).all() or (self.scale <= 0).any():
            raise ValueError("Invalid scaler values")

    @classmethod
    def fit(cls, frames):
        frames = np.asarray(frames, dtype=np.float64)
        if frames.ndim != 2 or frames.shape[1] != 7 or len(frames) == 0 or not np.isfinite(frames).all():
            raise ValueError("Scaler requires finite train frames [N, 7]")
        # Physical-unit floors prevent almost constant channels exploding.
        floors = np.array([0.01, 0.1, 0.05, 0.1, 0.1, 0.01, 0.0001])
        return cls(frames.mean(0), np.maximum(frames.std(0), floors))

    def transform(self, x):
        return (validate_windows(x) - self.mean) / self.scale

    def to_dict(self):
        return {"mean": self.mean.tolist(), "scale": self.scale.tolist()}


def load_manifest(path, stride=5):
    """Split BEFORE windowing. Groups, run ids and file contents cannot cross splits.

    Manifest run: id, group_id, split, normal, path; JSONL row: timestamp_ns,
    tracking_id, features {seven names}, valid {seven booleans}, behavior (-1..4).
    Invalid samples and non-0.2s gaps break windows; no interpolation in v1.
    """
    if stride < 1:
        raise ValueError("stride must be positive")
    path = Path(path)
    manifest = json.loads(path.read_text(encoding="utf-8-sig"))
    if manifest.get("feature_order") != list(FEATURES) or manifest.get("units") != list(UNITS):
        raise ValueError("Manifest feature order/units differ from the model contract")
    if manifest.get("sample_hz") != 5:
        raise ValueError("Manifest must describe 5 Hz features")
    splits = {name: {"x": [], "labels": [], "normal": [], "run_ids": [], "track_ids": [], "window_end_ns": []}
              for name in ("train", "validation", "test")}
    groups, digests, ids, train_frames, stats = {}, {}, set(), [], {}
    for run in manifest["runs"]:
        split, run_id = run["split"], run["id"]
        if split not in splits or not isinstance(run["normal"], bool):
            raise ValueError("Invalid split/normal flag")
        if split != "test" and not run["normal"]:
            raise ValueError("Train and calibration validation must be normal-only")
        if run_id in ids:
            raise ValueError("Duplicate run id")
        ids.add(run_id)
        raw_path = path.parent / run["path"]
        digest = hashlib.sha256(raw_path.read_bytes()).hexdigest()
        for index, key in ((groups, run["group_id"]), (digests, digest)):
            if key in index and index[key] != split:
                raise ValueError("Run group or duplicate content leaks across splits")
            index[key] = split
        buffers, times, ticks = {}, {}, {}
        accepted = rejected = windows = 0
        for line in raw_path.read_text(encoding="utf-8-sig").splitlines():
            if not line.strip():
                continue
            row = json.loads(line)
            if row.get("tracking_id") is None:
                raise ValueError("tracking_id is required")
            track, timestamp = str(row["tracking_id"]), row["timestamp_ns"]
            if not isinstance(timestamp, int) or isinstance(timestamp, bool):
                raise ValueError("timestamp_ns must be an integer")
            if track in times and timestamp <= times[track]:
                raise ValueError("Track timestamps must strictly increase")
            if track in times and abs(timestamp - times[track] - 200_000_000) > 1_000_000:
                buffers[track], ticks[track] = [], 0
            times[track] = timestamp
            values = [row["features"][key] for key in FEATURES]
            valid = row.get("valid", {})
            # Adapter for ai/feature/runtime/FeatureSampleCalculator output.
            if isinstance(valid, bool):
                if row.get("feature_names") != list(FEATURES) or len(row.get("valid_mask", [])) != 7:
                    raise ValueError("FeatureSampleCalculator order/mask mismatch")
                valid = dict(zip(FEATURES, row["valid_mask"])) if valid else {}
            if any(valid.get(key) is not True for key in FEATURES) or any(v is None for v in values) or not np.isfinite(values).all():
                buffers[track], ticks[track] = [], 0
                rejected += 1
                continue
            behavior = row.get("behavior", -1)
            if type(behavior) is not int or behavior not in range(-1, 5):
                raise ValueError("behavior must be integer -1 or 0..4")
            accepted += 1
            if split == "train":
                train_frames.append(values)
            buffer = buffers.setdefault(track, [])
            buffer.append((values, behavior))
            buffers[track] = buffer = buffer[-25:]
            ticks[track] = ticks.get(track, 0) + 1
            if len(buffer) == 25 and (ticks[track] - 25) % stride == 0:
                bucket = splits[split]
                bucket["x"].append([item[0] for item in buffer])
                labels = {item[1] for item in buffer}
                bucket["labels"].append(next(iter(labels)) if len(labels) == 1 else -1)
                bucket["normal"].append(run["normal"])
                bucket["run_ids"].append(run_id)
                bucket["track_ids"].append(track)
                bucket["window_end_ns"].append(timestamp)
                windows += 1
        stats[run_id] = {"accepted_frames": accepted, "rejected_frames": rejected, "windows": windows, "sha256": digest}
    for split, bucket in splits.items():
        bucket["x"] = np.asarray(bucket["x"], dtype=np.float32).reshape(-1, 25, 7)
        bucket["labels"] = np.asarray(bucket["labels"], dtype=np.int64)
        bucket["normal"] = np.asarray(bucket["normal"], dtype=bool)
    return splits, np.asarray(train_frames, dtype=np.float32), stats
