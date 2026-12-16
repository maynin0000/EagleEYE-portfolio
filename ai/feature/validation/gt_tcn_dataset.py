"""Offline GT-to-TCN adapter. Never used in sensor inference.

Reuse legacy map geometry, curvature and motion formulas. Pin projection to the
GT lane, keeping MGeo direction fixed; never infer lane identity from proximity.
"""
import argparse
import bisect
import csv
import hashlib
import json
import math
from collections import Counter, defaultdict
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from runtime.lane_center_deviation_calculator import LaneCenterDeviationCalculator
from runtime.lane_curvature_calculator import LaneCurvatureCalculator
from runtime.velocity_acceleration_calculator import PositionMotionCalculator
from runtime.velocity_acceleration_utils import make_lane_segments

from eagleeye_ai.anomaly import FEATURES, UNITS, load_manifest


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@dataclass(frozen=True)
class PreparationConfig:
    trim_start_s: float = 2.0
    trim_end_s: float = 2.0
    min_speed_kph: float = 5.0
    max_source_gap_ms: float = 100.0
    max_alignment_ms: float = 50.0
    max_lane_distance_m: float = 2.0
    max_heading_error_deg: float = 60.0
    warmup_s: float = 1.0
    seed: int = 42

    def __post_init__(self):
        values = (self.trim_start_s, self.trim_end_s, self.min_speed_kph, self.warmup_s)
        if any(not math.isfinite(v) or v < 0 for v in values):
            raise ValueError("Nonnegative finite trim/speed/warmup required")
        if any(not math.isfinite(v) or v <= 0 for v in (self.max_source_gap_ms, self.max_alignment_ms, self.max_lane_distance_m)):
            raise ValueError("Gap/alignment/distance limits must be positive")
        if not 0 < self.max_heading_error_deg < 90:
            raise ValueError("Candidate-normal heading gate must be between 0 and 90 degrees")


class DirectedMotion(PositionMotionCalculator):
    """The shared derivative estimator with explicit GT lane and fixed direction."""
    lane_id = None

    def _find_continuous_lane(self, position_x, position_y, heading_deg):
        candidates = [self._project_to_segment(position_x, position_y, segment)
                      for segment in self.lane_segments if segment["link_id"] == self.lane_id]
        if not candidates:
            raise ValueError(f"No geometry for GT lane {self.lane_id}")
        return min(candidates, key=lambda item: item["distance_m"])


class GTFeatures:
    def __init__(self, links):
        self.lane = LaneCenterDeviationCalculator(links)
        self.curvature = LaneCurvatureCalculator(links)
        self.motion = DirectedMotion(make_lane_segments(links))

    def reset(self):
        self.motion.reset()

    def calculate(self, observation):
        lane = self.lane.calculate(observation)
        curvature = self.curvature.calculate(observation)
        if not lane["valid"] or not curvature["valid"]:
            return None, lane.get("reason") or curvature.get("reason"), None
        self.motion.lane_id = observation["lane_id"]
        motion = self.motion.update(observation["timestamp_ns"], observation["position_x"],
                                    observation["position_y"], observation["heading_rad"])
        heading = observation["heading_rad"] - math.atan2(lane["tangent_y"], lane["tangent_x"])
        heading = math.atan2(math.sin(heading), math.cos(heading))
        values = [lane["deviation_m"], motion["v_long"], motion["v_lat"],
                  motion["a_long"], motion["a_lat"], heading, curvature["curvature_per_m"]]
        return values, None, lane["distance_m"]


def discover(root):
    runs, unlisted = [], []
    for batch_path in sorted(Path(root).glob("*/batch.json")):
        batch = read_json(batch_path)
        selected = {r["run_dir"] for r in batch["runs"] if r.get("result") == "ok"}
        unlisted.extend(str(p) for p in sorted(batch_path.parent.glob("*-scenario")) if p.name not in selected)
        for item in batch["runs"]:
            if item.get("result") != "ok":
                continue
            path = (batch_path.parent / item["run_dir"]).resolve()
            if not path.is_relative_to(batch_path.parent.resolve()):
                raise ValueError("Run path escapes batch directory")
            meta = read_json(path / "meta.json")
            with (path / "target_gt/gt.csv").open(encoding="utf-8-sig", newline="") as f:
                rows = list(csv.DictReader(f))
            picked = meta["batch"]["picked"]
            if picked.get("disturbance") != "NONE":
                raise ValueError(f"Expected candidate normal run: {path}")
            kind = "STRAIGHT" if meta["batch"]["kind"] == "STRAIGHT" else picked.get("turn_side")
            if kind not in ("STRAIGHT", "LEFT", "RIGHT"):
                raise ValueError(f"Unsupported GT maneuver {kind}")
            runs.append({"id": path.name, "path": path, "rows": rows, "meta": meta,
                         "kind": kind, "map": meta["config"]["map"],
                         "links": sorted({row["sus_link"] for row in rows if row.get("sus_link")})})
    if not runs or len({r['id'] for r in runs}) != len(runs):
        raise ValueError("Need selected runs with unique names")
    return runs, unlisted


def split_groups(runs, seed=42):
    """Connected components of shared GT road links, across all maneuver types."""
    parent = list(range(len(runs)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    seen = {}
    for i, run in enumerate(runs):
        for link in run["links"]:
            key = (run["map"], link)
            if key in seen:
                parent[find(i)] = find(seen[key])
            seen[key] = i
    groups = defaultdict(list)
    for i, run in enumerate(runs):
        groups[find(i)].append(run)
    if len(groups) < 3:
        raise ValueError("Need at least three independent road groups")
    kinds = ("STRAIGHT", "LEFT", "RIGHT")
    totals = np.array([sum(r["kind"] == kind for r in runs) for kind in kinds])
    target = np.array([.7, .15, .15])[:, None] * totals
    assigned = np.zeros((3, 3))
    rng = np.random.default_rng(seed)
    ordered = list(groups.values())
    rng.shuffle(ordered)
    ordered.sort(key=len, reverse=True)
    for group in ordered:
        counts = np.array([sum(r["kind"] == kind for r in group) for kind in kinds])
        scores = []
        for split in range(3):
            proposed = assigned.copy()
            proposed[split] += counts
            scores.append(float(np.square((proposed - target) / np.maximum(target, 1)).sum()))
        split = int(np.argmin(scores))
        assigned[split] += counts
        group_id = "road-" + hashlib.sha256("\n".join(sorted(r["id"] for r in group)).encode()).hexdigest()[:16]
        for run in group:
            run["split"] = ("train", "validation", "test")[split]
            run["group_id"] = group_id
    if (assigned.sum(1) == 0).any():
        raise ValueError("Road grouping produced empty split")
    return {"group_count": len(groups), "largest_group_runs": max(map(len, groups.values())),
            "by_kind": {s: dict(zip(kinds, assigned[i].astype(int).tolist()))
                        for i, s in enumerate(("train", "validation", "test"))}}


def source_segments(rows, config):
    segments, current, issues = [], [], Counter()
    previous = None
    for row in rows:
        try:
            stamp = int(row["t_sim_us"]) * 1000
            parsed = {"stamp": stamp, "elapsed": float(row["t"]), "x": float(row["sus_x"]),
                      "y": float(row["sus_y"]), "yaw": math.radians(float(row["sus_yaw"])),
                      "speed": float(row["sus_speed_kph"]), "lane": row["sus_link"]}
            if not all(math.isfinite(parsed[k]) for k in ("elapsed", "x", "y", "yaw", "speed")) or not parsed["lane"]:
                raise ValueError("Nonfinite/missing source")
        except (KeyError, ValueError, TypeError):
            issues["invalid_source_rows"] += 1
            if current: segments.append(current)
            current, previous = [], None
            continue
        if previous is not None and (stamp <= previous or stamp - previous > config.max_source_gap_ms * 1e6):
            issues["timestamp_nonincreasing" if stamp <= previous else "source_gap"] += 1
            if current: segments.append(current)
            current = []
        current.append(parsed)
        previous = stamp
    if current: segments.append(current)
    return segments, issues


def resample(segment, config):
    """Offline interpolation only, never across resets, long gaps or GT lane changes.

    Original acquisition times are retained; interpolated=True is explicit.
    Uniform model time is in integer ns. Either bracket must be within 50ms.
    """
    times = [r["stamp"] for r in segment]
    step = 200_000_000
    for timestamp in range(((times[0] + step - 1) // step) * step, times[-1] + 1, step):
        right = bisect.bisect_left(times, timestamp)
        a = segment[max(0, right - 1)] if times[right] != timestamp else segment[right]
        b = segment[right]
        if max(timestamp - a["stamp"], b["stamp"] - timestamp) > config.max_alignment_ms * 1e6 or a["lane"] != b["lane"]:
            yield timestamp, None
            continue
        ratio = (timestamp - a["stamp"]) / (b["stamp"] - a["stamp"]) if b["stamp"] != a["stamp"] else 0
        value = {k: a[k] + ratio * (b[k] - a[k]) for k in ("x", "y", "speed", "elapsed")}
        angle = math.atan2(math.sin(b["yaw"] - a["yaw"]), math.cos(b["yaw"] - a["yaw"]))
        value.update(yaw=a["yaw"] + ratio * angle, lane=a["lane"], source_ns=[a["stamp"], b["stamp"]])
        yield timestamp, value


def convert_run(run, config, preserve_semantic_outliers=False):
    map_path = run["path"] / "context/mgeo/link_set.json"
    links = [link for link in read_json(map_path) if str(link["idx"]) in run["links"]]
    calculator = GTFeatures(links)
    segments, issues = source_segments(run["rows"], config)
    end_t = max((row["elapsed"] for segment in segments for row in segment), default=0)
    first_t = min((row["elapsed"] for segment in segments for row in segment), default=0)
    output, excluded, segment_counter = [], Counter(), 0
    speed_errors = []
    for segment in segments:
        calculator.reset()
        warm_start = None
        segment_counter += 1
        for timestamp, row in resample(segment, config):
            reason = None
            if row is None: reason = "alignment_or_lane_boundary"
            elif row["elapsed"] < first_t + config.trim_start_s or row["elapsed"] > end_t - config.trim_end_s: reason = "start_end_trim"
            elif row["speed"] < config.min_speed_kph: reason = "low_speed"
            values = None
            if reason is None:
                observation = {"timestamp_ns": timestamp, "tracking_id": "suspect", "position_x": row["x"],
                               "position_y": row["y"], "heading_rad": row["yaw"], "lane_id": row["lane"],
                               "valid": True, "confidence": "HIGH"}
                values, reason, distance = calculator.calculate(observation)
                if not preserve_semantic_outliers and distance is not None and distance > config.max_lane_distance_m:
                    reason = "gt_lane_distance"
                if (not preserve_semantic_outliers and values is not None
                        and abs(values[5]) > math.radians(config.max_heading_error_deg)):
                    reason = "gt_lane_heading_mismatch"
                if reason is None:
                    if warm_start is None: warm_start = timestamp
                    if timestamp - warm_start < config.warmup_s * 1e9 or any(v is None for v in values):
                        excluded["derivative_warmup"] += 1
                        continue
                    if not all(math.isfinite(v) for v in values): reason = "nonfinite_features"
            if reason:
                excluded[reason] += 1
                calculator.reset()
                warm_start = None
                segment_counter += 1
                continue
            speed_errors.append(abs(math.hypot(values[1], values[2]) - row["speed"] / 3.6))
            output.append({"timestamp_ns": timestamp, "tracking_id": f"suspect-segment-{segment_counter}",
                           "features": dict(zip(FEATURES, values)), "valid": dict.fromkeys(FEATURES, True),
                           "behavior": -1, "source_domain": "gt", "lane_id": row["lane"],
                           "source_timestamp_ns": row["source_ns"], "interpolated": len(set(row["source_ns"])) > 1})
    report = {"run_id": run["id"], "scenario_kind": run["kind"], "split": run["split"],
              "group_id": run["group_id"], "raw_rows": len(run["rows"]), "output_frames": len(output),
              "source_issues": dict(issues), "excluded_grid_points": dict(excluded),
              "duration_s": end_t - first_t, "gt_sha256": sha(run["path"] / "target_gt/gt.csv"),
              "map_sha256": sha(map_path), "meta_sha256": sha(run["path"] / "meta.json"),
              "speed_comparison_mae_mps": float(np.mean(speed_errors)) if speed_errors else None,
              "events": dict(Counter(json.loads(line)["event"] for line in (run["path"] / "events.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()))}
    return output, report


def discover_evaluation_batches(batch_paths, include_failed=False):
    """Read only explicitly named validation batches; never scan training data."""
    runs = []
    for batch_path in map(Path, batch_paths):
        batch_path = batch_path / "batch.json" if batch_path.is_dir() else batch_path
        batch = read_json(batch_path)
        for item in batch.get("runs", []):
            result = item.get("result")
            if result != "ok" and not (include_failed and result == "fail"):
                continue
            path = (batch_path.parent / item["run_dir"]).resolve()
            if not path.is_relative_to(batch_path.parent.resolve()):
                raise ValueError("Run path escapes batch directory")
            meta = read_json(path / "meta.json")
            with (path / "target_gt/gt.csv").open(encoding="utf-8-sig", newline="") as f:
                rows = list(csv.DictReader(f))
            picked = meta["batch"]["picked"]
            disturbance = picked.get("disturbance", "NONE")
            kind = "STRAIGHT" if meta["batch"]["kind"] == "STRAIGHT" else picked.get("turn_side")
            if kind not in ("STRAIGHT", "LEFT", "RIGHT"):
                raise ValueError(f"Unsupported GT maneuver {kind}")
            runs.append({"id": path.name, "path": path, "rows": rows, "meta": meta,
                         "kind": kind, "map": meta["config"]["map"],
                         "links": sorted({row["sus_link"] for row in rows if row.get("sus_link")}),
                         "split": "test", "group_id": f"evaluation-{path.name}",
                         "normal": disturbance == "NONE", "disturbance": disturbance,
                         "batch_result": result, "batch_status": batch.get("status")})
    if not runs or len({r["id"] for r in runs}) != len(runs):
        raise ValueError("Need selected evaluation runs with unique names")
    return runs


def prepare_evaluation(batch_paths, output, config, include_failed=False):
    """Create a test-only GT manifest for a frozen model; no fitting/calibration."""
    output = Path(output)
    if output.exists() and any(output.iterdir()):
        raise ValueError("Use a new or empty dataset output directory")
    output.mkdir(parents=True, exist_ok=True)
    (output / "features").mkdir(exist_ok=True)
    runs = discover_evaluation_batches(batch_paths, include_failed)
    manifest = {"source_domain": "gt", "evaluation_only": True,
                "normal_label_policy": "NONE=normal; other disturbance=abnormal",
                "sample_hz": 5, "feature_order": list(FEATURES), "units": list(UNITS), "runs": []}
    reports = []
    for run in runs:
        rows, report = convert_run(run, config, preserve_semantic_outliers=not run["normal"])
        report.update(normal=run["normal"], disturbance=run["disturbance"],
                      batch_result=run["batch_result"], batch_status=run["batch_status"])
        relative = f"features/{run['id']}.jsonl"
        (output / relative).write_text("".join(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n"
                                                for row in rows), encoding="utf-8")
        reports.append(report)
        if rows:
            manifest["runs"].append({"id": run["id"], "group_id": run["group_id"], "split": "test",
                                     "normal": run["normal"], "path": relative,
                                     "scenario_kind": run["kind"], "disturbance": run["disturbance"],
                                     "batch_result": run["batch_result"], "source_run": str(run["path"]),
                                     "gt_sha256": report["gt_sha256"]})
    write_json(output / "manifest.json", manifest)
    splits, _, stats = load_manifest(output / "manifest.json")
    for report in reports:
        report["windows"] = stats.get(report["run_id"], {}).get("windows", 0)
    manifest["runs"] = [r for r in manifest["runs"] if stats[r["id"]]["windows"] > 0]
    write_json(output / "manifest.json", manifest)
    splits, _, _ = load_manifest(output / "manifest.json")
    summary = {"evaluation_only": True, "batch_paths": [str(Path(p).resolve()) for p in batch_paths],
               "include_failed": include_failed, "config": asdict(config), "selected_runs": len(runs),
               "usable_runs": sum(r["windows"] > 0 for r in reports),
               "runs_by_label": dict(Counter("normal" if r["normal"] else "abnormal" for r in reports)),
               "runs_by_result": dict(Counter(r["batch_result"] for r in reports)),
               "test_windows": len(splits["test"]["x"]),
               "windows_by_label": {"normal": int(splits["test"]["normal"].sum()),
                                    "abnormal": int((~splits["test"]["normal"]).sum())},
               "runs_without_windows": [r["run_id"] for r in reports if not r["windows"]],
               "source_issues": dict(sum((Counter(r["source_issues"]) for r in reports), Counter())),
               "exclusions": dict(sum((Counter(r["excluded_grid_points"]) for r in reports), Counter())),
               "reports": reports}
    write_json(output / "quality_report.json", summary)
    print(json.dumps({k: v for k, v in summary.items() if k not in ("reports", "runs_without_windows")},
                     ensure_ascii=False, indent=2))
    return summary


def prepare(root, output, config):
    output = Path(output)
    if output.exists() and any(output.iterdir()):
        raise ValueError("Use a new or empty dataset output directory")
    output.mkdir(parents=True, exist_ok=True)
    (output / "features").mkdir(exist_ok=True)
    runs, unlisted = discover(root)
    grouping = split_groups(runs, config.seed)
    manifest = {"source_domain": "gt", "normal_label_policy": "disturbance NONE candidate normal; review required",
                "sample_hz": 5, "feature_order": list(FEATURES), "units": list(UNITS), "runs": []}
    reports = []
    for index, run in enumerate(runs):
        rows, report = convert_run(run, config)
        relative = f"features/{run['id']}.jsonl"
        (output / relative).write_text("".join(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n" for row in rows), encoding="utf-8")
        reports.append(report)
        if rows:
            manifest["runs"].append({"id": run["id"], "group_id": run["group_id"], "split": run["split"],
                                     "normal": True, "path": relative, "scenario_kind": run["kind"],
                                     "source_run": str(run["path"]), "gt_sha256": report["gt_sha256"]})
        if (index + 1) % 25 == 0:
            print(f"converted {index + 1}/{len(runs)}", flush=True)
    write_json(output / "manifest.json", manifest)
    splits, _, stats = load_manifest(output / "manifest.json")
    for report in reports:
        report["windows"] = stats.get(report["run_id"], {}).get("windows", 0)
    # Do not let unusable short runs affect the train scaler.
    manifest["runs"] = [r for r in manifest["runs"] if stats[r["id"]]["windows"] > 0]
    write_json(output / "manifest.json", manifest)
    splits, _, _ = load_manifest(output / "manifest.json")
    summary = {"source_root": str(Path(root).resolve()), "config": asdict(config), "grouping": grouping,
               "selected_runs": len(runs), "unlisted_directories": unlisted,
               "runs_without_windows": [r["run_id"] for r in reports if not r["windows"]],
               "split_windows": {k: len(v["x"]) for k, v in splits.items()},
               "usable_runs_by_split": dict(Counter(r["split"] for r in reports if r["windows"])),
               "total_feature_frames": sum(r["output_frames"] for r in reports),
               "source_issues": dict(sum((Counter(r["source_issues"]) for r in reports), Counter())),
               "exclusions": dict(sum((Counter(r["excluded_grid_points"]) for r in reports), Counter())),
               "reports": reports}
    write_json(output / "quality_report.json", summary)
    print(json.dumps({k: v for k, v in summary.items() if k not in ("reports", "runs_without_windows", "unlisted_directories")}, ensure_ascii=False, indent=2))
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runs-root", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--config", type=Path)
    args = parser.parse_args()
    prepare(args.runs_root, args.output, PreparationConfig(**read_json(args.config)) if args.config else PreparationConfig())
