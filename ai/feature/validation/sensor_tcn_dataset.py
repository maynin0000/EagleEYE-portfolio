"""Offline sensor-observation to TCN dataset adapter.

Input is the common preprocessing JSONL contract produced from Camera, 3D LiDAR, GPS
and IMU. GT is never read here. Lane identity is assigned from the sensor position
against MGeo, exactly as a runtime node would have to do, and the shared feature
formulas in `ai/feature/runtime` compute the seven features.
"""

import argparse
import bisect
import hashlib
import json
import math
from collections import Counter, defaultdict
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from runtime.feature_sample_calculator import FeatureSampleCalculator

from eagleeye_ai.anomaly import FEATURES, UNITS, load_manifest
from eagleeye_ai.fusion_mapping.lane_assignment import (
    LaneAssignmentPolicy,
    assign_lane,
    segments_from_mgeo,
)

STEP_NS = 200_000_000
KINDS = ("STRAIGHT", "LANE_RELATIVE", "LANE_CHANGE", "TURN")


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def write_json(path, value):
    Path(path).write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


@dataclass(frozen=True)
class SensorPreparationConfig:
    """Quality gates for candidate-normal sensor runs. Not proven optimal."""

    trim_start_s: float = 2.0
    trim_end_s: float = 2.0
    min_speed_mps: float = 1.4
    # The source is already ~5 Hz, so a grid point almost always sits inside a ~200 ms
    # bracket: the bracket WIDTH is the interpolation quality, not the distance to one
    # end of it. Gating on the far end would reject a constant fraction of the grid.
    max_bracket_ms: float = 320.0
    max_alignment_ms: float = 140.0
    max_lane_distance_m: float = 2.5
    max_heading_error_deg: float = 60.0
    # Off by default: on the pilot runs the association confidence did not predict the
    # GT position error (r=+0.13, and the highest-confidence bucket had the worst mean
    # error), so gating on it only fragmented tracks. Re-measure before turning it on.
    min_position_confidence: float = 0.0
    warmup_s: float = 1.2
    seed: int = 42

    def __post_init__(self):
        positive = (self.max_bracket_ms, self.max_alignment_ms, self.max_lane_distance_m)
        if any(not math.isfinite(value) or value <= 0 for value in positive):
            raise ValueError("Bracket/alignment/distance limits must be positive")
        nonnegative = (self.trim_start_s, self.trim_end_s, self.min_speed_mps, self.warmup_s)
        if any(not math.isfinite(value) or value < 0 for value in nonnegative):
            raise ValueError("Nonnegative finite trim/speed/warmup required")
        if not 0 < self.max_heading_error_deg < 90:
            raise ValueError("Candidate-normal heading gate must be between 0 and 90 degrees")
        if not 0 <= self.min_position_confidence <= 1:
            raise ValueError("min_position_confidence must be in [0, 1]")


def discover(root):
    """Read runs already converted by run_sensor_preprocessing.py."""

    runs = []
    for source_path in sorted(Path(root).glob("*/source.json")):
        directory = source_path.parent
        observations = directory / "sensor_observations.jsonl"
        if not observations.is_file():
            continue
        source = read_json(source_path)
        run_dir = Path(source["run_dir"])
        if not run_dir.is_dir():
            raise ValueError(f"original run directory is missing: {run_dir}")
        if source["kind"] not in KINDS:
            raise ValueError(f"unsupported batch kind {source['kind']} in {directory}")
        if source.get("disturbance", "NONE") != "NONE":
            raise ValueError(f"expected candidate normal run: {directory}")
        runs.append({**source, "id": directory.name, "path": directory, "run_dir": run_dir,
                     "observations": observations})
    if not runs or len({run["id"] for run in runs}) != len(runs):
        raise ValueError("Need converted runs with unique names")
    return runs


def split_groups(runs, seed=42):
    """Connected components of shared route links; a road never crosses splits."""

    parent = list(range(len(runs)))

    def find(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    seen = {}
    for index, run in enumerate(runs):
        for link in run["links"]:
            key = (run["map"], link)
            if key in seen:
                parent[find(index)] = find(seen[key])
            seen[key] = index
    groups = defaultdict(list)
    for index, run in enumerate(runs):
        groups[find(index)].append(run)
    if len(groups) < 3:
        raise ValueError("Need at least three independent road groups")

    totals = np.array([sum(run["kind"] == kind for run in runs) for kind in KINDS])
    target = np.array([.7, .15, .15])[:, None] * totals
    assigned = np.zeros((3, len(KINDS)))
    ordered = list(groups.values())
    np.random.default_rng(seed).shuffle(ordered)
    ordered.sort(key=len, reverse=True)
    for group in ordered:
        counts = np.array([sum(run["kind"] == kind for run in group) for kind in KINDS])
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
            "by_kind": {name: dict(zip(KINDS, assigned[i].astype(int).tolist()))
                        for i, name in enumerate(("train", "validation", "test"))}}


def usable_tracks(observations, config):
    """Group observations per fusion track, dropping rows the features cannot use.

    A single unusable row does not split the track: it is omitted and the resulting
    hole is handled by the bracket gate, then by the loader's own 0.2 s continuity
    check. Splitting here would discard the surrounding, perfectly good history.
    """
    by_track = defaultdict(list)
    for observation in observations:
        by_track[observation["tracking_id"]].append(observation)
    tracks, issues = {}, Counter()
    for track, rows in sorted(by_track.items()):
        rows.sort(key=lambda row: row["timestamp_ns"])
        samples, previous = [], None
        for row in rows:
            stamp = row["timestamp_ns"]
            if not row.get("position_valid") or row.get("position_x") is None or row.get("position_y") is None:
                reason = "position_invalid"
            elif not row.get("heading_valid") or row.get("heading_rad") is None:
                reason = "heading_invalid"
            elif row.get("ego_heading_rad") is None:
                reason = "ego_heading_missing"
            elif not row.get("speed_valid") or row.get("speed_mps") is None:
                reason = "speed_invalid"
            elif not row.get("lidar_matched"):
                reason = "not_lidar_matched"
            elif (row.get("position_confidence") or 0.0) < config.min_position_confidence:
                reason = "low_position_confidence"
            elif previous is not None and stamp <= previous:
                reason = "timestamp_nonincreasing"
            else:
                reason = None
            if reason is not None:
                issues[reason] += 1
                continue
            samples.append({"stamp": stamp,
                            "x": float(row["position_x"]), "y": float(row["position_y"]),
                            "yaw": float(row["heading_rad"]),
                            "ego_yaw": float(row["ego_heading_rad"]),
                            "speed": float(row["speed_mps"])})
            previous = stamp
        if len(samples) >= 2:
            tracks[track] = samples
        elif samples:
            issues["track_too_short"] += 1
    return tracks, issues


def resample(samples, config):
    """Interpolate onto an exact 5 Hz grid inside a narrow bracket of real samples."""

    times = [sample["stamp"] for sample in samples]
    for timestamp in range(((times[0] + STEP_NS - 1) // STEP_NS) * STEP_NS, times[-1] + 1, STEP_NS):
        right = bisect.bisect_left(times, timestamp)
        left_sample = samples[right] if times[right] == timestamp else samples[max(0, right - 1)]
        right_sample = samples[right]
        nearest = min(timestamp - left_sample["stamp"], right_sample["stamp"] - timestamp)
        if (right_sample["stamp"] - left_sample["stamp"] > config.max_bracket_ms * 1e6
                or nearest > config.max_alignment_ms * 1e6):
            yield timestamp, None
            continue
        width = right_sample["stamp"] - left_sample["stamp"]
        ratio = (timestamp - left_sample["stamp"]) / width if width else 0.0
        value = {"x": left_sample["x"] + ratio * (right_sample["x"] - left_sample["x"]),
                 "y": left_sample["y"] + ratio * (right_sample["y"] - left_sample["y"]),
                 "speed": left_sample["speed"] + ratio * (right_sample["speed"] - left_sample["speed"]),
                 "source_ns": [left_sample["stamp"], right_sample["stamp"]]}
        for name in ("yaw", "ego_yaw"):
            angle = math.atan2(math.sin(right_sample[name] - left_sample[name]),
                               math.cos(right_sample[name] - left_sample[name]))
            value[name] = left_sample[name] + ratio * angle
        yield timestamp, value


def convert_run(run, config):
    """One run of observations to 5 Hz feature rows. Lane comes from position, not GT."""

    map_path = run["run_dir"] / "context" / "mgeo" / "link_set.json"
    links = read_json(map_path)
    # The whole map is searched: a runtime node does not know the planned route, and a
    # lane change ends on a link the route never listed.
    lane_segments = segments_from_mgeo(links)
    policy = LaneAssignmentPolicy(max_distance_m=config.max_lane_distance_m)
    calculator = FeatureSampleCalculator(links)

    observations = [json.loads(line) for line in
                    run["observations"].read_text(encoding="utf-8").splitlines() if line.strip()]
    tracks, issues = usable_tracks(observations, config)
    stamps = [sample["stamp"] for samples in tracks.values() for sample in samples]
    first_ns, last_ns = (min(stamps), max(stamps)) if stamps else (0, 0)

    output, excluded = [], Counter()
    for track, samples in tracks.items():
        tracking_id = f"{run['id']}-{track}"
        calculator.reset(tracking_id)
        previous_lane_id = None
        warm_start = None
        for timestamp, row in resample(samples, config):
            reason = None
            sample = None
            if row is None:
                reason = "alignment"
            elif (timestamp < first_ns + config.trim_start_s * 1e9
                  or timestamp > last_ns - config.trim_end_s * 1e9):
                reason = "start_end_trim"
            if reason is None:
                match = assign_lane(row["x"], row["y"], lane_segments, heading_rad=row["yaw"],
                                    previous_lane_id=previous_lane_id, policy=policy)
                if match.lane_id is None:
                    reason = "lane_not_found"
                elif match.distance_m > config.max_lane_distance_m:
                    reason = "lane_distance"
                else:
                    previous_lane_id = match.lane_id
                    sample = calculator.calculate({
                        "timestamp_ns": timestamp, "tracking_id": tracking_id,
                        "position_x": row["x"], "position_y": row["y"],
                        "heading_rad": row["yaw"], "ego_heading_rad": row["ego_yaw"],
                        "speed_mps": row["speed"], "lane_id": match.lane_id, "valid": True,
                        # The pipeline grades confidence against 0.7; this converter
                        # applies its own min_position_confidence gate in usable_tracks.
                        "confidence": "HIGH",
                    })
                    # The derivative estimator needs its own history, so the first grid
                    # points after a start or a hole are expected to be incomplete.
                    if warm_start is None:
                        warm_start = timestamp
                    if timestamp - warm_start < config.warmup_s * 1e9:
                        excluded["derivative_warmup"] += 1
                        continue
                    values = sample["values"]
                    if not sample["valid"]:
                        reason = next((sample["reasons"][name] for name, ok
                                       in zip(FEATURES, sample["valid_mask"]) if not ok), "feature_invalid")
                    elif abs(values[5]) > math.radians(config.max_heading_error_deg):
                        reason = "lane_heading_mismatch"
                    elif math.hypot(values[1], values[2]) < config.min_speed_mps:
                        reason = "low_speed"
            if reason is not None:
                excluded[reason] += 1
                # A hole invalidates the derivative history behind it.
                warm_start = None
                continue
            output.append({
                "timestamp_ns": timestamp, "tracking_id": tracking_id,
                "feature_names": list(FEATURES),
                "features": dict(zip(FEATURES, sample["values"])),
                "valid_mask": [True] * len(FEATURES), "valid": True,
                "behavior": -1, "source_domain": "sensor", "lane_id": sample["lane_id"],
                "source_timestamp_ns": row["source_ns"],
                "interpolated": len(set(row["source_ns"])) > 1,
            })
    output.sort(key=lambda row: (row["tracking_id"], row["timestamp_ns"]))
    report = {
        "run_id": run["id"], "scenario_kind": run["kind"], "split": run.get("split"),
        "group_id": run.get("group_id"), "observations": len(observations),
        "tracks": len(tracks), "output_frames": len(output),
        "duration_s": (last_ns - first_ns) / 1e9,
        "source_issues": dict(issues), "excluded_grid_points": dict(excluded),
        "observations_sha256": sha(run["observations"]), "map_sha256": sha(map_path),
    }
    return output, report


def prepare(root, output, config):
    output = Path(output)
    if output.exists() and any(output.iterdir()):
        raise ValueError("Use a new or empty dataset output directory")
    output.mkdir(parents=True, exist_ok=True)
    (output / "features").mkdir(exist_ok=True)
    runs = discover(root)
    grouping = split_groups(runs, config.seed)
    manifest = {"source_domain": "sensor",
                "normal_label_policy": "disturbance NONE candidate normal; review required",
                "lane_source": "assigned from sensor position against MGeo, never GT",
                "sample_hz": 5, "feature_order": list(FEATURES), "units": list(UNITS), "runs": []}
    reports = []
    for index, run in enumerate(runs, start=1):
        rows, report = convert_run(run, config)
        relative = f"features/{run['id']}.jsonl"
        (output / relative).write_text(
            "".join(json.dumps(row, ensure_ascii=False, allow_nan=False) + "\n" for row in rows),
            encoding="utf-8")
        reports.append(report)
        if rows:
            manifest["runs"].append({"id": run["id"], "group_id": run["group_id"], "split": run["split"],
                                     "normal": True, "path": relative, "scenario_kind": run["kind"],
                                     "lane_side": run.get("lane_side"),
                                     "lane_change_side": run.get("lane_change_side"),
                                     "turn_side": run.get("turn_side"),
                                     "source_run": str(run["run_dir"])})
        if index % 25 == 0:
            print(f"converted {index}/{len(runs)}", flush=True)
    write_json(output / "manifest.json", manifest)

    _, _, stats = load_manifest(output / "manifest.json")
    for report in reports:
        report["windows"] = stats.get(report["run_id"], {}).get("windows", 0)
    # Runs without a full window must not move the train scaler.
    manifest["runs"] = [run for run in manifest["runs"] if stats[run["id"]]["windows"] > 0]
    write_json(output / "manifest.json", manifest)
    splits, _, _ = load_manifest(output / "manifest.json")

    usable = [report for report in reports if report["windows"]]
    windows_by_kind = Counter()
    for report in usable:
        windows_by_kind[report["scenario_kind"]] += report["windows"]
    summary = {
        "source_root": str(Path(root).resolve()), "config": asdict(config), "grouping": grouping,
        "selected_runs": len(runs), "usable_runs": len(usable),
        "runs_without_windows": [report["run_id"] for report in reports if not report["windows"]],
        "split_windows": {name: len(bucket["x"]) for name, bucket in splits.items()},
        "usable_runs_by_split": dict(Counter(report["split"] for report in usable)),
        "usable_runs_by_kind": dict(Counter(report["scenario_kind"] for report in usable)),
        "windows_by_kind": dict(windows_by_kind),
        "total_feature_frames": sum(report["output_frames"] for report in reports),
        "source_issues": dict(sum((Counter(report["source_issues"]) for report in reports), Counter())),
        "exclusions": dict(sum((Counter(report["excluded_grid_points"]) for report in reports), Counter())),
        "reports": reports,
    }
    write_json(output / "quality_report.json", summary)
    print(json.dumps({key: value for key, value in summary.items()
                      if key not in ("reports", "runs_without_windows")}, ensure_ascii=False, indent=2))
    return summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--observations-root", required=True, type=Path,
                        help="run_sensor_preprocessing.py 의 출력 디렉터리")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--config", type=Path)
    args = parser.parse_args()
    config = SensorPreparationConfig(**read_json(args.config)) if args.config else SensorPreparationConfig()
    prepare(args.observations_root, args.output, config)
