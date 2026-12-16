"""Validate Ego-motion compensation and map-frame vehicle state on sample data."""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from bisect import bisect_right
from copy import deepcopy
from dataclasses import asdict
from pathlib import Path


AI_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(AI_ROOT / "src"))
sys.path.insert(0, str(AI_ROOT / "feature"))

from validation import lidar_sample_data_adapter as sample_adapter
from runtime.velocity_acceleration_utils import interpolate

from eagleeye_ai.fusion_mapping import (
    ConstantAccelerationTrackFilter,
    ConstantVelocityTrackFilter,
    EgoPose,
    MapStateTrackReassociator,
    MotionHeadingEstimator,
    TrackObservation,
    load_vehicle_state_filter_config,
    load_track_reassociation_config,
    load_motion_heading_config,
    requires_kinematic_reinitialization,
    measurement_covariance_from_quality,
    relative_to_map,
    rotate_covariance_to_map,
    TimestampedSample,
    causal_latest,
)
from eagleeye_ai.fusion_mapping.fixed_rate import publication_events, snapshot_at


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sample_dir", type=Path)
    parser.add_argument("--associations", type=Path, default=AI_ROOT / "runs" / "story155" / "lidar_vehicle_associations.csv")
    parser.add_argument("--output", type=Path, default=AI_ROOT / "runs" / "story156" / "vehicle_states.csv")
    parser.add_argument(
        "--time-policy", choices=("auto", "causal", "legacy"), default="auto",
        help="auto uses causal host-receive selection for new frame_sync files; legacy interpolates",
    )
    parser.add_argument(
        "--filter-config",
        type=Path,
        default=AI_ROOT / "configs" / "fusion_mapping" / "vehicle_state_filter.json",
    )
    parser.add_argument(
        "--reassociation-config",
        type=Path,
        default=AI_ROOT / "configs" / "fusion_mapping" / "track_reassociation.json",
    )
    parser.add_argument(
        "--motion-heading-config",
        type=Path,
        default=AI_ROOT / "configs" / "fusion_mapping" / "motion_heading.json",
    )
    return parser.parse_args()


def _causal_ego_sample(samples, cutoff_ns: int, max_age_ns: int):
    selected, _ = causal_latest(
        samples, cutoff_ns, cutoff_ns, max_age_ns,
        timestamp_basis="host_receive",
    )
    return selected.value if selected is not None else None


def _ego_at(
    timestamp_ns: int, *, policy: str, receive_times: dict[int, int],
    acquisition_times: list[int], gps_samples, imu_samples,
):
    if policy == "legacy":
        return (
            interpolate(gps_samples, timestamp_ns, ["x", "y"]),
            interpolate(imu_samples, timestamp_ns, ["yaw"], angle_name="yaw"),
        )
    index = bisect_right(acquisition_times, timestamp_ns) - 1
    if index < 0:
        return None, None
    cutoff_ns = receive_times[acquisition_times[index]]
    return (
        _causal_ego_sample(gps_samples, cutoff_ns, 200_000_000),
        _causal_ego_sample(imu_samples, cutoff_ns, 100_000_000),
    )


def _create_filter(track_id, config):
    policy = (
        config.constant_velocity
        if config.active_model == "CV"
        else config.constant_acceleration
    )
    common = {
        "measurement_position_std": config.measurement_noise.fallback_position_std_m,
        "max_prediction_gap_seconds": policy.max_prediction_gap_seconds,
        "min_initialization_dt_seconds": policy.min_initialization_dt_seconds,
        "max_initialization_dt_seconds": policy.max_initialization_dt_seconds,
        "max_initial_speed_mps": policy.max_initial_speed_mps,
        "innovation_gate_threshold": policy.innovation_gate_threshold,
    }
    if config.active_model == "CV":
        return ConstantVelocityTrackFilter(
            track_id,
            process_acceleration_std=policy.process_noise_std,
            **common,
        )
    return ConstantAccelerationTrackFilter(
        track_id,
        process_jerk_std=policy.process_noise_std,
        **common,
    )


def _state_std(covariance, first_index: int) -> float | None:
    if covariance is None or len(covariance) <= first_index + 1:
        return None
    variance = max(covariance[first_index], covariance[first_index + 1])
    return math.sqrt(variance) if math.isfinite(variance) and variance >= 0 else None


def main() -> int:
    args = parse_args()
    filter_config = load_vehicle_state_filter_config(args.filter_config)
    reassociation_config = load_track_reassociation_config(args.reassociation_config)
    motion_heading_config = load_motion_heading_config(args.motion_heading_config)
    active_filter_policy = (
        filter_config.constant_velocity
        if filter_config.active_model == "CV"
        else filter_config.constant_acceleration
    )
    if (
        reassociation_config.policy.kinematic_reinitialization_seconds
        < active_filter_policy.max_prediction_gap_seconds
    ):
        raise ValueError("kinematic reinitialization must not precede state prediction expiry")
    reassociator = MapStateTrackReassociator(reassociation_config.policy)
    sample_adapter.DATA_DIR = args.sample_dir
    global_info = json.loads((args.sample_dir / "context" / "mgeo" / "global_info.json").read_text(encoding="utf-8"))
    sensors = json.loads((args.sample_dir / "context" / "sensors.json").read_text(encoding="utf-8"))
    map_origin = global_info["local_origin_in_global"][:2]
    gps_samples = sample_adapter.load_gps(map_origin)
    imu_samples = sample_adapter.load_imu()
    gps_offset = sample_adapter.find_sensor_offset(sensors, "GPSList", 2)

    with args.associations.open(encoding="utf-8-sig", newline="") as source:
        associations = sorted(csv.DictReader(source), key=lambda row: int(row["timestamp_ns"]))
    filters = {}
    heading_estimators = {}
    latest = {}
    rows = []
    reassociation_count = 0
    publication_ticks = []
    sync_path = args.associations.with_name("frame_sync.csv")
    receive_times = {}
    sync_policies = set()
    if sync_path.exists():
        with sync_path.open(encoding="utf-8-sig", newline="") as source:
            sync_rows = list(csv.DictReader(source))
            clock_times = [int(row["lidar_timestamp_ns"]) for row in sync_rows]
            sync_policies = {row.get("sync_policy") for row in sync_rows}
            receive_times = {
                int(row["lidar_timestamp_ns"]): int(row["lidar_received_at_ns"])
                for row in sync_rows if row.get("lidar_received_at_ns")
            }
    else:
        clock_times = [int(row["timestamp_ns"]) for row in associations]
    time_policy = (
        args.time_policy if args.time_policy != "auto"
        else "causal" if sync_policies == {"causal"} and len(receive_times) == len(clock_times)
        else "legacy"
    )
    if time_policy == "causal" and len(receive_times) != len(clock_times):
        raise ValueError("causal replay requires lidar_received_at_ns for every frame_sync row")
    if time_policy == "causal":
        gps_samples = tuple(TimestampedSample(
            sample["timestamp_ns"], sample, received_at_ns=sample["timestamp_ns"],
            timestamp_basis="host_receive",
        ) for sample in gps_samples)
        imu_samples = tuple(TimestampedSample(
            sample["timestamp_ns"], sample, received_at_ns=sample["timestamp_ns"],
            timestamp_basis="host_receive",
        ) for sample in imu_samples)
    acquisition_times = sorted(receive_times)
    print(f"ego_time_policy={time_policy}", flush=True)
    events = publication_events(associations, min(clock_times), max(clock_times)) if clock_times else ()
    for event, timestamp_ns, timestamp_rows in events:
        if event == "publish":
            published = []
            gps, imu = _ego_at(
                timestamp_ns, policy=time_policy, receive_times=receive_times,
                acquisition_times=acquisition_times, gps_samples=gps_samples,
                imu_samples=imu_samples,
            )
            tick_ego = None
            if gps is not None and imu is not None:
                yaw = imu["yaw"]
                tick_ego = (
                    gps["x"] - math.cos(yaw) * gps_offset[0] + math.sin(yaw) * gps_offset[1],
                    gps["y"] - math.sin(yaw) * gps_offset[0] - math.cos(yaw) * gps_offset[1], yaw,
                )
            for fusion_track_id, (metadata, last_state, last_heading) in latest.items():
                if (timestamp_ns - metadata["source_timestamp_ns"]) / 1e9 > reassociation_config.policy.retirement_seconds:
                    continue
                state = snapshot_at(filters[fusion_track_id], last_state, timestamp_ns)
                motion_heading = (
                    last_heading if timestamp_ns == last_state.timestamp_ns
                    else deepcopy(heading_estimators[fusion_track_id]).update(
                        timestamp_ns,
                        state.velocity_x if state.velocity_valid else None,
                        state.velocity_y if state.velocity_valid else None,
                    )
                )
                row = dict(metadata)
                for name, value in asdict(state).items():
                    if name in row:
                        row[name] = value
                row.update(
                    timestamp_ns=timestamp_ns,
                    position_std_m=_state_std(state.covariance, 0),
                    speed_std_mps=_state_std(state.covariance, 2) if state.velocity_valid else None,
                    speed_mps=math.hypot(state.velocity_x, state.velocity_y) if state.velocity_valid else None,
                    heading_rad=motion_heading.heading_rad,
                    heading_valid=motion_heading.valid,
                    heading_source=motion_heading.source,
                    heading_reason=motion_heading.reason,
                    output_hz=5,
                    reassociated=bool(metadata["source_reassociated"] and timestamp_ns - metadata["source_timestamp_ns"] < 200_000_000),
                )
                row.update(ego_timestamp_ns=timestamp_ns, ego_x=None, ego_y=None,
                           ego_heading_rad=None, relative_x=None, relative_y=None)
                if tick_ego is not None:
                    ex, ey, yaw = tick_ego
                    row.update(ego_x=ex, ego_y=ey, ego_heading_rad=yaw)
                    if state.position_x is not None:
                        dx, dy = state.position_x - ex, state.position_y - ey
                        row.update(relative_x=math.cos(yaw) * dx + math.sin(yaw) * dy,
                                   relative_y=-math.sin(yaw) * dx + math.cos(yaw) * dy)
                published.append(row)
            rows.extend(published)
            publication_ticks.append({
                "timestamp_ns": timestamp_ns,
                "track_count": len(published),
                "valid_position_count": sum(row["position_x"] is not None for row in published),
            })
            continue
        gps, imu = _ego_at(
            timestamp_ns, policy=time_policy, receive_times=receive_times,
            acquisition_times=acquisition_times, gps_samples=gps_samples,
            imu_samples=imu_samples,
        )
        if gps is None or imu is None:
            continue
        heading = imu["yaw"]
        ego_x = gps["x"] - (math.cos(heading) * gps_offset[0] - math.sin(heading) * gps_offset[1])
        ego_y = gps["y"] - (math.sin(heading) * gps_offset[0] + math.cos(heading) * gps_offset[1])
        ego = EgoPose(timestamp_ns, ego_x, ego_y, heading)
        prepared = []
        observations = []
        for association in timestamp_rows:
            camera_track_id = int(association["track_id"])
            measurement = None
            measurement_covariance = None
            if association["lidar_matched"].lower() == "true":
                measurement = relative_to_map(
                    float(association["center_relative_x"]),
                    float(association["center_relative_y"]),
                    ego,
                )
                center_covariance = tuple(
                    float(association[name])
                    for name in (
                        "center_covariance_xx",
                        "center_covariance_xy",
                        "center_covariance_yx",
                        "center_covariance_yy",
                    )
                )
                ego_covariance = measurement_covariance_from_quality(
                    center_covariance_xy=center_covariance,
                    point_count=int(association["point_count"]),
                    range_std_m=float(association["range_std_m"]),
                    association_confidence=float(association["confidence"]),
                    policy=filter_config.measurement_noise,
                )
                measurement_covariance = rotate_covariance_to_map(
                    ego_covariance,
                    ego.heading_rad,
                )
                velocity_x = _optional_float(association, "velocity_x")
                velocity_y = _optional_float(association, "velocity_y")
                if (velocity_x is None) != (velocity_y is None):
                    velocity_x = velocity_y = None
                appearance = _optional_embedding(association.get("appearance_embedding"))
                observations.append(
                    TrackObservation(
                        camera_track_id=camera_track_id,
                        position_x=measurement[0],
                        position_y=measurement[1],
                        velocity_x=velocity_x,
                        velocity_y=velocity_y,
                        lane_id=association.get("lane_id") or None,
                        heading_rad=_optional_float(association, "heading_rad"),
                        appearance=appearance,
                    )
                )
            prepared.append((association, camera_track_id, measurement, measurement_covariance))

        decision_by_camera_id = {
            decision.camera_track_id: decision
            for decision in reassociator.assign(timestamp_ns, observations)
        }
        for association, camera_track_id, measurement, measurement_covariance in prepared:
            decision = decision_by_camera_id.get(camera_track_id)
            if decision is None:
                existed = reassociator.fusion_id_for_camera(camera_track_id) is not None
                fusion_track_id = reassociator.ensure_camera_track(timestamp_ns, camera_track_id)
                reassociated = False
                reassociation_reason = (
                    "MEASUREMENT_MISSING_CAMERA_BINDING"
                    if existed
                    else "UNLOCALIZED_CAMERA_TRACK_CREATED"
                )
                previous_camera_track_id = camera_track_id if existed else None
                reassociation_score = None
                reassociation_distance_m = None
                reassociation_prediction_gate_m = None
                reassociation_memory_age_ms = None
                reassociation_appearance_distance = None
            else:
                fusion_track_id = decision.fusion_track_id
                reassociated = decision.reassociated
                reassociation_reason = decision.reason
                previous_camera_track_id = decision.previous_camera_track_id
                reassociation_score = decision.score
                reassociation_distance_m = decision.predicted_distance_m
                reassociation_prediction_gate_m = decision.prediction_gate_m
                reassociation_memory_age_ms = decision.memory_age_ms
                reassociation_appearance_distance = decision.appearance_distance
                if decision.measurement_rejected:
                    measurement = None
                    measurement_covariance = None
            state_reinitialized_after_identity_recovery = bool(
                decision is not None
                and (
                    decision.reassociated
                    or decision.reason == "CAMERA_ID_RECOVERED_BY_LAST_POSITION"
                )
                and requires_kinematic_reinitialization(
                    decision,
                    reassociation_config.policy.kinematic_reinitialization_seconds,
                )
                and fusion_track_id in filters
            )
            if fusion_track_id not in filters or state_reinitialized_after_identity_recovery:
                filters[fusion_track_id] = _create_filter(fusion_track_id, filter_config)
                heading_estimators[fusion_track_id] = MotionHeadingEstimator(
                    motion_heading_config.policy
                )
            state = filters[fusion_track_id].update(
                timestamp_ns,
                measurement,
                measurement_covariance=measurement_covariance,
            )
            motion_heading = heading_estimators[fusion_track_id].update(
                timestamp_ns,
                state.velocity_x if state.velocity_valid else None,
                state.velocity_y if state.velocity_valid else None,
            )
            metadata = {
                "timestamp_ns": timestamp_ns,
                "source_timestamp_ns": (
                    latest[fusion_track_id][0]["source_timestamp_ns"]
                    if decision is not None and decision.measurement_rejected
                    and fusion_track_id in latest else timestamp_ns
                ),
                "ego_timestamp_ns": timestamp_ns,
                "source_filter_reason": state.filter_reason,
                "source_measurement_accepted": state.measurement_accepted,
                "source_tracking_status": state.tracking_status,
                "source_innovation_mahalanobis_sq": state.innovation_mahalanobis_sq,
                "source_reassociated": reassociated,
                "track_id": fusion_track_id,
                "camera_track_id": camera_track_id,
                "fusion_track_id": fusion_track_id,
                "previous_camera_track_id": previous_camera_track_id,
                "reassociated": reassociated,
                "reassociation_reason": reassociation_reason,
                "reassociation_score": reassociation_score,
                "reassociation_distance_m": reassociation_distance_m,
                "reassociation_prediction_gate_m": reassociation_prediction_gate_m,
                "reassociation_memory_age_ms": reassociation_memory_age_ms,
                "reassociation_appearance_distance": reassociation_appearance_distance,
                "state_reinitialized_after_identity_recovery": (
                    state_reinitialized_after_identity_recovery
                ),
                "ego_x": ego_x,
                "ego_y": ego_y,
                "ego_heading_rad": heading,
                "position_x": state.position_x,
                "position_y": state.position_y,
                "velocity_x": state.velocity_x,
                "velocity_y": state.velocity_y,
                "acceleration_x": state.acceleration_x,
                "acceleration_y": state.acceleration_y,
                "velocity_valid": state.velocity_valid,
                "speed_mps": (
                    math.hypot(state.velocity_x, state.velocity_y)
                    if state.velocity_valid
                    else None
                ),
                "heading_rad": motion_heading.heading_rad,
                "heading_valid": motion_heading.valid,
                "heading_source": motion_heading.source,
                "heading_reason": motion_heading.reason,
                "heading_config_version": motion_heading_config.version,
                "tracking_status": state.tracking_status,
                "measurement_age_ms": state.measurement_age_ms,
                "measurement_accepted": state.measurement_accepted,
                "innovation_mahalanobis_sq": state.innovation_mahalanobis_sq,
                "filter_reason": state.filter_reason,
                "filter_model": filter_config.active_model,
                "filter_config_version": filter_config.version,
                "reassociation_config_version": reassociation_config.version,
            }
            latest[fusion_track_id] = (metadata, state, motion_heading)
            reassociation_count += int(reassociated)

    args.output.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = list(rows[0]) if rows else []
    with args.output.open("w", encoding="utf-8-sig", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=fieldnames)
        if rows:
            writer.writeheader()
            writer.writerows(rows)
    with args.output.with_suffix(".ticks.csv").open("w", encoding="utf-8-sig", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=["timestamp_ns", "track_count", "valid_position_count"])
        writer.writeheader()
        writer.writerows(publication_ticks)
    args.output.with_suffix(".time_contract.json").write_text(
        json.dumps({
            "state_timestamp_basis": "lidar_acquisition_epoch",
            "publish_rate_hz": 5,
            "camera_mapping_policy": next(iter(sync_policies)) if len(sync_policies) == 1 else None,
            "ego_time_policy": time_policy,
            "gps_imu_acquisition_available": False,
            "gps_imu_alignment_basis": (
                "host_receive_epoch_proxy" if time_policy == "causal"
                else "legacy_interpolation_at_lidar_acquisition_epoch"
            ),
            "causal_availability_basis": (
                "latest_completed_lidar_frame_host_receive_epoch"
                if time_policy == "causal" else None
            ),
            "output_completion_timestamp_recorded": False,
        }, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    print(
        f"states={len(rows)} fusion_tracks={len(filters)} "
        f"reassociations={reassociation_count}"
    )
    valid_speeds = [row["speed_mps"] for row in rows if row["speed_mps"] is not None]
    if valid_speeds:
        print(f"final_speed_mps={valid_speeds[-1]:.3f}")
    print(f"csv={args.output.resolve()}")
    return 0


def _optional_float(row: dict[str, str], name: str) -> float | None:
    value = row.get(name)
    return None if value in (None, "") else float(value)


def _optional_embedding(value: str | None) -> tuple[float, ...] | None:
    if not value:
        return None
    decoded = json.loads(value)
    if not isinstance(decoded, list):
        raise ValueError("appearance_embedding must be a JSON array")
    return tuple(float(component) for component in decoded)


if __name__ == "__main__":
    raise SystemExit(main())
