"""Run Camera tracking and LiDAR association on a recorded MORAI sample."""

from __future__ import annotations

import argparse
import csv
import json
import struct
import sys
from dataclasses import asdict, replace
from pathlib import Path
from time import perf_counter_ns
from types import SimpleNamespace

import cv2
import numpy as np
import yaml


AI_ROOT = Path(__file__).resolve().parents[1]
REPOSITORY_ROOT = AI_ROOT.parent
sys.path.insert(0, str(AI_ROOT / "src"))
sys.path.insert(0, str(REPOSITORY_ROOT / "tools" / "morai-fusion-tester"))
sys.path.insert(0, str(REPOSITORY_ROOT / "tools" / "morai-camera-tester"))

from morai_camera_tool import FrameAssembler, parse_camera_packet
from morai_fusion_tool import decode_vlp16_packet

from eagleeye_ai.detection import (
    DetectionFrameBuffer,
    TrackerConfig,
    UltralyticsVehicleTracker,
)
from eagleeye_ai.fusion_mapping import (
    CameraCalibration,
    LidarAssociationPolicy,
    SensorPose,
    TimeSyncPolicy,
    TimestampedSample,
    associate_lidar_to_tracks,
    decode_morai_camera_timestamp_ns,
    decode_vlp16_timestamp_ns,
    project_lidar_to_image,
    load_sensor_rig_calibration,
    load_vehicle_center_calibrations,
    synchronize_causally_to_lidar,
    synchronize_to_lidar,
    audit_timestamp_sequence,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sample_dir", type=Path)
    parser.add_argument("--output-dir", type=Path, default=AI_ROOT / "runs" / "story155")
    parser.add_argument("--model", default=str(REPOSITORY_ROOT / "yolo11n.pt"))
    parser.add_argument("--device")
    parser.add_argument(
        "--candidate-confidence",
        type=float,
        default=0.15,
        help=(
            "YOLO NMS candidate threshold. BoT-SORT new_track_thresh remains "
            "configured independently in botsort_vehicle_reid.yaml."
        ),
    )
    parser.add_argument("--max-frames", type=int, default=0, help="0 processes every LiDAR frame")
    parser.add_argument("--camera-max-delta-ms", type=float, default=100.0)
    parser.add_argument(
        "--sync-policy", choices=("causal", "nearest"), default="nearest",
        help="causal is an explicit sensor-arrival replay; nearest preserves legacy evaluation",
    )
    parser.add_argument(
        "--export-correspondences",
        type=Path,
        default=None,
        help="2D bbox 와 3D LiDAR 군집점 대응을 CSV 로 내보낸다. extrinsic 정합 검증 입력이다.",
    )
    parser.add_argument(
        "--correspondence-stride",
        type=int,
        default=10,
        help="대응점을 내보낼 프레임 간격",
    )
    parser.add_argument(
        "--center-calibration",
        type=Path,
        default=AI_ROOT / "configs" / "fusion_mapping" / "vehicle_center_calibration_v2.json",
    )
    parser.add_argument(
        "--sensor-rig-calibration",
        type=Path,
        default=AI_ROOT / "configs" / "fusion_mapping" / "sensor_rig_calibration.json",
    )
    parser.add_argument(
        "--disable-sensor-rig-calibration",
        action="store_true",
        help="Replay the declared sensor poses without the versioned common rig-yaw correction.",
    )
    parser.add_argument(
        "--no-video",
        action="store_true",
        help="주석 영상을 쓰지 않는다. 대량 배치 변환에서 디스크와 시간을 줄인다.",
    )
    parser.add_argument(
        "--vehicle-profile",
        default=None,
        help="중심점 캘리브레이션 프로파일 이름. 생략하면 meta.json 값, 그것도 없으면 설정의 기본 프로파일을 쓴다.",
    )
    return parser.parse_args()


def _load_sample_meta(sample_dir: Path) -> dict:
    """Batch runs keep meta.json at the run root; legacy sample data keeps it in context/."""

    for candidate in (sample_dir / "meta.json", sample_dir / "context" / "meta.json"):
        if candidate.is_file():
            return json.loads(candidate.read_text(encoding="utf-8-sig"))
    raise SystemExit(f"meta.json was not found in {sample_dir} or its context directory")


def _sensor_pose(sensor: dict) -> SensorPose:
    position = sensor["pos"]
    rotation = sensor["rot"]
    return SensorPose(
        float(position["x"]),
        float(position["y"]),
        float(position["z"]),
        np.deg2rad(float(rotation["roll"])),
        np.deg2rad(float(rotation["pitch"])),
        np.deg2rad(float(rotation["yaw"])),
    )


def _find_sensor(config: dict, list_name: str, sensor_id: int) -> dict:
    for sensor in config[list_name]:
        if int(sensor.get("m_SensorUniqueID", sensor.get("UniqueID"))) == sensor_id:
            return sensor
    raise ValueError(f"sensor {list_name}/{sensor_id} was not found")


def _load_calibration(sample_dir: Path, rig_calibration=None):
    camera_info = json.loads((sample_dir / "context" / "camera_info.json").read_text(encoding="utf-8"))
    sensors = json.loads((sample_dir / "context" / "sensors.json").read_text(encoding="utf-8"))
    calibration = CameraCalibration(
        width=int(camera_info["width"]),
        height=int(camera_info["height"]),
        fx=float(camera_info["K"][0][0]),
        fy=float(camera_info["K"][1][1]),
        cx=float(camera_info["K"][0][2]),
        cy=float(camera_info["K"][1][2]),
    )
    camera_pose = _sensor_pose(_find_sensor(sensors, "cameraList", 4))
    lidar_pose = _sensor_pose(_find_sensor(sensors, "Lidar3DList", 1))
    if rig_calibration is not None:
        camera_pose = rig_calibration.correct_camera(4, camera_pose)
        lidar_pose = rig_calibration.correct_lidar3d(1, lidar_pose)
    return calibration, camera_pose, lidar_pose


def _read_binary_packets(path: Path):
    with path.open("rb") as source:
        while header := source.read(12):
            if len(header) != 12:
                raise ValueError(f"truncated packet header: {path}")
            payload_size, timestamp_ns = struct.unpack("<IQ", header)
            payload = source.read(payload_size)
            if len(payload) != payload_size:
                raise ValueError(f"truncated packet payload: {path}")
            yield timestamp_ns, payload


def _camera_frames(path: Path):
    assembler = FrameAssembler()
    for received_at_ns, payload in _read_binary_packets(path):
        packet = parse_camera_packet(payload)
        if packet is None:
            continue
        jpeg = assembler.push(packet)
        if jpeg is None:
            continue
        image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is not None:
            yield SimpleNamespace(
                acquisition_time_ns=decode_morai_camera_timestamp_ns(packet.timestamp),
                received_at_ns=received_at_ns,
                image=image,
            )


def _lidar_frames(path: Path) -> tuple[TimestampedSample[object], ...]:
    frames = []
    frame_timestamp_ns = None
    frame_received_ns = None
    points = []
    for received_at_ns, payload in _read_binary_packets(path):
        decoded = decode_vlp16_packet(payload)
        if decoded is None:
            continue
        acquisition_time_ns = decode_vlp16_timestamp_ns(payload, received_at_ns)
        if frame_timestamp_ns is not None and acquisition_time_ns < frame_timestamp_ns:
            raise ValueError("LiDAR acquisition timestamps must be monotonically increasing")
        if frame_timestamp_ns is not None and acquisition_time_ns != frame_timestamp_ns:
            frames.append(TimestampedSample(frame_timestamp_ns, np.concatenate(points)[:, :3], received_at_ns=frame_received_ns))
            points = []
        frame_timestamp_ns = acquisition_time_ns
        frame_received_ns = received_at_ns
        points.append(decoded)
    if frame_timestamp_ns is not None and points:
        frames.append(TimestampedSample(frame_timestamp_ns, np.concatenate(points)[:, :3], received_at_ns=frame_received_ns))
    return tuple(frames)


def _rate_hz(timestamps_ns) -> float | None:
    if len(timestamps_ns) < 2:
        return None
    duration_ns = timestamps_ns[-1] - timestamps_ns[0]
    return (len(timestamps_ns) - 1) * 1_000_000_000 / duration_ns if duration_ns > 0 else None


def _nominal_rate_hz(timestamps_ns) -> float | None:
    if len(timestamps_ns) < 2:
        return None
    median_interval_ns = float(np.median(np.diff(timestamps_ns)))
    return 1_000_000_000 / median_interval_ns if median_interval_ns > 0 else None


def _latency_summary(latencies_ms) -> dict[str, float] | None:
    if not latencies_ms:
        return None
    return {
        "mean": float(np.mean(latencies_ms)),
        "p95": float(np.percentile(latencies_ms, 95)),
        "max": float(np.max(latencies_ms)),
    }


def _collect_correspondences(rows, timestamp_ns, projected, associations, detections):
    """Record one row per clustered LiDAR point with the bbox it was matched to."""

    bbox_by_track = {detection.track_id: detection.bbox for detection in detections}
    position_by_source = {
        int(source): index for index, source in enumerate(projected.source_indices)
    }
    for association in associations:
        box = bbox_by_track.get(association.track_id)
        if not association.lidar_matched or box is None:
            continue
        for source_index in association.source_indices:
            position = position_by_source.get(int(source_index))
            if position is None:
                continue
            rows.append(
                {
                    "timestamp_ns": timestamp_ns,
                    "track_id": association.track_id,
                    "bbox_x1": box.x1,
                    "bbox_y1": box.y1,
                    "bbox_x2": box.x2,
                    "bbox_y2": box.y2,
                    "ego_x": float(projected.ego_xyz[position, 0]),
                    "ego_y": float(projected.ego_xyz[position, 1]),
                    "ego_z": float(projected.ego_xyz[position, 2]),
                    "u": float(projected.u[position]),
                    "v": float(projected.v[position]),
                    "depth": float(projected.depth[position]),
                    "selection_method": "association_selected",
                }
            )


def _draw_detections(image, detections):
    annotated = image.copy()
    for detection in detections:
        box = detection.bbox
        start = (round(box.x1), round(box.y1))
        end = (round(box.x2), round(box.y2))
        cv2.rectangle(annotated, start, end, (0, 255, 0), 2)
        cv2.putText(
            annotated,
            f"ID {detection.track_id} {detection.confidence:.2f}",
            (start[0], max(20, start[1] - 8)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.6,
            (0, 255, 0),
            2,
        )
    return annotated


def _up_to_five_detections(detections):
    selected = list(detections[:5])
    if not selected:
        return ()
    next_track_id = max(detection.track_id for detection in selected) + 1
    while len(selected) < 5:
        selected.append(replace(selected[0], track_id=next_track_id))
        next_track_id += 1
    return tuple(selected)


def main() -> int:
    args = parse_args()
    if args.max_frames < 0:
        raise SystemExit("--max-frames must be non-negative")
    if args.camera_max_delta_ms < 0:
        raise SystemExit("--camera-max-delta-ms must be non-negative")
    if not 0 <= args.candidate_confidence <= 1:
        raise SystemExit("--candidate-confidence must be in the [0, 1] range")
    rig_calibration = (
        None
        if args.disable_sensor_rig_calibration
        else load_sensor_rig_calibration(args.sensor_rig_calibration)
    )
    measurements = args.sample_dir / "target_measurements"
    camera_path = measurements / "camera-4.bin"
    lidar_path = measurements / "lidar3d-1.bin"
    calibration, camera_pose, lidar_pose = _load_calibration(args.sample_dir, rig_calibration)
    center_calibrations = load_vehicle_center_calibrations(args.center_calibration)
    if (
        rig_calibration is not None
        and center_calibrations.split_id != rig_calibration.split_id
    ):
        raise ValueError("sensor-rig and vehicle-center calibration split IDs do not match")
    tracker_config_path = AI_ROOT / "configs" / "botsort_vehicle_reid.yaml"
    tracker_settings = yaml.safe_load(tracker_config_path.read_text(encoding="utf-8"))
    sample_meta = _load_sample_meta(args.sample_dir)
    vehicle_profile = args.vehicle_profile or sample_meta.get("vehicle_model", {}).get("suspect")
    camera = tuple(
        TimestampedSample(frame.acquisition_time_ns, frame, received_at_ns=frame.received_at_ns)
        for frame in _camera_frames(camera_path)
    )
    lidar = _lidar_frames(lidar_path)
    print(f"loaded camera={len(camera)} lidar={len(lidar)}", flush=True)
    synchronize = synchronize_causally_to_lidar if args.sync_policy == "causal" else synchronize_to_lidar
    synchronized = synchronize(
        lidar, camera, (), (),
        TimeSyncPolicy(camera_max_delta_ns=round(args.camera_max_delta_ms * 1_000_000)),
    )
    if args.max_frames:
        synchronized = synchronized[: args.max_frames]

    tracker = UltralyticsVehicleTracker.load(
        TrackerConfig(
            model=args.model,
            tracker=tracker_config_path,
            confidence=args.candidate_confidence,
            device=args.device,
        )
    )
    detection_buffer = DetectionFrameBuffer(max_frames=None)
    tracking_latencies_ms = []
    camera_detection_confidences = []
    camera_track_ids = []
    camera_appearance_count = 0
    camera_appearance_dimensions = set()
    for sequence, camera_sample in enumerate(camera):
        started_ns = perf_counter_ns()
        tracked = tracker.track(
            camera_sample.value.image,
            acquired_at_ns=camera_sample.timestamp_ns,
            frame_sequence=sequence,
        )
        tracking_latencies_ms.append((perf_counter_ns() - started_ns) / 1_000_000)
        detection_buffer.append(tracked.frame)
        camera_detection_confidences.extend(
            detection.confidence for detection in tracked.frame.detections
        )
        camera_track_ids.extend(detection.track_id for detection in tracked.frame.detections)
        camera_appearance_count += sum(
            detection.appearance is not None for detection in tracked.frame.detections
        )
        camera_appearance_dimensions.update(
            len(detection.appearance)
            for detection in tracked.frame.detections
            if detection.appearance is not None
        )
        if (sequence + 1) % 50 == 0:
            print(f"tracked {sequence + 1}/{len(camera)}", flush=True)

    args.output_dir.mkdir(parents=True, exist_ok=True)
    csv_path = args.output_dir / "lidar_vehicle_associations.csv"
    frame_sync_path = args.output_dir / "frame_sync.csv"
    performance_path = args.output_dir / "processing_performance.json"
    video_path = None if args.no_video else args.output_dir / "lidar_vehicle_associations.mp4"
    writer = None if video_path is None else cv2.VideoWriter(
        str(video_path),
        cv2.VideoWriter_fourcc(*"mp4v"),
        5.0,
        (calibration.width, calibration.height),
    )
    rows = []
    frame_sync_rows = []
    mapping_latencies_ms = []
    five_track_mapping_latencies_ms = []
    matched = 0
    detections = 0
    maximum_tracks = 0
    try:
        correspondence_rows: list[dict[str, object]] = []
        frame_index = -1
        for synced in synchronized:
            frame_index += 1
            detection_match = (
                detection_buffer.nearest(
                    synced.camera.timestamp_ns if args.sync_policy == "causal" else synced.timestamp_ns,
                    max_delta_ns=(
                        0 if args.sync_policy == "causal"
                        else round(args.camera_max_delta_ms * 1_000_000)
                    ),
                )
                if synced.camera is not None else None
            )
            detection_frame = detection_match.frame if detection_match is not None else None
            reason = (
                synced.reasons[0] if synced.camera is None
                else detection_match.reason
            )
            camera_delta_ns = (
                synced.camera_delta_ns if args.sync_policy == "causal"
                else detection_match.delta_ns if detection_match is not None else None
            )
            detection_count = len(detection_frame.detections) if detection_frame else 0
            frame_sync_rows.append({
                "lidar_timestamp_ns": synced.timestamp_ns,
                "normalized_timestamp_ns": synced.timestamp_ns,
                "lidar_alignment_basis": "vlp_hour_reconstructed_epoch",
                "lidar_received_at_ns": synced.lidar.received_at_ns,
                "camera_timestamp_ns": detection_frame.timestamp_ns if detection_frame else None,
                "camera_alignment_basis": "morai_acquisition_epoch",
                "camera_received_at_ns": synced.camera.received_at_ns if synced.camera else None,
                "receive_clock_basis": "host_epoch",
                "mapping_completed_monotonic_ns": None,
                "camera_delta_ms": (
                    camera_delta_ns / 1_000_000
                    if camera_delta_ns is not None
                    else None
                ),
                "camera_frame_sequence": (
                    detection_frame.frame_sequence if detection_frame else None
                ),
                "detection_count": detection_count,
                "valid": detection_frame is not None,
                "reason": reason,
                "sync_policy": args.sync_policy,
            })
            if synced.camera is None or detection_frame is None:
                continue
            frame = synced.camera.value
            maximum_tracks = max(maximum_tracks, len(detection_frame.detections))
            mapping_started_ns = perf_counter_ns()
            projected = project_lidar_to_image(
                synced.lidar.value,
                lidar_pose,
                camera_pose,
                calibration,
                max_range_m=80.0,
            )
            associations = associate_lidar_to_tracks(
                projected,
                detection_frame.detections,
                LidarAssociationPolicy(),
                center_calibrations=center_calibrations,
                vehicle_profile_by_track={
                    detection.track_id: vehicle_profile
                    for detection in detection_frame.detections
                    if vehicle_profile is not None
                },
            )
            mapping_latencies_ms.append((perf_counter_ns() - mapping_started_ns) / 1_000_000)
            frame_sync_rows[-1]["mapping_completed_monotonic_ns"] = perf_counter_ns()
            if (
                args.export_correspondences is not None
                and frame_index % max(1, args.correspondence_stride) == 0
            ):
                _collect_correspondences(
                    correspondence_rows,
                    synced.lidar.timestamp_ns,
                    projected,
                    associations,
                    detection_frame.detections,
                )
            benchmark_detections = _up_to_five_detections(detection_frame.detections)
            if benchmark_detections:
                benchmark_started_ns = perf_counter_ns()
                associate_lidar_to_tracks(
                    projected,
                    benchmark_detections,
                    LidarAssociationPolicy(),
                    center_calibrations=center_calibrations,
                    vehicle_profile_by_track={
                        detection.track_id: vehicle_profile
                        for detection in benchmark_detections
                        if vehicle_profile is not None
                    },
                )
                five_track_mapping_latencies_ms.append(
                    (perf_counter_ns() - benchmark_started_ns) / 1_000_000
                )
            annotated = None if writer is None else _draw_detections(frame.image, detection_frame.detections)
            camera_confidence_by_track = {
                detection.track_id: detection.confidence
                for detection in detection_frame.detections
            }
            camera_appearance_by_track = {
                detection.track_id: detection.appearance
                for detection in detection_frame.detections
            }
            for association in associations:
                detections += 1
                matched += int(association.lidar_matched)
                row = asdict(association)
                covariance = row.pop("center_covariance_xy")
                row["center_covariance_xx"] = covariance[0] if covariance else None
                row["center_covariance_xy"] = covariance[1] if covariance else None
                row["center_covariance_yx"] = covariance[2] if covariance else None
                row["center_covariance_yy"] = covariance[3] if covariance else None
                row["center_reasons"] = "|".join(row["center_reasons"])
                row.update({
                    "timestamp_ns": synced.timestamp_ns,
                    "camera_timestamp_ns": detection_frame.timestamp_ns,
                    "camera_delta_ms": camera_delta_ns / 1_000_000,
                    "camera_frame_sequence": detection_frame.frame_sequence,
                    "camera_detection_confidence": camera_confidence_by_track.get(
                        association.track_id
                    ),
                    "appearance_embedding": (
                        json.dumps(camera_appearance_by_track[association.track_id])
                        if camera_appearance_by_track.get(association.track_id) is not None
                        else None
                    ),
                })
                row.pop("source_indices")
                rows.append(row)
                if association.lidar_matched and annotated is not None:
                    mask = np.isin(projected.source_indices, association.source_indices)
                    for u, v in zip(projected.u[mask], projected.v[mask]):
                        cv2.circle(annotated, (round(float(u)), round(float(v))), 2, (0, 255, 255), -1)
            if writer is not None:
                writer.write(annotated)
    finally:
        if writer is not None:
            writer.release()

    fieldnames = [
        "timestamp_ns", "camera_timestamp_ns", "camera_delta_ms", "camera_frame_sequence",
        "track_id", "camera_detection_confidence", "appearance_embedding", "surface_relative_x", "surface_relative_y", "surface_relative_z",
        "center_relative_x", "center_relative_y", "center_relative_z",
        "center_covariance_xx", "center_covariance_xy", "center_covariance_yx",
        "center_covariance_yy", "center_confidence", "center_calibration_version",
        "vehicle_profile", "observation_direction", "center_reasons", "lidar_matched",
        "point_count", "range_std_m", "confidence", "candidate_count",
        "selected_depth_m", "horizontal_span_m", "vertical_span_m",
        "bbox_width_fraction", "reason",
    ]
    with csv_path.open("w", encoding="utf-8-sig", newline="") as output:
        csv_writer = csv.DictWriter(output, fieldnames=fieldnames)
        csv_writer.writeheader()
        csv_writer.writerows(rows)
    with frame_sync_path.open("w", encoding="utf-8-sig", newline="") as output:
        csv_writer = csv.DictWriter(
            output,
            fieldnames=[
                "lidar_timestamp_ns", "normalized_timestamp_ns", "lidar_alignment_basis",
                "lidar_received_at_ns", "camera_timestamp_ns", "camera_alignment_basis",
                "camera_received_at_ns", "receive_clock_basis", "mapping_completed_monotonic_ns",
                "camera_delta_ms", "camera_frame_sequence",
                "detection_count", "valid", "reason", "sync_policy",
            ],
        )
        csv_writer.writeheader()
        csv_writer.writerows(frame_sync_rows)

    camera_timestamps = [sample.timestamp_ns for sample in camera]
    mapping_timestamps = [sample.timestamp_ns for sample in synchronized]
    track_ids = [row["track_id"] for row in rows]
    performance = {
        "configuration": {
            "model": str(args.model),
            "tracker": str(tracker_config_path),
            "candidate_confidence": args.candidate_confidence,
            "sensor_rig_calibration": (
                rig_calibration.version if rig_calibration is not None else None
            ),
            "sensor_rig_split_id": (
                rig_calibration.split_id if rig_calibration is not None else None
            ),
            "vehicle_center_calibration": center_calibrations.version,
            "vehicle_center_split_id": center_calibrations.split_id,
            "track_high_thresh": float(tracker_settings["track_high_thresh"]),
            "track_low_thresh": float(tracker_settings["track_low_thresh"]),
            "new_track_thresh": float(tracker_settings["new_track_thresh"]),
        },
        "camera_tracking": {
            "frame_count": len(camera),
            "input_rate_hz": _rate_hz(camera_timestamps),
            "nominal_rate_hz": _nominal_rate_hz(camera_timestamps),
            "latency_ms": _latency_summary(tracking_latencies_ms),
            "cold_start_latency_ms": tracking_latencies_ms[0] if tracking_latencies_ms else None,
            "steady_state_latency_ms": _latency_summary(tracking_latencies_ms[1:]),
            "within_100ms_rate": (
                sum(latency <= 100 for latency in tracking_latencies_ms) / len(tracking_latencies_ms)
                if tracking_latencies_ms
                else None
            ),
            "steady_state_within_100ms_rate": (
                sum(latency <= 100 for latency in tracking_latencies_ms[1:]) / len(tracking_latencies_ms[1:])
                if len(tracking_latencies_ms) > 1
                else None
            ),
            "tracked_detection_count": len(camera_detection_confidences),
            "appearance_embedding_count": camera_appearance_count,
            "appearance_embedding_dimensions": sorted(camera_appearance_dimensions),
            "tracked_detection_confidence": _latency_summary(camera_detection_confidences),
            "below_new_track_threshold_count": sum(
                confidence < float(tracker_settings["new_track_thresh"])
                for confidence in camera_detection_confidences
            ),
            "below_track_high_threshold_count": sum(
                confidence < float(tracker_settings["track_high_thresh"])
                for confidence in camera_detection_confidences
            ),
            "unique_track_ids": sorted(set(camera_track_ids)),
        },
        "lidar_mapping": {
            "frame_count": len(synchronized),
            "source_rate_hz": _rate_hz(mapping_timestamps),
            "nominal_rate_hz": _nominal_rate_hz(mapping_timestamps),
            "latency_ms": _latency_summary(mapping_latencies_ms),
            "maximum_tracks_observed": maximum_tracks,
        },
        "five_track_association_benchmark": {
            "synthetic_track_count": 5,
            "latency_ms": _latency_summary(five_track_mapping_latencies_ms),
        },
        "synchronization": {
            "policy": args.sync_policy,
            "alignment_clock": "sensor_acquisition",
            "availability_clock": "host_epoch" if args.sync_policy == "causal" else None,
            "detector_ready_time_recorded": False,
            "valid_count": sum(row["valid"] for row in frame_sync_rows),
            "invalid_count": sum(not row["valid"] for row in frame_sync_rows),
            "max_delta_ms": args.camera_max_delta_ms,
            "camera_clock_quality": audit_timestamp_sequence(camera, jump_threshold_ns=500_000_000),
            "lidar_clock_quality": audit_timestamp_sequence(lidar, jump_threshold_ns=500_000_000),
        },
        "tracking": {
            "unique_track_ids": sorted(set(track_ids)),
            "track_id_changes": sum(left != right for left, right in zip(track_ids, track_ids[1:])),
        },
    }
    performance_path.write_text(
        json.dumps(performance, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    print(
        f"camera_frames={len(camera)} camera_rate_hz={performance['camera_tracking']['input_rate_hz']:.3f} "
        f"mapping_frames={len(synchronized)} mapping_rate_hz={performance['lidar_mapping']['source_rate_hz']:.3f}"
    )
    print(f"detections={detections} matched={matched} id_changes={performance['tracking']['track_id_changes']}")
    print(f"match_rate={matched / detections:.3f}" if detections else "match_rate=N/A")
    if args.export_correspondences is not None:
        args.export_correspondences.parent.mkdir(parents=True, exist_ok=True)
        with args.export_correspondences.open("w", encoding="utf-8-sig", newline="") as output:
            correspondence_writer = csv.DictWriter(
                output,
                fieldnames=list(correspondence_rows[0]) if correspondence_rows else [],
            )
            if correspondence_rows:
                correspondence_writer.writeheader()
                correspondence_writer.writerows(correspondence_rows)
        frames = len({row["timestamp_ns"] for row in correspondence_rows})
        print(f"correspondences={args.export_correspondences.resolve()} points={len(correspondence_rows)} frames={frames}")
    print(f"csv={csv_path.resolve()}")
    print(f"frame_sync={frame_sync_path.resolve()}")
    print(f"performance={performance_path.resolve()}")
    if video_path is not None:
        print(f"video={video_path.resolve()}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
