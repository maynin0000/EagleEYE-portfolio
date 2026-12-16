"""Validate Camera-LiDAR extrinsic and intrinsic alignment from exported correspondences."""

from __future__ import annotations

import argparse
import csv
import json
import struct
import sys
from dataclasses import asdict
from pathlib import Path

import cv2
import numpy as np

AI_ROOT = Path(__file__).resolve().parents[1]
REPOSITORY_ROOT = AI_ROOT.parent
sys.path.insert(0, str(AI_ROOT / "src"))
sys.path.insert(0, str(REPOSITORY_ROOT / "tools" / "morai-camera-tester"))
sys.path.insert(0, str(REPOSITORY_ROOT / "tools" / "morai-fusion-tester"))

from morai_camera_tool import FrameAssembler, parse_camera_packet
from morai_fusion_tool import decode_vlp16_packet

from eagleeye_ai.evaluation import (
    AlignmentEvidenceGates,
    Correspondence,
    derive_intrinsic_candidates,
    evaluate_alignment_evidence,
    fit_axis,
    intrinsic_disagreement,
    residuals,
    sensitivity,
    summarize_by_distance,
)
from eagleeye_ai.fusion_mapping import (
    CameraCalibration,
    SensorPose,
    decode_morai_camera_timestamp_ns,
    decode_vlp16_timestamp_ns,
    project_lidar_to_image,
    sensor_to_ego,
)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sample_dir", type=Path)
    parser.add_argument(
        "--correspondences",
        type=Path,
        default=AI_ROOT / "runs" / "story159" / "correspondences.csv",
    )
    parser.add_argument("--output-dir", type=Path, default=AI_ROOT / "runs" / "story159")
    parser.add_argument("--min-points", type=int, default=20, help="대응점 1건의 최소 군집 점 개수")
    parser.add_argument("--translation-delta-m", type=float, default=0.05)
    parser.add_argument("--rotation-delta-deg", type=float, default=1.0)
    parser.add_argument(
        "--gate-config",
        type=Path,
        default=AI_ROOT / "configs" / "regression" / "extrinsic_validation.json",
    )
    parser.add_argument(
        "--correspondence-source",
        choices=("auto", "association_selected", "manual_landmark", "calibration_target"),
        default="auto",
        help="auto reads selection_method from CSV and treats legacy CSV as association_selected",
    )
    parser.add_argument("--overlay-max-frames", type=int, default=30)
    parser.add_argument("--skip-overlay", action="store_true")
    parser.add_argument(
        "--gt-box-select",
        action="store_true",
        help="현재 projection 대신 MORAI GT 3D box로 LiDAR 점을 독립 선택한다.",
    )
    parser.add_argument("--gt-box-margin-m", type=float, default=0.35)
    return parser.parse_args()


def _find_sensor(config: dict, list_name: str, sensor_id: int) -> dict:
    for sensor in config[list_name]:
        if int(sensor.get("m_SensorUniqueID", sensor.get("UniqueID"))) == sensor_id:
            return sensor
    raise ValueError(f"sensor {list_name}/{sensor_id} was not found")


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


def _load_correspondences(
    path: Path,
    minimum_points: int,
) -> tuple[list[Correspondence], set[str]]:
    grouped: dict[tuple[int, int], dict[str, object]] = {}
    source_methods: set[str] = set()
    with path.open(encoding="utf-8-sig", newline="") as source:
        for row in csv.DictReader(source):
            source_methods.add(row.get("selection_method") or "association_selected")
            key = (int(row["timestamp_ns"]), int(row["track_id"]))
            entry = grouped.setdefault(
                key,
                {
                    "bbox": (
                        float(row["bbox_x1"]),
                        float(row["bbox_y1"]),
                        float(row["bbox_x2"]),
                        float(row["bbox_y2"]),
                    ),
                    "points": [],
                },
            )
            entry["points"].append(
                (float(row["ego_x"]), float(row["ego_y"]), float(row["ego_z"]))
            )
    rows = []
    for (timestamp_ns, track_id), entry in sorted(grouped.items()):
        points = entry["points"]
        if len(points) < minimum_points:
            continue
        rows.append(
            Correspondence(
                timestamp_ns=timestamp_ns,
                track_id=track_id,
                bbox=entry["bbox"],
                points_ego=np.array(points, dtype=np.float64),
            )
        )
    return rows, source_methods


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


def _camera_frames(path: Path) -> list[tuple[int, np.ndarray]]:
    assembler = FrameAssembler()
    frames = []
    for _received_at_ns, payload in _read_binary_packets(path):
        packet = parse_camera_packet(payload)
        if packet is None:
            continue
        jpeg = assembler.push(packet)
        if jpeg is None:
            continue
        image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is not None:
            frames.append((decode_morai_camera_timestamp_ns(packet.timestamp), image))
    return frames


def _lidar_frames(path: Path) -> list[tuple[int, np.ndarray]]:
    frames: list[tuple[int, np.ndarray]] = []
    frame_timestamp_ns = None
    points: list[np.ndarray] = []
    for received_at_ns, payload in _read_binary_packets(path):
        decoded = decode_vlp16_packet(payload)
        if decoded is None:
            continue
        acquisition_time_ns = decode_vlp16_timestamp_ns(payload, received_at_ns)
        if frame_timestamp_ns is not None and acquisition_time_ns != frame_timestamp_ns:
            frames.append((frame_timestamp_ns, np.concatenate(points)[:, :3]))
            points = []
        frame_timestamp_ns = acquisition_time_ns
        points.append(decoded)
    if frame_timestamp_ns is not None and points:
        frames.append((frame_timestamp_ns, np.concatenate(points)[:, :3]))
    return frames


def _load_gt_boxes(sample_dir: Path) -> list[dict[str, float]]:
    rows = []
    path = sample_dir / "target_gt" / "gt.csv"
    with path.open(encoding="utf-8-sig", newline="") as source:
        for row in csv.DictReader(source):
            rows.append(
                {
                    "timestamp_ns": int(row["t_sim_us"]) * 1000,
                    "x": float(row["rel_x"]),
                    "y": float(row["rel_y"]),
                    "heading_rad": np.deg2rad(float(row["rel_heading_deg"])),
                    "length": float(row["sus_bbox_len"]),
                    "width": float(row["sus_bbox_width"]),
                    "height": float(row["sus_bbox_height"]),
                }
            )
    return rows


def _gt_box_correspondences(
    sample_dir: Path,
    items: list[Correspondence],
    lidar_pose: SensorPose,
    *,
    minimum_points: int,
    margin_m: float,
) -> list[Correspondence]:
    if margin_m < 0:
        raise ValueError("GT box margin must be non-negative")
    lidar_frames = _lidar_frames(sample_dir / "target_measurements" / "lidar3d-1.bin")
    gt_boxes = _load_gt_boxes(sample_dir)
    selected = []
    for item in items:
        lidar_timestamp_ns, sensor_points = min(
            lidar_frames,
            key=lambda row: abs(row[0] - item.timestamp_ns),
        )
        box = min(gt_boxes, key=lambda row: abs(row["timestamp_ns"] - item.timestamp_ns))
        if abs(lidar_timestamp_ns - item.timestamp_ns) > 100_000_000:
            continue
        if abs(box["timestamp_ns"] - item.timestamp_ns) > 150_000_000:
            continue
        ego_points = sensor_to_ego(sensor_points, lidar_pose)
        dx = ego_points[:, 0] - box["x"]
        dy = ego_points[:, 1] - box["y"]
        cosine = np.cos(box["heading_rad"])
        sine = np.sin(box["heading_rad"])
        longitudinal = cosine * dx + sine * dy
        lateral = -sine * dx + cosine * dy
        mask = (
            (np.abs(longitudinal) <= box["length"] / 2 + margin_m)
            & (np.abs(lateral) <= box["width"] / 2 + margin_m)
            & (ego_points[:, 2] >= 0.2)
            & (ego_points[:, 2] <= box["height"] + 0.3)
        )
        points = ego_points[mask]
        if len(points) < minimum_points:
            continue
        selected.append(
            Correspondence(
                timestamp_ns=item.timestamp_ns,
                track_id=item.track_id,
                bbox=item.bbox,
                points_ego=points,
            )
        )
    return selected


def _draw_projection(
    image: np.ndarray,
    item: Correspondence,
    camera_pose: SensorPose,
    calibration: CameraCalibration,
    label: str,
) -> np.ndarray:
    output = image.copy()
    x1, y1, x2, y2 = (round(value) for value in item.bbox)
    cv2.rectangle(output, (x1, y1), (x2, y2), (0, 255, 0), 2)
    projected = project_lidar_to_image(
        item.points_ego,
        SensorPose(0.0, 0.0, 0.0),
        camera_pose,
        calibration,
        max_range_m=1e6,
    )
    for u, v in zip(projected.u, projected.v):
        cv2.circle(output, (round(float(u)), round(float(v))), 1, (0, 0, 255), -1)
    cv2.putText(
        output,
        label,
        (12, 28),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.7,
        (255, 255, 255),
        2,
    )
    return output


def _render_overlay_video(
    sample_dir: Path,
    correspondences: list[Correspondence],
    camera_pose: SensorPose,
    applied: CameraCalibration,
    fitted: CameraCalibration,
    path: Path,
    maximum_frames: int,
) -> int:
    if maximum_frames <= 0:
        return 0
    frames = _camera_frames(sample_dir / "target_measurements" / "camera-4.bin")
    if not frames:
        return 0
    path.parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(
        str(path),
        cv2.VideoWriter_fourcc(*"mp4v"),
        5.0,
        (applied.width * 2, applied.height),
    )
    written = 0
    try:
        seen_timestamps: set[int] = set()
        for item in correspondences:
            if item.timestamp_ns in seen_timestamps:
                continue
            seen_timestamps.add(item.timestamp_ns)
            _timestamp_ns, image = min(frames, key=lambda row: abs(row[0] - item.timestamp_ns))
            before = _draw_projection(
                image,
                item,
                camera_pose,
                applied,
                f"applied fx={applied.fx:.2f}",
            )
            after = _draw_projection(
                image,
                item,
                camera_pose,
                fitted,
                f"fitted fx={fitted.fx:.2f}",
            )
            writer.write(np.hstack((before, after)))
            written += 1
            if written >= maximum_frames:
                break
    finally:
        writer.release()
    return written


def _load_gates(path: Path) -> tuple[str, AlignmentEvidenceGates]:
    payload = json.loads(path.read_text(encoding="utf-8"))
    if payload.get("schema_version") != 1:
        raise ValueError("unsupported extrinsic validation gate schema")
    return payload["validation_config_version"], AlignmentEvidenceGates(
        min_correspondence_count=int(payload["min_correspondence_count"]),
        min_populated_distance_bands=int(payload["min_populated_distance_bands"]),
        max_horizontal_abs_mean_px=float(payload["max_horizontal_abs_mean_px"]),
        max_horizontal_abs_p95_px=float(payload["max_horizontal_abs_p95_px"]),
        min_inside_bbox_ratio=float(payload["min_inside_bbox_ratio"]),
        min_overlay_frames=int(payload["min_overlay_frames"]),
        independent_sources=tuple(payload["independent_sources"]),
    )


def main() -> int:
    args = parse_args()
    sensors = json.loads((args.sample_dir / "context" / "sensors.json").read_text(encoding="utf-8"))
    camera_info = json.loads(
        (args.sample_dir / "context" / "camera_info.json").read_text(encoding="utf-8")
    )
    camera_config = _find_sensor(sensors, "cameraList", 4)["cc"]
    camera_pose = _sensor_pose(_find_sensor(sensors, "cameraList", 4))
    lidar_pose = _sensor_pose(_find_sensor(sensors, "Lidar3DList", 1))
    applied = CameraCalibration(
        width=int(camera_info["width"]),
        height=int(camera_info["height"]),
        fx=float(camera_info["K"][0][0]),
        fy=float(camera_info["K"][1][1]),
        cx=float(camera_info["K"][0][2]),
        cy=float(camera_info["K"][1][2]),
    )

    candidates = derive_intrinsic_candidates(camera_config)
    disagreement = intrinsic_disagreement(candidates)

    correspondences, detected_sources = _load_correspondences(
        args.correspondences,
        args.min_points,
    )
    if args.gt_box_select:
        correspondences = _gt_box_correspondences(
            args.sample_dir,
            correspondences,
            lidar_pose,
            minimum_points=args.min_points,
            margin_m=args.gt_box_margin_m,
        )
        detected_sources = {"gt_3d_box"}
    if len(correspondences) < 9:
        print(
            f"correspondence count {len(correspondences)} is below the required 9",
            file=sys.stderr,
        )
        return 2

    per_candidate = []
    for candidate in candidates:
        calibration = CameraCalibration(
            width=applied.width,
            height=applied.height,
            fx=candidate.fx,
            fy=candidate.fy if candidate.fy is not None else applied.fy,
            cx=applied.cx,
            cy=applied.cy,
        )
        rows = residuals(correspondences, camera_pose, calibration)
        if not rows:
            continue
        horizontal = fit_axis(rows, "u", applied.cx)
        vertical = fit_axis(rows, "v", applied.cy)
        per_candidate.append(
            {
                "source": candidate.source,
                "fx": calibration.fx,
                "fy": calibration.fy,
                "horizontal_fov_deg": candidate.horizontal_fov_deg,
                "du_abs_mean_px": float(np.mean([abs(row.du) for row in rows])),
                "dv_abs_mean_px": float(np.mean([abs(row.dv) for row in rows])),
                "inside_bbox_ratio_mean": float(np.mean([row.inside_bbox_ratio for row in rows])),
                "u_fit": asdict(horizontal)
                | {"implied_focal_scale": horizontal.implied_focal_scale()},
                "v_fit": asdict(vertical) | {"implied_focal_scale": vertical.implied_focal_scale()},
            }
        )

    applied_rows = residuals(correspondences, camera_pose, applied)
    applied_horizontal = fit_axis(applied_rows, "u", applied.cx)
    fitted = CameraCalibration(
        width=applied.width,
        height=applied.height,
        fx=applied.fx * applied_horizontal.implied_focal_scale(),
        fy=applied.fy,
        cx=applied.cx,
        cy=applied.cy,
    )
    fitted_rows = residuals(correspondences, camera_pose, fitted)
    overlay_path = args.output_dir / "extrinsic_overlay.mp4"
    overlay_frames = 0
    if not args.skip_overlay:
        overlay_frames = _render_overlay_video(
            args.sample_dir,
            correspondences,
            camera_pose,
            applied,
            fitted,
            overlay_path,
            args.overlay_max_frames,
        )
    source_method = args.correspondence_source
    if source_method == "auto":
        source_method = next(iter(detected_sources)) if len(detected_sources) == 1 else "mixed"
    distance_bands = summarize_by_distance(applied_rows)
    gate_version, gates = _load_gates(args.gate_config)
    evidence = evaluate_alignment_evidence(
        applied_rows,
        distance_bands,
        correspondence_count=len(correspondences),
        source_method=source_method,
        overlay_frames=overlay_frames,
        gates=gates,
    )
    summary = {
        "correspondence_count": len(correspondences),
        "point_count": int(sum(len(item.points_ego) for item in correspondences)),
        "camera_pose": asdict(camera_pose),
        "applied_intrinsic": asdict(applied),
        "applied_intrinsic_source": "context/camera_info.json K",
        "declared_candidates": [asdict(candidate) for candidate in candidates],
        "intrinsic_disagreement": disagreement,
        "candidate_comparison": per_candidate,
        "fitted_horizontal_intrinsic": asdict(fitted),
        "fitted_horizontal_comparison": {
            "du_abs_mean_px": float(np.mean([abs(row.du) for row in fitted_rows])),
            "du_abs_p95_px": float(np.percentile([abs(row.du) for row in fitted_rows], 95)),
            "inside_bbox_ratio_mean": float(
                np.mean([row.inside_bbox_ratio for row in fitted_rows])
            ),
        },
        "correspondence_source_method": source_method,
        "distance_bands": distance_bands,
        "pose_sensitivity": sensitivity(
            correspondences,
            camera_pose,
            applied,
            translation_delta_m=args.translation_delta_m,
            rotation_delta_deg=args.rotation_delta_deg,
        ),
        "vertical_residual_note": (
            "LiDAR 는 차량 표면만 관측하므로 dv 에는 차량 기하에 의한 계통 편향이 있다. "
            "extrinsic 판정은 du 를 기준으로 한다."
        ),
        "validation_config_version": gate_version,
        "alignment_evidence": evidence,
        "overlay": {
            "path": str(overlay_path.resolve()) if overlay_frames else None,
            "frames": overlay_frames,
        },
    }

    args.output_dir.mkdir(parents=True, exist_ok=True)
    residual_path = args.output_dir / "extrinsic_residuals.csv"
    summary_path = args.output_dir / "extrinsic_summary.json"
    rows = [asdict(row) for row in applied_rows]
    with residual_path.open("w", encoding="utf-8-sig", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=list(rows[0]) if rows else [])
        if rows:
            writer.writeheader()
            writer.writerows(rows)
    summary_path.write_text(
        json.dumps(summary, ensure_ascii=False, indent=2, allow_nan=False),
        encoding="utf-8",
    )

    print(f"correspondences={len(correspondences)} points={summary['point_count']}")
    print(f"fx 후보 불일치 = {disagreement['fx_relative_spread'] * 100:.2f}%")
    for entry in per_candidate:
        print(
            f"  {entry['source']:<24} fx={entry['fx']:8.3f} "
            f"|du|={entry['du_abs_mean_px']:6.2f}px slope_u={entry['u_fit']['slope']:+.5f} "
            f"intercept_u={entry['u_fit']['intercept']:+.2f}px inside={entry['inside_bbox_ratio_mean']:.3f}"
        )
    print(f"residuals={residual_path.resolve()}")
    print(f"summary={summary_path.resolve()}")
    print(f"overlay={overlay_path.resolve()} frames={overlay_frames}")
    for gate in evidence["gate_results"]:
        if not gate["passed"]:
            print(
                f"failed gate: {gate['name']} measured={gate['measured']} "
                f"{gate['comparison']} {gate['limit']}"
            )
    return 0 if evidence["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
