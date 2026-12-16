r"""Inspect, fuse, and convert recorded MORAI camera and VLP-16 streams.

Commands:
    overlay: Project VLP-16 points onto recorded camera frames.
    fuse: Associate camera tracks with projected LiDAR points.
    video: Convert a recorded camera stream to MP4.

This is a calibration/synchronization inspection tool, not yet an object matcher.
It uses the host receive timestamps stored in the .mraw files.

Example (PowerShell):
    .\.venv\Scripts\python.exe .\tools\morai-fusion-tester\morai_fusion_tool.py overlay `
        .\ai\datasets\raw\cam_lidar_test_01 --show
"""

from __future__ import annotations

import argparse
import bisect
import csv
import math
import statistics
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Iterator

import cv2
import numpy as np

TOOLS_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(TOOLS_DIR / "morai-camera-tester"))
sys.path.insert(0, str(TOOLS_DIR / "morai-sensor-tester"))

from morai_camera_tool import FrameAssembler, decode_sim_time, parse_camera_packet
from morai_sensor_tool import read_raw_records


VLP16_VERTICAL_DEGREES = np.array(
    [-15, 1, -13, 3, -11, 5, -9, 7, -7, 9, -5, 11, -3, 13, -1, 15],
    dtype=np.float32,
)
VLP16_VERTICAL_RADIANS = np.deg2rad(VLP16_VERTICAL_DEGREES)
VLP16_PACKET_SIZE = 1206
VLP16_BLOCK_COUNT = 12
VLP16_BLOCK_SIZE = 100
VLP16_BLOCK_FLAG = b"\xff\xee"


@dataclass(frozen=True)
class CameraFrame:
    receive_time_ns: int
    simulation_time_s: float
    image: np.ndarray


@dataclass(frozen=True)
class LidarPacket:
    receive_time_ns: int
    points: np.ndarray  # N x 4: forward, left, up, reflectivity


@dataclass(frozen=True)
class ProjectedPointCloud:
    """LiDAR points that project inside one camera image."""

    u: np.ndarray
    v: np.ndarray
    ranges: np.ndarray
    lidar_xyz: np.ndarray
    vehicle_xyz: np.ndarray
    reflectivity: np.ndarray


def parse_overlay_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path, help="Folder containing camera.mraw and lidar3d.mraw")
    parser.add_argument("--output", type=Path, help="Output MP4; defaults to SESSION/lidar_overlay.mp4")
    parser.add_argument("--show", action="store_true", help="Show frames while writing the video")
    parser.add_argument("--camera-xyz", type=float, nargs=3, default=(1.76, 0.0, 1.08))
    parser.add_argument("--lidar-xyz", type=float, nargs=3, default=(0.81, 0.0, 1.62))
    parser.add_argument("--camera-rpy", type=float, nargs=3, default=(0.0, 0.0, 0.0))
    parser.add_argument("--lidar-rpy", type=float, nargs=3, default=(0.0, 0.0, 0.0))
    parser.add_argument("--horizontal-fov", type=float, default=90.0)
    parser.add_argument(
        "--scan-window-ms",
        type=float,
        default=110.0,
        help="LiDAR packets selected before and after each camera frame",
    )
    parser.add_argument("--min-range", type=float, default=1.0)
    parser.add_argument("--max-range", type=float, default=80.0)
    parser.add_argument("--point-stride", type=int, default=2)
    parser.add_argument("--point-radius", type=int, default=1)
    return parser.parse_args()


def rotation_matrix_rpy(rpy_degrees: tuple[float, float, float]) -> np.ndarray:
    roll, pitch, yaw = np.deg2rad(np.asarray(rpy_degrees, dtype=np.float64))
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=np.float64)
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=np.float64)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=np.float64)
    return rz @ ry @ rx


def normalized_azimuth_delta(next_degrees: float, current_degrees: float) -> float:
    return (next_degrees - current_degrees) % 360.0


def decode_vlp16_packet(payload: bytes) -> np.ndarray | None:
    """Decode one MORAI/Velodyne legacy 1206-byte packet into ROS-style XYZ."""
    if len(payload) != VLP16_PACKET_SIZE:
        return None

    azimuths = np.empty(VLP16_BLOCK_COUNT, dtype=np.float32)
    blocks: list[np.ndarray] = []
    for block_index in range(VLP16_BLOCK_COUNT):
        offset = block_index * VLP16_BLOCK_SIZE
        if payload[offset : offset + 2] != VLP16_BLOCK_FLAG:
            return None
        azimuths[block_index] = struct.unpack_from("<H", payload, offset + 2)[0] * 0.01
        raw = np.frombuffer(payload, dtype=np.uint8, count=96, offset=offset + 4).reshape(32, 3)
        blocks.append(raw)

    previous_delta = normalized_azimuth_delta(float(azimuths[1]), float(azimuths[0]))
    packet_points: list[np.ndarray] = []
    for block_index, raw in enumerate(blocks):
        if block_index + 1 < VLP16_BLOCK_COUNT:
            block_delta = normalized_azimuth_delta(
                float(azimuths[block_index + 1]), float(azimuths[block_index])
            )
            if 0.0 < block_delta < 5.0:
                previous_delta = block_delta
        else:
            block_delta = previous_delta

        distances = (raw[:, 0].astype(np.uint16) | (raw[:, 1].astype(np.uint16) << 8))
        ranges = distances.astype(np.float32) * 0.002
        reflectivity = raw[:, 2].astype(np.float32)
        elevations = np.tile(VLP16_VERTICAL_RADIANS, 2)
        firing_azimuths = np.concatenate(
            (
                np.full(16, azimuths[block_index], dtype=np.float32),
                np.full(16, (azimuths[block_index] + block_delta * 0.5) % 360.0, dtype=np.float32),
            )
        )
        azimuth_radians = np.deg2rad(firing_azimuths)
        horizontal_ranges = ranges * np.cos(elevations)

        # Velodyne azimuth zero is forward. Positive raw azimuth rotates clockwise,
        # while the vehicle/ROS Y axis points left, hence the minus sign on Y.
        forward = horizontal_ranges * np.cos(azimuth_radians)
        left = -horizontal_ranges * np.sin(azimuth_radians)
        up = ranges * np.sin(elevations)
        packet_points.append(np.column_stack((forward, left, up, reflectivity)))

    points = np.concatenate(packet_points).astype(np.float32, copy=False)
    return points[points[:, 0] * points[:, 0] + points[:, 1] * points[:, 1] + points[:, 2] * points[:, 2] > 0]


def iter_camera_frames(path: Path) -> Iterator[CameraFrame]:
    assembler = FrameAssembler()
    for record in read_raw_records(path):
        packet = parse_camera_packet(record.payload)
        if packet is None:
            continue
        jpeg = assembler.push(packet)
        if jpeg is None:
            continue
        image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is not None:
            yield CameraFrame(record.received_time_ns, decode_sim_time(packet.timestamp), image)


def load_lidar_packets(path: Path) -> list[LidarPacket]:
    packets: list[LidarPacket] = []
    invalid = 0
    for record in read_raw_records(path):
        points = decode_vlp16_packet(record.payload)
        if points is None:
            invalid += 1
            continue
        packets.append(LidarPacket(record.received_time_ns, points))
    print(f"Decoded LiDAR packets: {len(packets)} (invalid/skipped: {invalid})")
    return packets


def estimate_camera_fps(camera_path: Path) -> float:
    times = [frame.simulation_time_s for frame in iter_camera_frames(camera_path)]
    intervals = [b - a for a, b in zip(times, times[1:]) if 0.001 <= b - a <= 1.0]
    return 1.0 / statistics.median(intervals) if intervals else 10.0


def project_point_cloud(
    lidar_points: np.ndarray,
    image_shape: tuple[int, ...],
    camera_xyz: tuple[float, float, float],
    lidar_xyz: tuple[float, float, float],
    camera_rpy: tuple[float, float, float],
    lidar_rpy: tuple[float, float, float],
    horizontal_fov: float,
    min_range: float,
    max_range: float,
) -> ProjectedPointCloud:
    height, width = image_shape[:2]
    xyz_lidar = lidar_points[:, :3].astype(np.float64, copy=False)
    reflectivity = lidar_points[:, 3].astype(np.float32, copy=False)
    ranges = np.linalg.norm(xyz_lidar, axis=1)
    range_mask = (ranges >= min_range) & (ranges <= max_range)
    xyz_lidar = xyz_lidar[range_mask]
    reflectivity = reflectivity[range_mask]
    ranges = ranges[range_mask]

    lidar_rotation = rotation_matrix_rpy(lidar_rpy)
    camera_rotation = rotation_matrix_rpy(camera_rpy)
    vehicle_points = xyz_lidar @ lidar_rotation.T + np.asarray(lidar_xyz)
    camera_local = (vehicle_points - np.asarray(camera_xyz)) @ camera_rotation

    # Camera local uses forward/left/up. OpenCV optical coordinates are
    # right/down/forward, so optical X=-left, Y=-up, Z=forward.
    depth = camera_local[:, 0]
    optical_x = -camera_local[:, 1]
    optical_y = -camera_local[:, 2]
    forward_mask = depth > 0.1
    depth = depth[forward_mask]
    optical_x = optical_x[forward_mask]
    optical_y = optical_y[forward_mask]
    ranges = ranges[forward_mask]
    xyz_lidar = xyz_lidar[forward_mask]
    vehicle_points = vehicle_points[forward_mask]
    reflectivity = reflectivity[forward_mask]

    fx = width / (2.0 * math.tan(math.radians(horizontal_fov) / 2.0))
    fy = fx
    u = fx * optical_x / depth + width / 2.0
    v = fy * optical_y / depth + height / 2.0
    image_mask = (u >= 0) & (u < width) & (v >= 0) & (v < height)
    return ProjectedPointCloud(
        u=u[image_mask].astype(np.int32),
        v=v[image_mask].astype(np.int32),
        ranges=ranges[image_mask],
        lidar_xyz=xyz_lidar[image_mask],
        vehicle_xyz=vehicle_points[image_mask],
        reflectivity=reflectivity[image_mask],
    )


def project_points(
    lidar_points: np.ndarray,
    image_shape: tuple[int, ...],
    camera_xyz: tuple[float, float, float],
    lidar_xyz: tuple[float, float, float],
    camera_rpy: tuple[float, float, float],
    lidar_rpy: tuple[float, float, float],
    horizontal_fov: float,
    min_range: float,
    max_range: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Compatibility wrapper used by the calibration overlay renderer."""
    projected = project_point_cloud(
        lidar_points,
        image_shape,
        camera_xyz,
        lidar_xyz,
        camera_rpy,
        lidar_rpy,
        horizontal_fov,
        min_range,
        max_range,
    )
    return projected.u, projected.v, projected.ranges


def draw_projected_points(
    image: np.ndarray,
    u: np.ndarray,
    v: np.ndarray,
    ranges: np.ndarray,
    max_range: float,
    radius: int,
) -> None:
    if len(u) == 0:
        return
    normalized = np.clip(ranges / max_range * 255.0, 0, 255).astype(np.uint8)
    colors = cv2.applyColorMap(255 - normalized.reshape(-1, 1), cv2.COLORMAP_TURBO).reshape(-1, 3)
    # Paint far points first so close returns remain visible.
    for index in np.argsort(ranges)[::-1]:
        color = tuple(int(value) for value in colors[index])
        cv2.circle(image, (int(u[index]), int(v[index])), radius, color, -1, cv2.LINE_AA)


def overlay_main() -> int:
    args = parse_overlay_args()
    camera_path = args.session / "camera.mraw"
    lidar_path = args.session / "lidar3d.mraw"
    output_path = args.output or args.session / "lidar_overlay.mp4"
    preview_path = output_path.with_name(f"{output_path.stem}_preview.jpg")
    if not camera_path.is_file() or not lidar_path.is_file():
        print(f"ERROR: camera.mraw and lidar3d.mraw are required in {args.session}")
        return 2
    if not 1.0 <= args.horizontal_fov < 180.0:
        print("ERROR: --horizontal-fov must be between 1 and 180 degrees")
        return 2
    if args.scan_window_ms <= 0 or args.point_stride <= 0 or args.point_radius <= 0:
        print("ERROR: scan window, point stride, and point radius must be positive")
        return 2

    lidar_packets = load_lidar_packets(lidar_path)
    if not lidar_packets:
        print("ERROR: no valid VLP-16 packets were decoded")
        return 1
    lidar_times = [packet.receive_time_ns for packet in lidar_packets]
    fps = estimate_camera_fps(camera_path)
    window_ns = round(args.scan_window_ms * 1_000_000)
    output_path.parent.mkdir(parents=True, exist_ok=True)

    writer: cv2.VideoWriter | None = None
    written = 0
    try:
        for frame in iter_camera_frames(camera_path):
            left_index = bisect.bisect_left(lidar_times, frame.receive_time_ns - window_ns)
            right_index = bisect.bisect_right(lidar_times, frame.receive_time_ns + window_ns)
            selected = lidar_packets[left_index:right_index]
            if selected:
                points = np.concatenate([packet.points for packet in selected])[:: args.point_stride]
                u, v, ranges = project_points(
                    points,
                    frame.image.shape,
                    tuple(args.camera_xyz),
                    tuple(args.lidar_xyz),
                    tuple(args.camera_rpy),
                    tuple(args.lidar_rpy),
                    args.horizontal_fov,
                    args.min_range,
                    args.max_range,
                )
            else:
                u = v = np.empty(0, dtype=np.int32)
                ranges = np.empty(0, dtype=np.float32)

            overlay = frame.image.copy()
            draw_projected_points(overlay, u, v, ranges, args.max_range, args.point_radius)
            cv2.putText(
                overlay,
                f"VLP-16 packets={len(selected)} projected_points={len(u)}",
                (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (255, 255, 255),
                2,
                cv2.LINE_AA,
            )

            if written == 0:
                cv2.imwrite(str(preview_path), overlay)

            if writer is None:
                height, width = overlay.shape[:2]
                writer = cv2.VideoWriter(
                    str(output_path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (width, height)
                )
                if not writer.isOpened():
                    print(f"ERROR: failed to create video: {output_path}")
                    return 1
            writer.write(overlay)
            written += 1

            if args.show:
                cv2.imshow("MORAI Camera + VLP-16 Projection (Q/ESC to stop)", overlay)
                if cv2.waitKey(max(1, round(1000.0 / fps))) & 0xFF in (ord("q"), 27):
                    break
    finally:
        if writer is not None:
            writer.release()
        if args.show:
            cv2.destroyAllWindows()

    print(f"Written overlay frames: {written}")
    print(f"Output FPS: {fps:.3f}")
    print(f"Saved overlay video: {output_path.resolve()}")
    print(f"Saved first-frame preview: {preview_path.resolve()}")
    return 0 if written else 1


CAR_CLASS_IDS = [2]  # COCO car only
REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
AI_ROOT = REPOSITORY_ROOT / "ai"


@dataclass(frozen=True)
class LidarAssociation:
    """Robust LiDAR measurement associated with one camera track."""

    x_rel: float
    y_rel: float
    z_rel: float
    range_m: float
    point_count: int
    range_std_m: float
    confidence: float
    point_indices: np.ndarray


def parse_fusion_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path, help="Folder containing camera.mraw and lidar3d.mraw")
    parser.add_argument("--model", default="yolo11s.pt", help="Ultralytics model path/name")
    parser.add_argument(
        "--tracker",
        default=str(AI_ROOT / "configs" / "botsort_vehicle_reid.yaml"),
    )
    parser.add_argument("--conf", type=float, default=0.35)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--device", help="Examples: cpu, 0, cuda:0")
    parser.add_argument("--output", type=Path, help="Defaults to SESSION/fused_tracks.mp4")
    parser.add_argument("--csv", type=Path, help="Defaults to SESSION/fused_tracks.csv")
    parser.add_argument("--show", action="store_true")
    parser.add_argument("--camera-xyz", type=float, nargs=3, default=(1.76, 0.0, 1.08))
    parser.add_argument("--lidar-xyz", type=float, nargs=3, default=(0.81, 0.0, 1.62))
    parser.add_argument("--camera-rpy", type=float, nargs=3, default=(0.0, 0.0, 0.0))
    parser.add_argument("--lidar-rpy", type=float, nargs=3, default=(0.0, 0.0, 0.0))
    parser.add_argument("--horizontal-fov", type=float, default=90.0)
    parser.add_argument("--scan-window-ms", type=float, default=110.0)
    parser.add_argument("--min-range", type=float, default=1.0)
    parser.add_argument("--max-range", type=float, default=80.0)
    parser.add_argument("--point-stride", type=int, default=2)
    parser.add_argument(
        "--bbox-inset",
        type=float,
        default=0.06,
        help="Fraction removed from every box edge before selecting LiDAR points",
    )
    parser.add_argument("--min-object-height", type=float, default=0.20)
    parser.add_argument("--max-object-height", type=float, default=3.50)
    parser.add_argument("--depth-gap", type=float, default=1.50)
    parser.add_argument("--min-cluster-points", type=int, default=5)
    return parser.parse_args()


def validate_args(args: argparse.Namespace) -> str | None:
    if not 0.0 <= args.conf <= 1.0:
        return "--conf must be between 0 and 1"
    if not 1.0 <= args.horizontal_fov < 180.0:
        return "--horizontal-fov must be between 1 and 180 degrees"
    if args.scan_window_ms <= 0 or args.point_stride <= 0:
        return "--scan-window-ms and --point-stride must be positive"
    if not 0.0 <= args.bbox_inset < 0.45:
        return "--bbox-inset must be in [0, 0.45)"
    if args.depth_gap <= 0 or args.min_cluster_points <= 0:
        return "--depth-gap and --min-cluster-points must be positive"
    if args.min_object_height >= args.max_object_height:
        return "--min-object-height must be smaller than --max-object-height"
    return None


def split_depth_clusters(
    ranges: np.ndarray,
    depth_gap: float,
    min_cluster_points: int,
) -> list[np.ndarray]:
    """Return original indices for sufficiently dense 1D range clusters."""
    if len(ranges) < min_cluster_points:
        return []
    order = np.argsort(ranges)
    sorted_ranges = ranges[order]
    boundaries = np.flatnonzero(np.diff(sorted_ranges) > depth_gap) + 1
    groups = np.split(order, boundaries)
    return [group for group in groups if len(group) >= min_cluster_points]


def associate_bbox_with_lidar(
    projected: ProjectedPointCloud,
    bbox_xyxy: tuple[float, float, float, float],
    bbox_inset: float,
    min_object_height: float,
    max_object_height: float,
    depth_gap: float,
    min_cluster_points: int,
) -> LidarAssociation | None:
    """Associate the nearest dense LiDAR depth cluster inside a 2D box."""
    x1, y1, x2, y2 = bbox_xyxy
    width = max(0.0, x2 - x1)
    height = max(0.0, y2 - y1)
    inset_x = width * bbox_inset
    inset_y = height * bbox_inset
    inside = (
        (projected.u >= x1 + inset_x)
        & (projected.u <= x2 - inset_x)
        & (projected.v >= y1 + inset_y)
        & (projected.v <= y2 - inset_y)
        & (projected.vehicle_xyz[:, 2] >= min_object_height)
        & (projected.vehicle_xyz[:, 2] <= max_object_height)
    )
    candidate_indices = np.flatnonzero(inside)
    if len(candidate_indices) < min_cluster_points:
        return None

    candidate_ranges = projected.ranges[candidate_indices]
    clusters = split_depth_clusters(candidate_ranges, depth_gap, min_cluster_points)
    if not clusters:
        return None

    # The nearest sufficiently dense surface normally belongs to the visible object;
    # background buildings and road furniture form farther clusters in the frustum.
    selected_local = min(clusters, key=lambda group: float(np.median(candidate_ranges[group])))
    selected_indices = candidate_indices[selected_local]
    xyz = projected.vehicle_xyz[selected_indices]
    selected_ranges = np.linalg.norm(xyz, axis=1)
    median_xyz = np.median(xyz, axis=0)
    range_m = float(np.linalg.norm(median_xyz[:2]))
    range_std = float(np.std(selected_ranges))
    point_count = len(selected_indices)
    density_score = min(1.0, point_count / 25.0)
    compactness_score = math.exp(-range_std / 1.5)
    confidence = density_score * compactness_score

    return LidarAssociation(
        x_rel=float(median_xyz[0]),
        y_rel=float(median_xyz[1]),
        z_rel=float(median_xyz[2]),
        range_m=range_m,
        point_count=point_count,
        range_std_m=range_std,
        confidence=confidence,
        point_indices=selected_indices,
    )


def draw_associated_points(
    image: np.ndarray,
    projected: ProjectedPointCloud,
    association: LidarAssociation,
) -> None:
    for index in association.point_indices:
        cv2.circle(
            image,
            (int(projected.u[index]), int(projected.v[index])),
            2,
            (0, 255, 255),
            -1,
            cv2.LINE_AA,
        )


def fusion_main() -> int:
    try:
        from ultralytics import YOLO
    except ImportError as exc:
        print(f"Missing package: {exc.name}")
        print(r"Install with: .\.venv\Scripts\python.exe -m pip install ultralytics")
        return 2

    args = parse_fusion_args()
    validation_error = validate_args(args)
    if validation_error:
        print(f"ERROR: {validation_error}")
        return 2

    camera_path = args.session / "camera.mraw"
    lidar_path = args.session / "lidar3d.mraw"
    output_path = args.output or args.session / "fused_tracks.mp4"
    csv_path = args.csv or args.session / "fused_tracks.csv"
    preview_path = output_path.with_name(f"{output_path.stem}_preview.jpg")
    if not camera_path.is_file() or not lidar_path.is_file():
        print(f"ERROR: camera.mraw and lidar3d.mraw are required in {args.session}")
        return 2

    print(f"Loading YOLO model: {args.model}")
    model = YOLO(args.model)
    lidar_packets: list[LidarPacket] = load_lidar_packets(lidar_path)
    if not lidar_packets:
        print("ERROR: no valid VLP-16 packets were decoded")
        return 1
    lidar_times = [packet.receive_time_ns for packet in lidar_packets]
    window_ns = round(args.scan_window_ms * 1_000_000)
    fps = estimate_camera_fps(camera_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    csv_path.parent.mkdir(parents=True, exist_ok=True)

    writer: cv2.VideoWriter | None = None
    frame_count = 0
    tracked_rows = 0
    matched_rows = 0
    with csv_path.open("w", newline="", encoding="utf-8") as csv_file:
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow(
            [
                "sim_time_s",
                "receive_time_ns",
                "frame_id",
                "track_id",
                "yolo_confidence",
                "x1",
                "y1",
                "x2",
                "y2",
                "matched",
                "x_rel_m",
                "y_rel_m",
                "z_rel_m",
                "range_m",
                "lidar_points",
                "range_std_m",
                "association_confidence",
            ]
        )

        try:
            for frame in iter_camera_frames(camera_path):
                left_index = bisect.bisect_left(lidar_times, frame.receive_time_ns - window_ns)
                right_index = bisect.bisect_right(lidar_times, frame.receive_time_ns + window_ns)
                selected_packets = lidar_packets[left_index:right_index]
                if selected_packets:
                    lidar_points = np.concatenate(
                        [packet.points for packet in selected_packets]
                    )[:: args.point_stride]
                    projected = project_point_cloud(
                        lidar_points,
                        frame.image.shape,
                        tuple(args.camera_xyz),
                        tuple(args.lidar_xyz),
                        tuple(args.camera_rpy),
                        tuple(args.lidar_rpy),
                        args.horizontal_fov,
                        args.min_range,
                        args.max_range,
                    )
                else:
                    projected = ProjectedPointCloud(
                        u=np.empty(0, dtype=np.int32),
                        v=np.empty(0, dtype=np.int32),
                        ranges=np.empty(0, dtype=np.float64),
                        lidar_xyz=np.empty((0, 3), dtype=np.float64),
                        vehicle_xyz=np.empty((0, 3), dtype=np.float64),
                        reflectivity=np.empty(0, dtype=np.float32),
                    )

                track_kwargs: dict[str, object] = {
                    "source": frame.image,
                    "persist": True,
                    "tracker": args.tracker,
                    "conf": args.conf,
                    "imgsz": args.imgsz,
                    "classes": CAR_CLASS_IDS,
                    "verbose": False,
                }
                if args.device:
                    track_kwargs["device"] = args.device
                result = model.track(**track_kwargs)[0]
                annotated = frame.image.copy()
                frame_count += 1
                frame_matched = 0

                if result.boxes is not None and result.boxes.is_track:
                    boxes = result.boxes.xyxy.cpu().numpy()
                    track_ids = result.boxes.id.int().cpu().tolist()
                    confidences = result.boxes.conf.cpu().tolist()
                    for box, track_id, yolo_confidence in zip(boxes, track_ids, confidences):
                        bbox = tuple(float(value) for value in box)
                        association = associate_bbox_with_lidar(
                            projected,
                            bbox,
                            args.bbox_inset,
                            args.min_object_height,
                            args.max_object_height,
                            args.depth_gap,
                            args.min_cluster_points,
                        )
                        tracked_rows += 1
                        x1, y1, x2, y2 = bbox
                        color = (0, 200, 0) if association else (0, 0, 255)
                        cv2.rectangle(
                            annotated,
                            (round(x1), round(y1)),
                            (round(x2), round(y2)),
                            color,
                            2,
                        )

                        if association:
                            matched_rows += 1
                            frame_matched += 1
                            draw_associated_points(annotated, projected, association)
                            label = (
                                f"ID {track_id} | {association.range_m:.1f}m "
                                f"x={association.x_rel:.1f} y={association.y_rel:.1f}"
                            )
                            values: list[object] = [
                                1,
                                f"{association.x_rel:.3f}",
                                f"{association.y_rel:.3f}",
                                f"{association.z_rel:.3f}",
                                f"{association.range_m:.3f}",
                                association.point_count,
                                f"{association.range_std_m:.3f}",
                                f"{association.confidence:.4f}",
                            ]
                        else:
                            label = f"ID {track_id} | LiDAR unmatched"
                            values = [0, "", "", "", "", 0, "", ""]

                        text_y = max(22, round(y1) - 8)
                        cv2.putText(
                            annotated,
                            label,
                            (round(x1), text_y),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.52,
                            color,
                            2,
                            cv2.LINE_AA,
                        )
                        csv_writer.writerow(
                            [
                                f"{frame.simulation_time_s:.9f}",
                                frame.receive_time_ns,
                                frame_count,
                                track_id,
                                f"{yolo_confidence:.6f}",
                                f"{x1:.3f}",
                                f"{y1:.3f}",
                                f"{x2:.3f}",
                                f"{y2:.3f}",
                                *values,
                            ]
                        )

                cv2.putText(
                    annotated,
                    f"frame={frame_count} matched={frame_matched} lidar_packets={len(selected_packets)}",
                    (10, 28),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.60,
                    (255, 255, 255),
                    2,
                    cv2.LINE_AA,
                )
                if frame_count == 1:
                    cv2.imwrite(str(preview_path), annotated)

                if writer is None:
                    height, width = annotated.shape[:2]
                    writer = cv2.VideoWriter(
                        str(output_path),
                        cv2.VideoWriter_fourcc(*"mp4v"),
                        fps,
                        (width, height),
                    )
                    if not writer.isOpened():
                        print(f"ERROR: failed to create video: {output_path}")
                        return 1
                writer.write(annotated)

                if args.show:
                    cv2.imshow("MORAI YOLO Track + VLP-16 Fusion (Q/ESC to stop)", annotated)
                    if cv2.waitKey(max(1, round(1000.0 / fps))) & 0xFF in (ord("q"), 27):
                        break
        finally:
            if writer is not None:
                writer.release()
            if args.show:
                cv2.destroyAllWindows()

    match_rate = matched_rows / tracked_rows if tracked_rows else 0.0
    print(f"Frames: {frame_count}")
    print(f"Tracked rows: {tracked_rows}")
    print(f"LiDAR matched rows: {matched_rows} ({match_rate:.1%})")
    print(f"Saved video: {output_path.resolve()}")
    print(f"Saved CSV: {csv_path.resolve()}")
    print(f"Saved preview: {preview_path.resolve()}")
    return 0 if frame_count else 1


def parse_video_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path, help="Recorded camera.mraw file")
    parser.add_argument(
        "--output",
        type=Path,
        help="Output MP4 path; defaults to the input path with an .mp4 suffix",
    )
    parser.add_argument(
        "--fps",
        type=float,
        default=0.0,
        help="Output FPS; 0 estimates it from MORAI timestamps",
    )
    parser.add_argument(
        "--show",
        action="store_true",
        help="Show the restored frames while writing the MP4",
    )
    parser.add_argument(
        "--playback-speed",
        type=float,
        default=1.0,
        help="Preview speed multiplier used with --show",
    )
    return parser.parse_args()


def collect_frame_times(path: Path) -> list[float]:
    assembler = FrameAssembler()
    frame_times: list[float] = []
    for record in read_raw_records(path):
        packet = parse_camera_packet(record.payload)
        if packet is None:
            continue
        if assembler.push(packet) is not None:
            frame_times.append(decode_sim_time(packet.timestamp))
    return frame_times


def estimate_fps(frame_times: list[float]) -> float:
    intervals = [
        current - previous
        for previous, current in zip(frame_times, frame_times[1:])
        if 0.001 <= current - previous <= 1.0
    ]
    if not intervals:
        return 10.0
    return max(1.0, min(60.0, 1.0 / statistics.median(intervals)))


def video_main() -> int:
    args = parse_video_args()
    if not args.input.is_file():
        print(f"ERROR: input file does not exist: {args.input}")
        return 2
    if args.fps < 0:
        print("ERROR: --fps must be zero or positive")
        return 2
    if args.playback_speed <= 0:
        print("ERROR: --playback-speed must be positive")
        return 2

    output = args.output or args.input.with_suffix(".mp4")
    output.parent.mkdir(parents=True, exist_ok=True)

    frame_times = collect_frame_times(args.input)
    fps = args.fps or estimate_fps(frame_times)
    if not frame_times:
        print("ERROR: no complete MORAI JPEG frames were found")
        return 1

    assembler = FrameAssembler()
    writer: cv2.VideoWriter | None = None
    written = 0
    decode_failures = 0
    preview_delay_ms = max(1, round(1000.0 / (fps * args.playback_speed)))

    try:
        for record in read_raw_records(args.input):
            packet = parse_camera_packet(record.payload)
            if packet is None:
                continue
            jpeg = assembler.push(packet)
            if jpeg is None:
                continue

            frame = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
            if frame is None:
                decode_failures += 1
                continue

            if writer is None:
                height, width = frame.shape[:2]
                writer = cv2.VideoWriter(
                    str(output),
                    cv2.VideoWriter_fourcc(*"mp4v"),
                    fps,
                    (width, height),
                )
                if not writer.isOpened():
                    print(f"ERROR: failed to create MP4: {output}")
                    return 1

            writer.write(frame)
            written += 1

            if args.show:
                preview = frame.copy()
                cv2.putText(
                    preview,
                    f"frame={written}  fps={fps:.2f}",
                    (15, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.75,
                    (0, 255, 0),
                    2,
                    cv2.LINE_AA,
                )
                cv2.imshow("Recorded MORAI Camera (Q/ESC to stop preview)", preview)
                key = cv2.waitKey(preview_delay_ms) & 0xFF
                if key in (ord("q"), 27):
                    break
    finally:
        if writer is not None:
            writer.release()
        if args.show:
            cv2.destroyAllWindows()

    if written == 0:
        print("ERROR: all complete frames failed JPEG decoding")
        return 1

    print(f"Input complete frames: {len(frame_times)}")
    print(f"Written frames: {written}")
    print(f"JPEG decode failures: {decode_failures}")
    print(f"Output FPS: {fps:.3f}")
    print(f"Saved video: {output.resolve()}")
    return 0

def cli(argv: list[str] | None = None) -> int:
    """Dispatch camera-LiDAR overlay, fusion, and raw-video commands."""
    import sys

    arguments = list(sys.argv[1:] if argv is None else argv)
    handlers = {
        "overlay": overlay_main,
        "fuse": fusion_main,
        "video": video_main,
    }
    if not arguments or arguments[0] not in handlers:
        print("Usage: morai_fusion_tool.py {overlay|fuse|video} [options]")
        return 2

    command = arguments.pop(0)
    original_argv = sys.argv
    sys.argv = [f"{Path(__file__).name} {command}", *arguments]
    try:
        return handlers[command]()
    finally:
        sys.argv = original_argv


if __name__ == "__main__":
    raise SystemExit(cli())
