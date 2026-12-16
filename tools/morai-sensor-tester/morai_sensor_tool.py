"""Inspect MORAI UDP connectivity and record or inspect raw sensor streams.

Commands:
    probe: Check whether camera UDP packets reach this computer.
    record: Record multiple sensor streams without altering the raw datagrams.
    inspect: Decode a concise preview from a recorded ``.mraw`` stream.

The default run listens to Camera, GPS, and 3D LiDAR UDP ports. IMU and 2D
LiDAR are opt-in. MORAI 26.R1 Radar is ROS2-only, so the optional Radar path
starts ``ros2 bag record`` beside the UDP recorders.

Each ``.mraw`` file preserves every UDP datagram together with its receive
timestamp and sender address. Press Ctrl+C to stop an unlimited recording.
"""

from __future__ import annotations

import argparse
import ipaddress
import json
import os
import shutil
import signal
import socket
import struct
import subprocess
import threading
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, BinaryIO, Iterator


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
AI_ROOT = REPOSITORY_ROOT / "ai"


MAGIC = b"MORAW01\n"
RECORD_HEADER = struct.Struct("<QI4sH")
DEFAULT_RECEIVE_BUFFER_BYTES = 16 * 1024 * 1024


@dataclass(frozen=True)
class RawRecord:
    """One UDP datagram restored from an mraw file."""

    received_time_ns: int
    sender: tuple[str, int]
    payload: bytes


class RawPacketWriter:
    """Write UDP datagrams to a packet-boundary-preserving binary file."""

    def __init__(self, path: Path) -> None:
        self.path = path
        self._file: BinaryIO | None = None

    def __enter__(self) -> "RawPacketWriter":
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._file = self.path.open("wb")
        self._file.write(MAGIC)
        return self

    def write(
        self,
        received_time_ns: int,
        sender: tuple[str, int],
        payload: bytes,
    ) -> None:
        if self._file is None:
            raise RuntimeError("RawPacketWriter must be used as a context manager")
        sender_ip = ipaddress.IPv4Address(sender[0]).packed
        self._file.write(
            RECORD_HEADER.pack(received_time_ns, len(payload), sender_ip, sender[1])
        )
        self._file.write(payload)

    def __exit__(self, exc_type: object, exc: object, traceback: object) -> None:
        if self._file is not None:
            self._file.close()
            self._file = None


def read_raw_records(path: Path) -> Iterator[RawRecord]:
    """Yield every preserved UDP datagram from an mraw file."""
    with path.open("rb") as raw_file:
        if raw_file.read(len(MAGIC)) != MAGIC:
            raise ValueError(f"Invalid mraw magic in {path}")

        while True:
            encoded_header = raw_file.read(RECORD_HEADER.size)
            if not encoded_header:
                return
            if len(encoded_header) != RECORD_HEADER.size:
                raise ValueError(f"Truncated record header in {path}")

            received_time_ns, size, packed_ip, sender_port = RECORD_HEADER.unpack(
                encoded_header
            )
            payload = raw_file.read(size)
            if len(payload) != size:
                raise ValueError(f"Truncated payload in {path}")
            yield RawRecord(
                received_time_ns=received_time_ns,
                sender=(str(ipaddress.IPv4Address(packed_ip)), sender_port),
                payload=payload,
            )


@dataclass(frozen=True)
class SensorSpec:
    """UDP input configuration for one MORAI sensor."""

    name: str
    port: int


def default_udp_sensors() -> list[SensorSpec]:
    """Return sensors enabled for the current inspection run."""
    return [
        SensorSpec("camera", 9092),
        SensorSpec("gps", 9094),
        SensorSpec("lidar3d", 2368),
    ]


def describe_packet(sensor_name: str, packet: bytes) -> dict[str, object]:
    """Return a JSON-safe preview without altering the raw packet."""
    description: dict[str, object] = {
        "packet_size": len(packet),
        "header_hex": packet[:32].hex(" "),
    }

    if sensor_name == "camera" and len(packet) >= 21 and packet.startswith(b"MOR"):
        seconds, nanoseconds = struct.unpack_from("<II", packet, 3)
        chunk_index, payload_size = struct.unpack_from("<II", packet, 11)
        description.update(
            {
                "protocol": "MORAI camera JPEG chunk",
                "sim_time_s": seconds + nanoseconds / 1_000_000_000,
                "chunk_index": chunk_index,
                "payload_size": payload_size,
                "last_chunk": packet[-2:] == b"EI",
                "tail": packet[-2:].decode("ascii", errors="replace"),
            }
        )
        return description

    if sensor_name == "gps":
        text = packet.decode("ascii", errors="replace").strip("\x00\r\n")
        description.update(
            {
                "protocol": "NMEA0183" if "$GP" in text else "unknown GPS payload",
                "text": text[:500],
            }
        )
        return description

    if sensor_name == "lidar2d" and packet.startswith(b"#2DLidar$"):
        payload_size = struct.unpack_from("<I", packet, 9)[0] if len(packet) >= 13 else None
        description.update(
            {
                "protocol": "MORAI 2D LiDAR",
                "declared_payload_size": payload_size,
            }
        )
        return description

    if sensor_name == "imu" and packet.startswith(b"#IMUData$"):
        payload_size = struct.unpack_from("<I", packet, 9)[0] if len(packet) >= 13 else None
        description.update(
            {
                "protocol": "MORAI IMU",
                "declared_payload_size": payload_size,
            }
        )
        return description

    if sensor_name == "lidar3d":
        description.update(
            {
                "protocol": "model-specific 3D LiDAR UDP",
                "note": "Decode with the driver matching the MORAI LiDAR model",
            }
        )
        return description

    description["protocol"] = "unknown UDP payload"
    return description


@dataclass
class SensorStats:
    """Thread-safe counters and the first packet preview for one sensor."""

    name: str
    port: int
    packets: int = 0
    bytes: int = 0
    first_time_ns: int | None = None
    last_time_ns: int | None = None
    sender: tuple[str, int] | None = None
    sample: dict[str, object] | None = None
    error: str | None = None
    _lock: threading.Lock = field(default_factory=threading.Lock, repr=False)

    def observe(self, payload: bytes, sender: tuple[str, int], received_time_ns: int) -> None:
        with self._lock:
            self.packets += 1
            self.bytes += len(payload)
            self.last_time_ns = received_time_ns
            self.sender = sender
            if self.first_time_ns is None:
                self.first_time_ns = received_time_ns
                self.sample = describe_packet(self.name, payload)

    def set_error(self, message: str) -> None:
        with self._lock:
            self.error = message

    def snapshot(self, elapsed_s: float) -> dict[str, object]:
        with self._lock:
            packets = self.packets
            byte_count = self.bytes
            return {
                "name": self.name,
                "port": self.port,
                "packets": packets,
                "bytes": byte_count,
                "packets_per_second": packets / max(elapsed_s, 1e-9),
                "megabytes_per_second": byte_count / max(elapsed_s, 1e-9) / 1_000_000,
                "first_time_ns": self.first_time_ns,
                "last_time_ns": self.last_time_ns,
                "sender": list(self.sender) if self.sender else None,
                "sample": self.sample,
                "error": self.error,
            }


def receive_sensor(
    spec: SensorSpec,
    host: str,
    output_path: Path,
    stop_event: threading.Event,
    stats: SensorStats,
    receive_buffer_bytes: int,
) -> None:
    """Receive one sensor on its own socket and write its unmodified datagrams."""
    try:
        with RawPacketWriter(output_path) as writer:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp_socket:
                # Windows otherwise allows another process to bind the same UDP
                # destination and may silently deliver every datagram to it.
                if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
                    udp_socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
                udp_socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, receive_buffer_bytes)
                udp_socket.bind((host, spec.port))
                udp_socket.settimeout(0.25)

                while not stop_event.is_set():
                    try:
                        payload, sender = udp_socket.recvfrom(65_535)
                    except socket.timeout:
                        continue
                    received_time_ns = time.time_ns()
                    writer.write(received_time_ns, sender, payload)
                    stats.observe(payload, sender, received_time_ns)
    except OSError as exc:
        stats.set_error(f"{type(exc).__name__}: {exc}")


def start_radar_bag(session_dir: Path, topic: str) -> subprocess.Popen[bytes]:
    """Start a ROS2 bag for MORAI Radar, which has no UDP output in 26.R1."""
    ros2 = shutil.which("ros2")
    if ros2 is None:
        raise RuntimeError("ros2 executable was not found; Radar recording cannot start")

    command = [ros2, "bag", "record", "-o", str(session_dir / "radar_rosbag"), topic]
    creationflags = 0
    if os.name == "nt":
        creationflags = subprocess.CREATE_NEW_PROCESS_GROUP | subprocess.CREATE_NO_WINDOW
    return subprocess.Popen(command, creationflags=creationflags)


def stop_radar_bag(process: subprocess.Popen[bytes]) -> None:
    """Ask ros2 bag to finalize its storage before forcefully terminating it."""
    if process.poll() is not None:
        return
    try:
        if os.name == "nt":
            process.send_signal(signal.CTRL_BREAK_EVENT)
        else:
            process.send_signal(signal.SIGINT)
        process.wait(timeout=10)
    except (subprocess.TimeoutExpired, OSError):
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()


def build_sensor_specs(args: argparse.Namespace) -> list[SensorSpec]:
    sensors = [
        SensorSpec("camera", args.camera_port),
        SensorSpec("gps", args.gps_port),
        SensorSpec("lidar3d", args.lidar3d_port),
    ]
    if args.enable_lidar2d:
        sensors.append(SensorSpec("lidar2d", args.lidar2d_port))
    if args.enable_imu:
        sensors.append(SensorSpec("imu", args.imu_port))

    ports = [sensor.port for sensor in sensors]
    if len(ports) != len(set(ports)):
        raise ValueError("Every enabled UDP sensor must use a unique destination port")
    return sensors


def parse_record_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0", help="Local UDP bind address")
    parser.add_argument("--camera-port", type=int, default=9092)
    parser.add_argument("--gps-port", type=int, default=9094)
    parser.add_argument("--lidar2d-port", type=int, default=9093)
    parser.add_argument("--lidar3d-port", type=int, default=2368)
    parser.add_argument("--imu-port", type=int, default=9195)
    parser.add_argument(
        "--enable-lidar2d",
        action="store_true",
        help="Also record 2D LiDAR UDP; disabled by default",
    )
    parser.add_argument(
        "--enable-imu",
        action="store_true",
        help="Also record IMU UDP; disabled for the current inspection",
    )
    parser.add_argument(
        "--enable-radar",
        action="store_true",
        help="Also start ROS2 bag recording for Radar; disabled by default",
    )
    parser.add_argument("--radar-topic", default="/radar/scan")
    parser.add_argument(
        "--duration",
        type=float,
        default=15.0,
        help="Recording seconds; 0 records until Ctrl+C",
    )
    parser.add_argument(
        "--output-root",
        type=Path,
        default=AI_ROOT / "datasets" / "raw",
        help="Parent directory for timestamped recording sessions",
    )
    parser.add_argument(
        "--session-name",
        help="Optional output folder name instead of the current date and time",
    )
    parser.add_argument(
        "--receive-buffer-mb",
        type=int,
        default=16,
        help="Requested UDP receive buffer per sensor",
    )
    return parser.parse_args()


def write_json(path: Path, value: object) -> None:
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False), encoding="utf-8")


def print_status(stats_by_name: dict[str, SensorStats], elapsed_s: float) -> None:
    print(f"\n[{elapsed_s:6.1f}s] simultaneous raw receive status")
    print("sensor     port    packets      pps      MB/s  state")
    for stats in stats_by_name.values():
        snapshot = stats.snapshot(elapsed_s)
        state = snapshot["error"] or ("RECEIVING" if snapshot["packets"] else "WAITING")
        print(
            f"{stats.name:<10} {stats.port:>5} "
            f"{snapshot['packets']:>10} "
            f"{snapshot['packets_per_second']:>8.1f} "
            f"{snapshot['megabytes_per_second']:>9.3f}  {state}"
        )


def record_main() -> int:
    args = parse_record_args()
    if args.duration < 0:
        print("ERROR: --duration must be zero or positive")
        return 2
    if args.receive_buffer_mb <= 0:
        print("ERROR: --receive-buffer-mb must be positive")
        return 2

    try:
        sensors = build_sensor_specs(args)
    except ValueError as exc:
        print(f"ERROR: {exc}")
        return 2

    session_name = args.session_name or datetime.now().strftime("%Y%m%d_%H%M%S")
    session_dir = args.output_root / session_name
    try:
        session_dir.mkdir(parents=True, exist_ok=False)
    except FileExistsError:
        print(f"ERROR: output session already exists: {session_dir}")
        return 2

    receive_buffer_bytes = args.receive_buffer_mb * 1024 * 1024
    stop_event = threading.Event()
    stats_by_name = {sensor.name: SensorStats(sensor.name, sensor.port) for sensor in sensors}
    threads: list[threading.Thread] = []
    radar_process: subprocess.Popen[bytes] | None = None
    started_wall_ns = time.time_ns()
    started_monotonic = time.monotonic()

    metadata = {
        "format": "MORAI multi-sensor raw recording v1",
        "started_time_ns": started_wall_ns,
        "host": args.host,
        "udp_sensors": [{"name": sensor.name, "port": sensor.port} for sensor in sensors],
        "imu_enabled": args.enable_imu,
        "radar_enabled": args.enable_radar,
        "radar_transport": "ROS2 bag" if args.enable_radar else "disabled",
        "radar_topic": args.radar_topic,
        "receive_buffer_bytes_requested": receive_buffer_bytes,
        "record_layout": {
            "magic": MAGIC.decode("ascii").rstrip(),
            "record_header_little_endian": "uint64 receive_time_ns, uint32 payload_size, 4-byte IPv4, uint16 sender_port",
            "payload": "unaltered UDP datagram bytes",
        },
    }
    write_json(session_dir / "metadata.json", metadata)

    for sensor in sensors:
        thread = threading.Thread(
            target=receive_sensor,
            name=f"morai-{sensor.name}-receiver",
            args=(
                sensor,
                args.host,
                session_dir / f"{sensor.name}.mraw",
                stop_event,
                stats_by_name[sensor.name],
                receive_buffer_bytes,
            ),
        )
        thread.start()
        threads.append(thread)

    if args.enable_radar:
        try:
            radar_process = start_radar_bag(session_dir, args.radar_topic)
        except RuntimeError as exc:
            print(f"RADAR ERROR: {exc}")

    sensor_text = ", ".join(f"{sensor.name}:{sensor.port}" for sensor in sensors)
    print(f"Session: {session_dir}")
    print(f"Listening simultaneously on {sensor_text}")
    print("IMU: enabled" if args.enable_imu else "IMU: disabled for this run")
    print("Radar: ROS2 bag enabled" if radar_process else "Radar: disabled for this run")
    print("Press Ctrl+C to stop.")

    next_status_time = started_monotonic + 1.0
    try:
        while True:
            now = time.monotonic()
            elapsed_s = now - started_monotonic
            if args.duration > 0 and elapsed_s >= args.duration:
                break
            if now >= next_status_time:
                print_status(stats_by_name, elapsed_s)
                next_status_time = now + 1.0
            time.sleep(0.05)
    except KeyboardInterrupt:
        print("\nStopping on Ctrl+C...")
    finally:
        stop_event.set()
        for thread in threads:
            thread.join(timeout=2.0)
        if radar_process is not None:
            stop_radar_bag(radar_process)

    elapsed_s = max(time.monotonic() - started_monotonic, 1e-9)
    snapshots = {
        name: stats.snapshot(elapsed_s) for name, stats in stats_by_name.items()
    }
    summary = {
        "session_dir": str(session_dir),
        "elapsed_seconds": elapsed_s,
        "finished_time_ns": time.time_ns(),
        "sensors": snapshots,
        "radar_rosbag_started": radar_process is not None,
    }
    write_json(session_dir / "summary.json", summary)
    print_status(stats_by_name, elapsed_s)

    print("\nFirst raw packet descriptions:")
    for name, snapshot in snapshots.items():
        print(f"\n{name}:")
        print(json.dumps(snapshot["sample"], indent=2, ensure_ascii=False))
    print(f"\nSaved raw session: {session_dir}")
    print(f"Inspection summary: {session_dir / 'summary.json'}")

    total_packets = sum(int(snapshot["packets"]) for snapshot in snapshots.values())
    return 0 if total_packets > 0 else 1


def decode_imu(payload: bytes) -> dict[str, Any]:
    if len(payload) < 115 or not payload.startswith(b"#IMUData$"):
        return {"error": "not a complete MORAI 26.R1 IMU packet"}

    size = struct.unpack_from("<I", payload, 9)[0]
    seconds, nanoseconds = struct.unpack_from("<II", payload, 25)
    values = struct.unpack_from("<10d", payload, 33)
    return {
        "protocol": "MORAI IMU",
        "declared_data_size": size,
        "sensor_time": {"seconds": seconds, "nanoseconds": nanoseconds},
        "orientation_quaternion": {
            "w": values[0],
            "x": values[1],
            "y": values[2],
            "z": values[3],
        },
        "angular_velocity_rad_s": {
            "x_roll": values[4],
            "y_pitch": values[5],
            "z_yaw": values[6],
        },
        "linear_acceleration_m_s2": {
            "x": values[7],
            "y": values[8],
            "z": values[9],
        },
    }


def decode_lidar2d(payload: bytes) -> dict[str, Any]:
    if len(payload) < 27 or not payload.startswith(b"#2DLidar$"):
        return {"error": "not a complete MORAI 2D LiDAR packet"}

    size = struct.unpack_from("<I", payload, 9)[0]
    tx, ty, heading = struct.unpack_from("<3f", payload, 13)
    raw_scan = payload[25:-2]
    return {
        "protocol": "MORAI 2D LiDAR",
        "declared_payload_size": size,
        "sensor_pose": {"tx": tx, "ty": ty, "heading": heading},
        "scan_bytes": len(raw_scan),
        "scan_layout": "360 samples x 3 raw bytes",
        "first_12_raw_samples_hex": [
            raw_scan[index : index + 3].hex(" ")
            for index in range(0, min(len(raw_scan), 36), 3)
        ],
    }


def decode_camera(payload: bytes) -> dict[str, Any]:
    if len(payload) < 21 or not payload.startswith(b"MOR"):
        return {"error": "not a MORAI camera packet"}

    seconds, nanoseconds = struct.unpack_from("<II", payload, 3)
    chunk_index, payload_size = struct.unpack_from("<II", payload, 11)
    return {
        "protocol": "MORAI camera JPEG chunk",
        "sensor_time": {"seconds": seconds, "nanoseconds": nanoseconds},
        "chunk_index": chunk_index,
        "jpeg_chunk_size": payload_size,
        "last_chunk": payload[-2:] == b"EI",
        "jpeg_signature": payload[19:23].hex(" "),
    }


def decode_record(sensor: str, record: RawRecord, hex_bytes: int) -> dict[str, Any]:
    payload = record.payload
    result: dict[str, Any] = {
        "received_at": datetime.fromtimestamp(
            record.received_time_ns / 1_000_000_000
        ).astimezone().isoformat(timespec="milliseconds"),
        "sender": f"{record.sender[0]}:{record.sender[1]}",
        "packet_size": len(payload),
    }

    if sensor == "gps":
        result["protocol"] = "NMEA0183"
        result["text"] = payload.decode("ascii", errors="replace").strip("\x00\r\n")
    elif sensor == "imu":
        result.update(decode_imu(payload))
    elif sensor == "lidar2d":
        result.update(decode_lidar2d(payload))
    elif sensor == "camera":
        result.update(decode_camera(payload))
    elif sensor == "lidar3d":
        result.update(
            {
                "protocol": "model-specific Velodyne UDP",
                "note": "Use the decoder matching the MORAI 3D LiDAR model",
            }
        )
    else:
        result["protocol"] = "unknown"

    result["payload_head_hex"] = payload[:hex_bytes].hex(" ")
    return result


def parse_inspect_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", type=Path, help="Path to one .mraw file")
    parser.add_argument("--limit", type=int, default=5, help="Records to print")
    parser.add_argument(
        "--sensor",
        choices=("camera", "gps", "imu", "lidar2d", "lidar3d"),
        help="Override sensor type inferred from the file name",
    )
    parser.add_argument("--hex-bytes", type=int, default=32)
    return parser.parse_args()


def inspect_main() -> int:
    args = parse_inspect_args()
    if args.limit <= 0 or args.hex_bytes < 0:
        raise SystemExit("--limit must be positive and --hex-bytes cannot be negative")
    if not args.path.is_file():
        raise SystemExit(f"file not found: {args.path}")

    sensor = args.sensor or args.path.stem.lower()
    print(f"file: {args.path}")
    print(f"sensor: {sensor}")

    count = 0
    for count, record in enumerate(read_raw_records(args.path), start=1):
        print(f"\nrecord #{count}")
        print(
            json.dumps(
                decode_record(sensor, record, args.hex_bytes),
                indent=2,
                ensure_ascii=False,
            )
        )
        if count >= args.limit:
            break

    if count == 0:
        print("no UDP records in this file")
        return 1
    return 0


def parse_probe_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0", help="Local bind address")
    parser.add_argument("--port", type=int, default=9090, help="MORAI destination port")
    parser.add_argument("--timeout", type=float, default=10.0, help="Seconds to wait")
    return parser.parse_args()


def probe_main() -> int:
    args = parse_probe_args()
    packet_count = 0
    byte_count = 0
    mor_count = 0
    deadline = time.monotonic() + args.timeout

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((args.host, args.port))
        sock.settimeout(0.5)
        print(f"Listening on UDP {args.host}:{args.port} for {args.timeout:g}s...")

        while time.monotonic() < deadline:
            try:
                data, sender = sock.recvfrom(65535)
            except socket.timeout:
                continue

            packet_count += 1
            byte_count += len(data)
            if data.startswith(b"MOR"):
                mor_count += 1

            if packet_count == 1:
                print(
                    f"First packet: sender={sender[0]}:{sender[1]}, "
                    f"size={len(data)}, header={data[:3]!r}"
                )

    if packet_count == 0:
        print("FAIL: no UDP packets received.")
        return 1

    print(
        f"OK: packets={packet_count}, bytes={byte_count}, "
        f"camera_header_MOR={mor_count}"
    )
    if mor_count == 0:
        print("WARNING: UDP arrived, but no MORAI camera 'MOR' header was found.")
        return 2
    return 0

def cli(argv: list[str] | None = None) -> int:
    """Dispatch sensor probe, recording, and inspection commands."""
    import sys

    arguments = list(sys.argv[1:] if argv is None else argv)
    handlers = {
        "probe": probe_main,
        "record": record_main,
        "inspect": inspect_main,
    }
    if not arguments or arguments[0] not in handlers:
        print("Usage: morai_sensor_tool.py {probe|record|inspect} [options]")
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
