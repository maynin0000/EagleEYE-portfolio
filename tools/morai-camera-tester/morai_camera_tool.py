"""Track vehicles or collect curated images from a MORAI UDP camera stream.

Commands:
    yolo: Run YOLO vehicle detection and BoT-SORT tracking.
    capture: Collect curated day/night images with detection metadata.

MORAI camera UDP packet layout (24.R2):
    MOR(3) + timestamp(8) + index(4) + size(4) + JPEG data + tail(2)

Press Q or ESC in the video window to exit.
"""

from __future__ import annotations

import argparse
import csv
import ctypes
import json
import os
import re
import socket
import struct
import sys
import time
from collections import defaultdict, deque
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path


REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
AI_ROOT = REPOSITORY_ROOT / "ai"
AI_SRC = AI_ROOT / "src"
if str(AI_SRC) not in sys.path:
    sys.path.insert(0, str(AI_SRC))

from eagleeye_ai.detection import TrackerConfig, UltralyticsVehicleTracker


HEADER_SIZE = 19
TAIL_SIZE = 2
CAR_CLASS_IDS = [2]  # COCO: car only


@dataclass(frozen=True)
class CameraPacket:
    timestamp: bytes
    index: int
    payload: bytes
    is_last: bool


def decode_sim_time(timestamp: bytes) -> float:
    """Convert MORAI's uint32 seconds + uint32 nanoseconds to seconds."""
    if len(timestamp) != 8:
        raise ValueError("MORAI camera timestamp must be exactly 8 bytes")
    seconds, nanoseconds = struct.unpack("<II", timestamp)
    return seconds + nanoseconds / 1_000_000_000


def parse_camera_packet(data: bytes) -> CameraPacket | None:
    """Parse one MORAI camera datagram, ignoring non-camera/invalid packets."""
    if len(data) < HEADER_SIZE + TAIL_SIZE or data[:3] != b"MOR":
        return None

    index = struct.unpack_from("<i", data, 11)[0]
    payload_size = struct.unpack_from("<i", data, 15)[0]
    available_size = len(data) - HEADER_SIZE - TAIL_SIZE
    if index < 0 or payload_size < 0 or payload_size > available_size:
        return None

    tail = data[-TAIL_SIZE:]
    if tail not in (b"AI", b"EI"):
        return None

    return CameraPacket(
        timestamp=data[3:11],
        index=index,
        payload=data[HEADER_SIZE : HEADER_SIZE + payload_size],
        is_last=tail == b"EI",
    )


class FrameAssembler:
    """Reassemble indexed UDP chunks belonging to the same camera frame."""

    def __init__(self) -> None:
        self.timestamp: bytes | None = None
        self.parts: dict[int, bytes] = {}

    def push(self, packet: CameraPacket) -> bytes | None:
        if packet.timestamp != self.timestamp:
            self.timestamp = packet.timestamp
            self.parts = {}

        self.parts[packet.index] = packet.payload
        if not packet.is_last:
            return None

        expected_indices = list(range(packet.index + 1))
        if any(index not in self.parts for index in expected_indices):
            self.parts = {}
            return None

        jpeg = b"".join(self.parts[index] for index in expected_indices)
        self.parts = {}
        return jpeg


def parse_yolo_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="0.0.0.0", help="Local bind address")
    parser.add_argument("--port", type=int, default=9090, help="MORAI destination port")
    parser.add_argument("--model", default="yolo11s.pt", help="Ultralytics model path/name")
    parser.add_argument(
        "--tracker",
        default=str(AI_ROOT / "configs" / "botsort_vehicle_reid.yaml"),
        help="Ultralytics tracker config",
    )
    parser.add_argument("--conf", type=float, default=0.35, help="Confidence threshold")
    parser.add_argument("--imgsz", type=int, default=640, help="YOLO inference size")
    parser.add_argument("--device", default=None, help="Examples: cpu, 0, cuda:0")
    parser.add_argument(
        "--max-frames", type=int, default=0, help="Stop after N frames; 0 runs continuously"
    )
    parser.add_argument("--no-display", action="store_true", help="Do not open an OpenCV window")
    parser.add_argument("--save-first", type=Path, help="Save the first annotated frame")
    parser.add_argument(
        "--csv",
        type=Path,
        default=AI_ROOT / "runs" / "morai_tracks.csv",
        help="Per-frame tracking CSV output",
    )
    parser.add_argument("--trail-length", type=int, default=30, help="Center points kept per track")
    return parser.parse_args()


def yolo_main() -> int:
    try:
        import cv2
        import numpy as np
    except ImportError as exc:
        print(f"Missing package: {exc.name}")
        print(r"Install with: .\.venv\Scripts\python.exe -m pip install ultralytics")
        return 2

    args = parse_yolo_args()
    print(f"Loading YOLO model: {args.model}")
    try:
        tracker = UltralyticsVehicleTracker.load(
            TrackerConfig(
                model=args.model,
                tracker=args.tracker,
                confidence=args.conf,
                image_size=args.imgsz,
                device=args.device,
                class_ids=tuple(CAR_CLASS_IDS),
            )
        )
    except RuntimeError as exc:
        print(exc)
        print(r"Install with: .\.venv\Scripts\python.exe -m pip install ultralytics")
        return 2
    args.csv.parent.mkdir(parents=True, exist_ok=True)
    print(f"Listening for MORAI camera on UDP {args.host}:{args.port}")
    print(f"Tracker: {args.tracker}")
    print(f"Tracking CSV: {args.csv}")
    print("Press Q or ESC in the video window to exit.")

    assembler = FrameAssembler()
    frame_count = 0
    decode_failures = 0
    started_at = time.perf_counter()
    track_history = defaultdict(lambda: deque(maxlen=max(args.trail_length, 1)))

    csv_file = args.csv.open("w", newline="", encoding="utf-8")
    csv_writer = csv.writer(csv_file)
    csv_writer.writerow(
        [
            "sim_time_s",
            "wall_time_unix_s",
            "frame_id",
            "track_id",
            "class_id",
            "class_name",
            "confidence",
            "x1",
            "y1",
            "x2",
            "y2",
            "center_x",
            "center_y",
            "width",
            "height",
            "image_width",
            "image_height",
        ]
    )
    csv_file.flush()

    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
            sock.bind((args.host, args.port))
            sock.settimeout(1.0)

            try:
                while True:
                    try:
                        datagram, _sender = sock.recvfrom(65535)
                    except socket.timeout:
                        print("Waiting for camera packets...")
                        continue

                    packet = parse_camera_packet(datagram)
                    if packet is None:
                        continue

                    jpeg = assembler.push(packet)
                    if jpeg is None:
                        continue

                    frame = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
                    if frame is None:
                        decode_failures += 1
                        continue

                    frame_count += 1
                    sim_time_s = decode_sim_time(packet.timestamp)
                    tracker_output = tracker.track(
                        frame,
                        acquired_at_ns=round(sim_time_s * 1_000_000_000),
                        frame_sequence=frame_count,
                    )
                    detection_frame = tracker_output.frame
                    annotated = tracker_output.annotated_image
                    elapsed = max(time.perf_counter() - started_at, 1e-6)
                    fps = frame_count / elapsed
                    detection_count = len(detection_frame.detections)
                    tracked_count = detection_count

                    if detection_frame.detections:
                        wall_time_s = time.time()
                        image_height = detection_frame.image_height
                        image_width = detection_frame.image_width

                        for detection in detection_frame.detections:
                            x1 = detection.bbox.x1
                            y1 = detection.bbox.y1
                            x2 = detection.bbox.x2
                            y2 = detection.bbox.y2
                            center_x, center_y = detection.bbox.center
                            width, height = detection.bbox.size
                            track_id = detection.track_id
                            track_history[track_id].append((int(center_x), int(center_y)))
                            points = np.array(track_history[track_id], dtype=np.int32).reshape(
                                (-1, 1, 2)
                            )
                            if len(points) >= 2:
                                cv2.polylines(
                                    annotated,
                                    [points],
                                    isClosed=False,
                                    color=(255, 255, 0),
                                    thickness=2,
                                )
                            cv2.putText(
                                annotated,
                                f"ID {track_id}",
                                (int(x1), min(int(y2) + 20, image_height - 5)),
                                cv2.FONT_HERSHEY_SIMPLEX,
                                0.55,
                                (0, 255, 255),
                                2,
                                cv2.LINE_AA,
                            )
                            csv_writer.writerow(
                                [
                                    f"{sim_time_s:.9f}",
                                    f"{wall_time_s:.6f}",
                                    frame_count,
                                    track_id,
                                    detection.class_id,
                                    detection.class_name,
                                    f"{detection.confidence:.6f}",
                                    f"{x1:.3f}",
                                    f"{y1:.3f}",
                                    f"{x2:.3f}",
                                    f"{y2:.3f}",
                                    f"{center_x:.3f}",
                                    f"{center_y:.3f}",
                                    f"{width:.3f}",
                                    f"{height:.3f}",
                                    image_width,
                                    image_height,
                                ]
                            )
                        csv_file.flush()

                    cv2.putText(
                        annotated,
                        f"detected={detection_count} tracked={tracked_count} fps={fps:.1f}",
                        (10, 28),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.65,
                        (0, 255, 0),
                        2,
                        cv2.LINE_AA,
                    )

                    if args.save_first and frame_count == 1:
                        args.save_first.parent.mkdir(parents=True, exist_ok=True)
                        if not cv2.imwrite(str(args.save_first), annotated):
                            raise RuntimeError(f"Could not save image: {args.save_first}")
                        print(f"Saved first YOLO result: {args.save_first}")

                    if not args.no_display:
                        cv2.imshow("MORAI UDP + YOLO Tracking (Q/ESC to quit)", annotated)
                        key = cv2.waitKey(1) & 0xFF
                        if key in (ord("q"), ord("Q"), 27):
                            break

                    if args.max_frames > 0 and frame_count >= args.max_frames:
                        break
            except KeyboardInterrupt:
                pass
            finally:
                cv2.destroyAllWindows()
    finally:
        csv_file.close()

    print(f"Stopped: frames={frame_count}, decode_failures={decode_failures}, csv={args.csv}")
    return 0


METADATA_FIELDS = [
    "sequence",
    "condition",
    "original_path",
    "preview_path",
    "sim_time_s",
    "wall_time_unix_s",
    "detected_car_count",
    "confidences",
    "boxes_xyxy",
    "image_width",
    "image_height",
    "capture_mode",
]

WINDOWS_VIRTUAL_KEYS = {
    chr(letter_code).lower(): letter_code for letter_code in range(ord("A"), ord("Z") + 1)
}
WINDOWS_VIRTUAL_KEYS.update(
    {f"f{number}": 0x6F + number for number in range(1, 13)}
)


class GlobalHotkeyPoller:
    """Detect edge-triggered Windows function-key presses without window focus."""

    def __init__(
        self,
        *,
        capture_key: str,
        quit_key: str,
        state_reader: Callable[[int], int] | None = None,
    ) -> None:
        self.capture_virtual_key = WINDOWS_VIRTUAL_KEYS[capture_key]
        self.quit_virtual_key = WINDOWS_VIRTUAL_KEYS[quit_key]
        if state_reader is None:
            if os.name != "nt":
                raise OSError("Global capture hotkeys are supported only on Windows")
            get_async_key_state = ctypes.windll.user32.GetAsyncKeyState
            get_async_key_state.argtypes = [ctypes.c_int]
            get_async_key_state.restype = ctypes.c_short
            state_reader = get_async_key_state
        self._state_reader = state_reader
        self._capture_was_down = False
        self._quit_was_down = False

    def _new_press(self, virtual_key: int, was_down: bool) -> tuple[bool, bool]:
        state = int(self._state_reader(virtual_key))
        is_down = bool(state & 0x8000)
        was_pressed_since_poll = bool(state & 0x0001)
        return was_pressed_since_poll or (is_down and not was_down), is_down

    def poll(self) -> tuple[bool, bool]:
        """Return ``(capture_pressed, quit_pressed)`` for this polling cycle."""
        capture_pressed, self._capture_was_down = self._new_press(
            self.capture_virtual_key,
            self._capture_was_down,
        )
        quit_pressed, self._quit_was_down = self._new_press(
            self.quit_virtual_key,
            self._quit_was_down,
        )
        return capture_pressed, quit_pressed


@dataclass(frozen=True)
class CapturePaths:
    original: Path
    preview: Path


def capture_paths(output_root: Path, condition: str, sequence: int) -> CapturePaths:
    """Build deterministic paths for an unmodified and a review image."""
    condition_root = output_root / condition
    return CapturePaths(
        original=condition_root / "originals" / f"{condition}_{sequence:03d}.jpg",
        preview=condition_root / "previews" / f"{condition}_{sequence:03d}_boxed.jpg",
    )


def _numbered_file_sequences(directory: Path, filename_pattern: re.Pattern[str]) -> set[int]:
    if not directory.exists():
        return set()
    sequences: set[int] = set()
    for path in directory.iterdir():
        if not path.is_file():
            continue
        match = filename_pattern.fullmatch(path.name)
        if match is not None:
            sequences.add(int(match.group(1)))
    return sequences


def original_capture_sequences(output_root: Path, condition: str) -> set[int]:
    """Return numeric sequence IDs of the original images still on disk."""
    originals = output_root / condition / "originals"
    pattern = re.compile(rf"{re.escape(condition)}_(\d+)\.jpg", re.IGNORECASE)
    return _numbered_file_sequences(originals, pattern)


def existing_capture_count(output_root: Path, condition: str) -> int:
    """Count current original images independently of gaps in their numbering."""
    return len(original_capture_sequences(output_root, condition))


def next_capture_sequence(output_root: Path, condition: str) -> int:
    """Return one greater than every sequence already used by this condition."""
    condition_root = output_root / condition
    sequences = original_capture_sequences(output_root, condition)

    preview_pattern = re.compile(
        rf"{re.escape(condition)}_(\d+)_boxed\.jpg",
        re.IGNORECASE,
    )
    sequences.update(
        _numbered_file_sequences(condition_root / "previews", preview_pattern)
    )

    metadata_path = condition_root / "metadata.csv"
    if metadata_path.exists():
        try:
            with metadata_path.open(newline="", encoding="utf-8-sig") as metadata_file:
                for row in csv.DictReader(metadata_file):
                    if row.get("condition") not in (None, "", condition):
                        continue
                    try:
                        sequence = int(row.get("sequence", ""))
                    except (TypeError, ValueError):
                        continue
                    if sequence > 0:
                        sequences.add(sequence)
        except (OSError, csv.Error):
            # Existing image filenames are still sufficient to select a safe number.
            pass

    return max(sequences, default=0) + 1


def capture_target_reached(*, saved_total: int, count: int) -> bool:
    """Return whether a finite capture target has been reached.

    A count of zero is the explicit unlimited-capture sentinel.
    """
    return count > 0 and saved_total >= count


def capture_target_label(count: int) -> str:
    """Return a user-facing label for finite and unlimited capture modes."""
    return "unlimited" if count == 0 else str(count)


def prepare_condition_directory(
    output_root: Path,
    condition: str,
    *,
    resume: bool = False,
) -> Path:
    """Create the output layout without silently overwriting a prior dataset."""
    condition_root = output_root / condition
    existing = existing_capture_count(output_root, condition)
    if existing and not resume:
        raise FileExistsError(
            f"{condition_root} already contains {existing} original image(s); "
            "use --resume or choose another --output-root"
        )
    (condition_root / "originals").mkdir(parents=True, exist_ok=True)
    (condition_root / "previews").mkdir(parents=True, exist_ok=True)
    return condition_root


def should_auto_capture(
    *,
    car_count: int,
    previous_car_count: int | None,
    seconds_since_capture: float,
    scene_change: float,
    min_cars: int,
    min_interval: float,
    min_scene_change: float,
    require_count_change: bool,
) -> bool:
    """Decide whether an automatic candidate is sufficiently useful."""
    if car_count < min_cars:
        return False
    if seconds_since_capture < min_interval:
        return False
    if scene_change < min_scene_change:
        return False
    if (
        require_count_change
        and previous_car_count is not None
        and car_count == previous_car_count
    ):
        return False
    return True


def build_capture_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--condition", choices=("day", "night"), required=True)
    parser.add_argument(
        "--count",
        type=int,
        default=10,
        help="Total images for this condition; 0 runs until the quit hotkey or Ctrl+C",
    )
    parser.add_argument("--host", default="0.0.0.0", help="Local UDP bind address")
    parser.add_argument("--port", type=int, default=9092, help="Camera destination port")
    parser.add_argument("--model", default="yolo11n.pt", help="Ultralytics model path/name")
    parser.add_argument("--conf", type=float, default=0.35, help="Car confidence threshold")
    parser.add_argument("--imgsz", type=int, default=640, help="YOLO inference size")
    parser.add_argument("--device", default="0", help="Examples: 0, cuda:0, cpu")
    parser.add_argument("--min-cars", type=int, default=1, help="Minimum detected cars to save")
    parser.add_argument(
        "--capture-key",
        choices=tuple(WINDOWS_VIRTUAL_KEYS),
        default="k",
        help="Global Windows hotkey used to save a frame in manual mode",
    )
    parser.add_argument(
        "--quit-key",
        choices=tuple(WINDOWS_VIRTUAL_KEYS),
        default="l",
        help="Global Windows hotkey used to stop capture",
    )
    parser.add_argument("--auto", action="store_true", help="Capture automatically")
    parser.add_argument(
        "--min-interval",
        type=float,
        default=3.0,
        help="Minimum seconds between automatic captures",
    )
    parser.add_argument(
        "--min-scene-change",
        type=float,
        default=8.0,
        help="Minimum mean pixel difference for automatic captures",
    )
    parser.add_argument(
        "--require-count-change",
        action="store_true",
        help="In auto mode, require car count to differ from the previous saved image",
    )
    parser.add_argument(
        "--no-display",
        action="store_true",
        help="Do not show preview; only valid together with --auto",
    )
    parser.add_argument("--resume", action="store_true", help="Continue an incomplete condition")
    parser.add_argument(
        "--output-root",
        type=Path,
        default=AI_ROOT / "datasets" / "camera",
    )
    return parser


def scene_difference(cv2: object, frame: object, previous_frame: object | None) -> float:
    """Calculate a small grayscale scene-change score."""
    if previous_frame is None:
        return float("inf")
    size = (160, 120)
    current_gray = cv2.cvtColor(cv2.resize(frame, size), cv2.COLOR_BGR2GRAY)
    previous_gray = cv2.cvtColor(cv2.resize(previous_frame, size), cv2.COLOR_BGR2GRAY)
    return float(cv2.absdiff(current_gray, previous_gray).mean())


def write_capture(
    *,
    cv2: object,
    jpeg: bytes,
    preview: object,
    metadata_writer: csv.DictWriter,
    metadata_file: object,
    output_root: Path,
    condition: str,
    sequence: int,
    sim_time_s: float,
    car_count: int,
    confidences: list[float],
    boxes_xyxy: list[list[float]],
    width: int,
    height: int,
    capture_mode: str,
) -> CapturePaths:
    """Persist one exact JPEG, one review image, and its metadata row."""
    paths = capture_paths(output_root, condition, sequence)
    if paths.original.exists() or paths.preview.exists():
        raise FileExistsError(f"Refusing to overwrite capture {sequence}")

    paths.original.write_bytes(jpeg)
    if not cv2.imwrite(str(paths.preview), preview):
        paths.original.unlink(missing_ok=True)
        raise OSError(f"Could not write preview image: {paths.preview}")

    metadata_writer.writerow(
        {
            "sequence": sequence,
            "condition": condition,
            "original_path": str(paths.original),
            "preview_path": str(paths.preview),
            "sim_time_s": f"{sim_time_s:.9f}",
            "wall_time_unix_s": f"{time.time():.6f}",
            "detected_car_count": car_count,
            "confidences": json.dumps([round(value, 6) for value in confidences]),
            "boxes_xyxy": json.dumps(
                [[round(value, 3) for value in box] for box in boxes_xyxy]
            ),
            "image_width": width,
            "image_height": height,
            "capture_mode": capture_mode,
        }
    )
    metadata_file.flush()
    return paths


def capture_main() -> int:
    args = build_capture_parser().parse_args()
    if args.count < 0:
        print("ERROR: --count cannot be negative; use 0 for unlimited capture")
        return 2
    if args.min_cars < 0:
        print("ERROR: --min-cars cannot be negative")
        return 2
    if args.min_interval < 0 or args.min_scene_change < 0:
        print("ERROR: auto-capture thresholds cannot be negative")
        return 2
    if args.no_display and not args.auto:
        print("ERROR: --no-display requires --auto")
        return 2
    if args.capture_key == args.quit_key:
        print("ERROR: --capture-key and --quit-key must be different")
        return 2

    try:
        import cv2
        import numpy as np
        from ultralytics import YOLO
    except ImportError as exc:
        print(f"Missing package: {exc.name}")
        return 2

    try:
        condition_root = prepare_condition_directory(
            args.output_root,
            args.condition,
            resume=args.resume,
        )
    except FileExistsError as exc:
        print(f"ERROR: {exc}")
        return 2

    existing = existing_capture_count(args.output_root, args.condition)
    if capture_target_reached(saved_total=existing, count=args.count):
        print(f"Already complete: {args.condition} has {existing}/{args.count} images")
        return 0

    metadata_path = condition_root / "metadata.csv"
    metadata_is_empty = not metadata_path.exists() or metadata_path.stat().st_size == 0
    metadata_file = metadata_path.open("a", newline="", encoding="utf-8")
    metadata_writer = csv.DictWriter(metadata_file, fieldnames=METADATA_FIELDS)
    if metadata_is_empty:
        metadata_writer.writeheader()
        metadata_file.flush()

    print(f"Loading YOLO model on {args.device}: {args.model}")
    model = YOLO(args.model)
    target_label = capture_target_label(args.count)
    print(f"Condition: {args.condition}; target: {target_label}; existing: {existing}")
    print(f"Listening for MORAI camera on UDP {args.host}:{args.port}")
    if args.auto:
        print(
            "AUTO mode: frames are saved when interval, car, and scene rules pass; "
            f"press global {args.quit_key.upper()} to stop."
        )
    else:
        print(
            f"MANUAL mode: keep MORAI focused; press global {args.capture_key.upper()} "
            f"to save and {args.quit_key.upper()} to stop."
        )

    assembler = FrameAssembler()
    try:
        hotkeys = GlobalHotkeyPoller(
            capture_key=args.capture_key,
            quit_key=args.quit_key,
        )
    except OSError as exc:
        print(f"HOTKEY ERROR: {exc}")
        return 2
    saved_total = existing
    next_sequence = next_capture_sequence(args.output_root, args.condition)
    print(f"Next file sequence: {next_sequence}")
    previous_saved_frame = None
    previous_car_count: int | None = None
    last_capture_monotonic = float("-inf")
    last_waiting_message = 0.0

    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp_socket:
            if hasattr(socket, "SO_EXCLUSIVEADDRUSE"):
                udp_socket.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            udp_socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
            udp_socket.bind((args.host, args.port))
            udp_socket.settimeout(1.0)

            while not capture_target_reached(saved_total=saved_total, count=args.count):
                try:
                    datagram, _sender = udp_socket.recvfrom(65_535)
                except socket.timeout:
                    now = time.monotonic()
                    if now - last_waiting_message >= 5.0:
                        print("Waiting for camera packets...")
                        last_waiting_message = now
                    continue

                packet = parse_camera_packet(datagram)
                if packet is None:
                    continue
                jpeg = assembler.push(packet)
                if jpeg is None:
                    continue

                frame = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
                if frame is None:
                    continue

                result = model.predict(
                    source=frame,
                    conf=args.conf,
                    imgsz=args.imgsz,
                    classes=CAR_CLASS_IDS,
                    device=args.device,
                    verbose=False,
                )[0]
                car_count = 0 if result.boxes is None else len(result.boxes)
                confidences = [] if result.boxes is None else result.boxes.conf.cpu().tolist()
                boxes_xyxy = [] if result.boxes is None else result.boxes.xyxy.cpu().tolist()
                preview = result.plot()
                height, width = frame.shape[:2]
                progress_text = (
                    f"{args.condition} {saved_total}/{target_label} | cars={car_count} | "
                    + (
                        f"AUTO {args.quit_key.upper()}=quit"
                        if args.auto
                        else (
                            f"{args.capture_key.upper()}=save "
                            f"{args.quit_key.upper()}=quit"
                        )
                    )
                )
                cv2.putText(
                    preview,
                    progress_text,
                    (10, 28),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.65,
                    (0, 255, 0),
                    2,
                    cv2.LINE_AA,
                )

                now_monotonic = time.monotonic()
                difference = scene_difference(cv2, frame, previous_saved_frame)
                save_requested = False
                if args.auto:
                    save_requested = should_auto_capture(
                        car_count=car_count,
                        previous_car_count=previous_car_count,
                        seconds_since_capture=now_monotonic - last_capture_monotonic,
                        scene_change=difference,
                        min_cars=args.min_cars,
                        min_interval=args.min_interval,
                        min_scene_change=args.min_scene_change,
                        require_count_change=args.require_count_change,
                    )

                global_capture_pressed, global_quit_pressed = hotkeys.poll()
                if global_quit_pressed:
                    break
                if not args.auto and global_capture_pressed:
                    if car_count < args.min_cars:
                        print(
                            f"SKIP: detected cars={car_count}, minimum={args.min_cars}"
                        )
                    else:
                        save_requested = True

                key = -1
                if not args.no_display:
                    cv2.imshow("MORAI Camera Dataset Capture", preview)
                    key = cv2.waitKey(1) & 0xFF
                    if key in (ord("q"), ord("Q"), 27):
                        break

                if not save_requested:
                    continue

                paths = write_capture(
                    cv2=cv2,
                    jpeg=jpeg,
                    preview=preview,
                    metadata_writer=metadata_writer,
                    metadata_file=metadata_file,
                    output_root=args.output_root,
                    condition=args.condition,
                    sequence=next_sequence,
                    sim_time_s=decode_sim_time(packet.timestamp),
                    car_count=car_count,
                    confidences=confidences,
                    boxes_xyxy=boxes_xyxy,
                    width=width,
                    height=height,
                    capture_mode="auto" if args.auto else "manual",
                )
                saved_total += 1
                next_sequence += 1
                previous_saved_frame = frame.copy()
                previous_car_count = car_count
                last_capture_monotonic = now_monotonic
                print(
                    f"SAVED {saved_total}/{target_label}: {paths.original.name} "
                    f"cars={car_count} scene_change={difference:.1f}"
                )
    except KeyboardInterrupt:
        print("\nStopped on Ctrl+C.")
    except OSError as exc:
        print(f"UDP/FILE ERROR: {exc}")
        return 1
    finally:
        metadata_file.close()
        cv2.destroyAllWindows()

    print(f"Finished: {args.condition} {saved_total}/{target_label}")
    print(f"Originals: {condition_root / 'originals'}")
    print(f"Previews: {condition_root / 'previews'}")
    print(f"Metadata: {metadata_path}")
    return 0 if args.count == 0 or saved_total >= args.count else 1

def cli(argv: list[str] | None = None) -> int:
    """Dispatch live YOLO tracking and curated camera capture commands."""
    import sys

    arguments = list(sys.argv[1:] if argv is None else argv)
    handlers = {
        "yolo": yolo_main,
        "capture": capture_main,
    }
    if not arguments or arguments[0] not in handlers:
        print("Usage: morai_camera_tool.py {yolo|capture} [options]")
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
