import importlib.util
import struct
import sys
import unittest
from pathlib import Path
from unittest.mock import patch


MODULE_PATH = Path(__file__).parents[2] / "tools" / "morai-camera-tester" / "morai_camera_tool.py"
SPEC = importlib.util.spec_from_file_location("morai_camera_tool", MODULE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


def packet(timestamp: bytes, index: int, payload: bytes, tail: bytes) -> bytes:
    return b"MOR" + timestamp + struct.pack("<ii", index, len(payload)) + payload + tail


class CameraPacketTest(unittest.TestCase):
    def test_decodes_morai_simulation_timestamp(self) -> None:
        timestamp = struct.pack("<II", 10, 500_000_000)
        self.assertEqual(MODULE.decode_sim_time(timestamp), 10.5)

    def test_reassembles_an_indexed_jpeg_frame(self) -> None:
        timestamp = struct.pack("<II", 10, 20)
        assembler = MODULE.FrameAssembler()

        first = MODULE.parse_camera_packet(packet(timestamp, 0, b"abc", b"AI"))
        last = MODULE.parse_camera_packet(packet(timestamp, 1, b"def", b"EI"))

        self.assertIsNotNone(first)
        self.assertIsNotNone(last)
        self.assertIsNone(assembler.push(first))
        self.assertEqual(assembler.push(last), b"abcdef")

    def test_uses_size_instead_of_padded_datagram_bytes(self) -> None:
        timestamp = struct.pack("<II", 10, 20)
        raw = packet(timestamp, 0, b"jpeg", b"EI")
        raw = raw[:-2] + (b"\x00" * 20) + raw[-2:]
        parsed = MODULE.parse_camera_packet(raw)

        self.assertIsNotNone(parsed)
        self.assertEqual(parsed.payload, b"jpeg")

    def test_rejects_non_camera_packet(self) -> None:
        self.assertIsNone(MODULE.parse_camera_packet(b"BOX-not-a-camera-packet"))


class DefaultPathTest(unittest.TestCase):
    def test_tracker_and_csv_paths_are_independent_of_current_directory(self) -> None:
        with patch.object(sys, "argv", ["morai_camera_tool.py"]):
            args = MODULE.parse_yolo_args()

        ai_root = Path(MODULE.__file__).resolve().parents[2] / "ai"
        self.assertEqual(
            Path(args.tracker),
            ai_root / "configs" / "botsort_vehicle_reid.yaml",
        )
        self.assertEqual(args.csv, ai_root / "runs" / "morai_tracks.csv")
        self.assertTrue(Path(args.tracker).is_absolute())
        self.assertTrue(args.csv.is_absolute())


if __name__ == "__main__":
    unittest.main()
