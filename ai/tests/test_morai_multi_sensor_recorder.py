from __future__ import annotations

import importlib.util
import struct
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch


MODULE_PATH = Path(__file__).parents[2] / "tools" / "morai-sensor-tester" / "morai_sensor_tool.py"
SPEC = importlib.util.spec_from_file_location("morai_sensor_tool", MODULE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


class RawPacketFileTest(unittest.TestCase):
    def test_preserves_packet_boundaries_and_sender(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "camera.mraw"
            with MODULE.RawPacketWriter(path) as writer:
                writer.write(123_456_789, ("127.0.0.1", 10001), b"first")
                writer.write(987_654_321, ("192.168.0.2", 10002), b"second-packet")

            records = list(MODULE.read_raw_records(path))

        self.assertEqual(records[0].received_time_ns, 123_456_789)
        self.assertEqual(records[0].sender, ("127.0.0.1", 10001))
        self.assertEqual(records[0].payload, b"first")
        self.assertEqual(records[1].received_time_ns, 987_654_321)
        self.assertEqual(records[1].sender, ("192.168.0.2", 10002))
        self.assertEqual(records[1].payload, b"second-packet")

    def test_rejects_a_file_with_the_wrong_magic(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "bad.mraw"
            path.write_bytes(b"not-a-morai-file")
            with self.assertRaisesRegex(ValueError, "magic"):
                list(MODULE.read_raw_records(path))


class PacketDescriptionTest(unittest.TestCase):
    def test_describes_camera_chunk(self) -> None:
        timestamp = struct.pack("<II", 12, 500_000_000)
        payload = b"jpeg"
        packet = b"MOR" + timestamp + struct.pack("<ii", 2, len(payload)) + payload + b"EI"

        description = MODULE.describe_packet("camera", packet)

        self.assertEqual(description["protocol"], "MORAI camera JPEG chunk")
        self.assertEqual(description["sim_time_s"], 12.5)
        self.assertEqual(description["chunk_index"], 2)
        self.assertEqual(description["payload_size"], 4)
        self.assertTrue(description["last_chunk"])

    def test_describes_gps_nmea_text(self) -> None:
        packet = b"$GPGGA,123519,3723.2475,N,12702.3416,E,1\r\n"

        description = MODULE.describe_packet("gps", packet)

        self.assertEqual(description["protocol"], "NMEA0183")
        self.assertIn("$GPGGA", description["text"])

    def test_describes_2d_lidar_header(self) -> None:
        packet = b"#2DLidar$" + struct.pack("<I", 1080) + bytes(1094)

        description = MODULE.describe_packet("lidar2d", packet)

        self.assertEqual(description["protocol"], "MORAI 2D LiDAR")
        self.assertEqual(description["declared_payload_size"], 1080)
        self.assertEqual(description["packet_size"], len(packet))

    def test_describes_imu_even_when_disabled_for_current_run(self) -> None:
        packet = b"#IMUData$" + struct.pack("<I", 80) + bytes(102)

        description = MODULE.describe_packet("imu", packet)

        self.assertEqual(description["protocol"], "MORAI IMU")
        self.assertEqual(description["declared_payload_size"], 80)

    def test_uses_hex_preview_for_model_specific_3d_lidar(self) -> None:
        packet = bytes(range(64))

        description = MODULE.describe_packet("lidar3d", packet)

        self.assertEqual(description["protocol"], "model-specific 3D LiDAR UDP")
        self.assertEqual(description["packet_size"], 64)
        self.assertEqual(description["header_hex"], packet[:32].hex(" "))


class SensorSelectionTest(unittest.TestCase):
    def test_default_run_excludes_unused_optional_sensors(self) -> None:
        names = [spec.name for spec in MODULE.default_udp_sensors()]

        self.assertEqual(names, ["camera", "gps", "lidar3d"])
        self.assertNotIn("lidar2d", names)
        self.assertNotIn("imu", names)
        self.assertNotIn("radar", names)

    def test_lidar2d_can_be_enabled_explicitly(self) -> None:
        with patch.object(
            sys,
            "argv",
            ["morai_sensor_tool.py", "--enable-lidar2d"],
        ):
            args = MODULE.parse_record_args()

        names = [spec.name for spec in MODULE.build_sensor_specs(args)]
        self.assertIn("lidar2d", names)


class DefaultPathTest(unittest.TestCase):
    def test_raw_dataset_path_is_independent_of_current_directory(self) -> None:
        with patch.object(sys, "argv", ["morai_sensor_tool.py"]):
            args = MODULE.parse_record_args()

        expected = (
            Path(MODULE.__file__).resolve().parents[1]
            / "ai"
            / "datasets"
            / "raw"
        )
        self.assertEqual(args.output_root, expected)
        self.assertTrue(args.output_root.is_absolute())
        self.assertFalse(args.enable_lidar2d)
        self.assertEqual(args.imu_port, 9195)


if __name__ == "__main__":
    unittest.main()
