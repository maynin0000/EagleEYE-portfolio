from __future__ import annotations

import importlib.util
import sys
import tempfile
import unittest
from pathlib import Path


MODULE_PATH = Path(__file__).parents[2] / "tools" / "morai-camera-tester" / "morai_camera_tool.py"
sys.path.insert(0, str(MODULE_PATH.parent))
SPEC = importlib.util.spec_from_file_location("morai_camera_tool", MODULE_PATH)
MODULE = importlib.util.module_from_spec(SPEC)
assert SPEC.loader is not None
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


class CaptureArgumentsTest(unittest.TestCase):
    def test_default_capture_count_is_ten(self) -> None:
        args = MODULE.build_capture_parser().parse_args(["--condition", "day"])

        self.assertEqual(args.count, 10)
        self.assertEqual(args.port, 9092)
        self.assertEqual(
            args.output_root,
            Path(MODULE.__file__).resolve().parents[2]
            / "ai"
            / "datasets"
            / "camera",
        )
        self.assertTrue(args.output_root.is_absolute())
        self.assertFalse(args.auto)
        self.assertEqual(args.capture_key, "k")
        self.assertEqual(args.quit_key, "l")

    def test_zero_count_means_unlimited_capture(self) -> None:
        self.assertFalse(MODULE.capture_target_reached(saved_total=0, count=0))
        self.assertFalse(MODULE.capture_target_reached(saved_total=100, count=0))

    def test_positive_count_stops_at_the_target(self) -> None:
        self.assertFalse(MODULE.capture_target_reached(saved_total=9, count=10))
        self.assertTrue(MODULE.capture_target_reached(saved_total=10, count=10))


class GlobalHotkeyTest(unittest.TestCase):
    def test_held_capture_key_emits_only_one_press(self) -> None:
        key_states = {
            MODULE.WINDOWS_VIRTUAL_KEYS["k"]: iter([0x8001, 0x8000, 0]),
            MODULE.WINDOWS_VIRTUAL_KEYS["l"]: iter([0, 0, 0]),
        }
        poller = MODULE.GlobalHotkeyPoller(
            capture_key="k",
            quit_key="l",
            state_reader=lambda virtual_key: next(key_states[virtual_key]),
        )

        self.assertEqual(poller.poll(), (True, False))
        self.assertEqual(poller.poll(), (False, False))
        self.assertEqual(poller.poll(), (False, False))

    def test_detects_a_quick_quit_key_tap_between_frames(self) -> None:
        key_states = {
            MODULE.WINDOWS_VIRTUAL_KEYS["k"]: iter([0]),
            MODULE.WINDOWS_VIRTUAL_KEYS["l"]: iter([0x0001]),
        }
        poller = MODULE.GlobalHotkeyPoller(
            capture_key="k",
            quit_key="l",
            state_reader=lambda virtual_key: next(key_states[virtual_key]),
        )

        self.assertEqual(poller.poll(), (False, True))


class AutomaticCaptureDecisionTest(unittest.TestCase):
    def test_accepts_a_changed_scene_after_the_minimum_interval(self) -> None:
        self.assertTrue(
            MODULE.should_auto_capture(
                car_count=5,
                previous_car_count=3,
                seconds_since_capture=4.0,
                scene_change=12.0,
                min_cars=1,
                min_interval=3.0,
                min_scene_change=8.0,
                require_count_change=True,
            )
        )

    def test_rejects_a_frame_that_arrives_too_soon(self) -> None:
        self.assertFalse(
            MODULE.should_auto_capture(
                car_count=5,
                previous_car_count=3,
                seconds_since_capture=1.0,
                scene_change=12.0,
                min_cars=1,
                min_interval=3.0,
                min_scene_change=8.0,
                require_count_change=False,
            )
        )

    def test_can_require_a_different_detected_car_count(self) -> None:
        self.assertFalse(
            MODULE.should_auto_capture(
                car_count=4,
                previous_car_count=4,
                seconds_since_capture=5.0,
                scene_change=15.0,
                min_cars=1,
                min_interval=3.0,
                min_scene_change=8.0,
                require_count_change=True,
            )
        )

    def test_rejects_too_few_cars_or_an_unchanged_scene(self) -> None:
        base = {
            "previous_car_count": 2,
            "seconds_since_capture": 5.0,
            "min_cars": 2,
            "min_interval": 3.0,
            "min_scene_change": 8.0,
            "require_count_change": False,
        }
        self.assertFalse(
            MODULE.should_auto_capture(car_count=1, scene_change=20.0, **base)
        )
        self.assertFalse(
            MODULE.should_auto_capture(car_count=3, scene_change=2.0, **base)
        )


class OutputLayoutTest(unittest.TestCase):
    def test_builds_separate_original_and_preview_paths(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            paths = MODULE.capture_paths(Path(directory), "night", 3)

        self.assertEqual(paths.original.name, "night_003.jpg")
        self.assertEqual(paths.preview.name, "night_003_boxed.jpg")
        self.assertEqual(paths.original.parent.name, "originals")
        self.assertEqual(paths.preview.parent.name, "previews")

    def test_next_sequence_follows_highest_number_after_earlier_files_are_deleted(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            output_root = Path(directory)
            originals = output_root / "day" / "originals"
            originals.mkdir(parents=True)
            for sequence in range(11, 22):
                (originals / f"day_{sequence:03d}.jpg").write_bytes(b"image")

            self.assertEqual(MODULE.existing_capture_count(output_root, "day"), 11)
            self.assertEqual(MODULE.next_capture_sequence(output_root, "day"), 22)

    def test_next_sequence_also_avoids_orphan_preview_and_metadata_numbers(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            output_root = Path(directory)
            condition_root = output_root / "day"
            originals = condition_root / "originals"
            previews = condition_root / "previews"
            originals.mkdir(parents=True)
            previews.mkdir(parents=True)
            (originals / "day_011.jpg").write_bytes(b"image")
            (previews / "day_025_boxed.jpg").write_bytes(b"preview")
            (condition_root / "metadata.csv").write_text(
                "sequence,condition\n30,day\n",
                encoding="utf-8",
            )

            self.assertEqual(MODULE.next_capture_sequence(output_root, "day"), 31)

    def test_refuses_to_overwrite_an_existing_condition_dataset(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            condition_dir = Path(directory) / "day" / "originals"
            condition_dir.mkdir(parents=True)
            (condition_dir / "day_001.jpg").write_bytes(b"existing")

            with self.assertRaisesRegex(FileExistsError, "already contains"):
                MODULE.prepare_condition_directory(Path(directory), "day")


if __name__ == "__main__":
    unittest.main()
