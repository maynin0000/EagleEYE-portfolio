import csv
import json
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path


AI_ROOT = Path(__file__).resolve().parents[3]
SCRIPT = AI_ROOT / "scripts" / "export_scenario_input.py"


def write_csv(path: Path, fieldnames: list[str], rows: list[dict[str, object]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


class ScenarioInputExportTest(unittest.TestCase):
    def test_fixed_rate_prediction_uses_current_relative_position_and_keeps_empty_ticks(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            associations, states, gt, output = [root / name for name in
                                                ('associations.csv', 'states.csv', 'gt.csv', 'out.json')]
            write_csv(associations, ['timestamp_ns', 'track_id', 'lidar_matched', 'center_relative_x', 'center_relative_y'],
                      [dict(timestamp_ns=150_000_000, track_id=1, lidar_matched='false', center_relative_x='', center_relative_y='')])
            state = dict(timestamp_ns=200_000_000, source_timestamp_ns=150_000_000, track_id=101,
                         camera_track_id=1, fusion_track_id=101, velocity_x=2, velocity_y=0,
                         position_x=10, position_y=20, relative_x=3, relative_y=4)
            write_csv(states, list(state), [state])
            write_csv(states.with_suffix('.ticks.csv'), ['timestamp_ns', 'track_count'],
                      [dict(timestamp_ns=t, track_count=int(t==200_000_000)) for t in (0, 200_000_000, 400_000_000)])
            truth = dict(timestamp_ns=200_000_000, gt_object_id='suspect', relative_x=3, relative_y=4,
                         position_x=10, position_y=20, velocity_x=2, velocity_y=0, heading_rad=0)
            write_csv(gt, list(truth), [truth])
            result = subprocess.run([sys.executable, str(SCRIPT), str(root), '--scenario-id', 'MAP-STR-01',
                                     '--associations', str(associations), '--states', str(states),
                                     '--ground-truth', str(gt), '--output', str(output)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
            payload = json.loads(output.read_text(encoding='utf-8'))
            self.assertEqual(payload['estimate_timestamps_ns'], [0, 200_000_000, 400_000_000])
            self.assertEqual(len(payload['estimates']), 1)
            self.assertEqual(payload['estimates'][0]['relative_x'], 3)
            self.assertEqual(payload['estimates'][0]['relative_y'], 4)

    def test_keeps_vehicle_associations_separate_and_counts_track_observations(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            sample = root / "sample"
            associations = root / "associations.csv"
            states = root / "states.csv"
            ground_truth = root / "ground_truth.csv"
            output = root / "scenario.json"
            write_csv(
                associations,
                ["timestamp_ns", "track_id", "lidar_matched", "center_relative_x", "center_relative_y"],
                [
                    {"timestamp_ns": 1_000_000, "track_id": 1, "lidar_matched": "true", "center_relative_x": 1, "center_relative_y": 1},
                    {"timestamp_ns": 1_000_000, "track_id": 2, "lidar_matched": "true", "center_relative_x": 2, "center_relative_y": 2},
                ],
            )
            write_csv(
                states,
                ["timestamp_ns", "track_id", "camera_track_id", "fusion_track_id", "velocity_x", "velocity_y", "position_x", "position_y"],
                [
                    {"timestamp_ns": 1_000_000, "track_id": 101, "camera_track_id": 1, "fusion_track_id": 101, "velocity_x": 1, "velocity_y": 0, "position_x": 10, "position_y": 10},
                    {"timestamp_ns": 1_000_000, "track_id": 102, "camera_track_id": 2, "fusion_track_id": 102, "velocity_x": 2, "velocity_y": 0, "position_x": 20, "position_y": 20},
                ],
            )
            gt_fields = ["timestamp_ns", "gt_object_id", "relative_x", "relative_y", "position_x", "position_y", "velocity_x", "velocity_y", "heading_rad"]
            write_csv(
                ground_truth,
                gt_fields,
                [
                    {"timestamp_ns": 1_000_000, "gt_object_id": "car-a", "relative_x": 1, "relative_y": 1, "position_x": 10, "position_y": 10, "velocity_x": 1, "velocity_y": 0, "heading_rad": 0},
                    {"timestamp_ns": 1_000_000, "gt_object_id": "car-b", "relative_x": 2, "relative_y": 2, "position_x": 20, "position_y": 20, "velocity_x": 2, "velocity_y": 0, "heading_rad": 0},
                ],
            )

            completed = subprocess.run(
                [
                    sys.executable,
                    str(SCRIPT),
                    str(sample),
                    "--scenario-id", "MAP-MULTI-01",
                    "--associations", str(associations),
                    "--states", str(states),
                    "--ground-truth", str(ground_truth),
                    "--gt-track-map", "101=car-a",
                    "--gt-track-map", "102=car-b",
                    "--output", str(output),
                ],
                capture_output=True,
                text=True,
            )

            self.assertEqual(completed.returncode, 0, completed.stdout + completed.stderr)
            payload = json.loads(output.read_text(encoding="utf-8"))
            self.assertEqual(payload["estimate_count"], 2)
            self.assertEqual(
                [(row["track_id"], row["relative_x"], row["gt_object_id"]) for row in payload["estimates"]],
                [(101, 1.0, "car-a"), (102, 2.0, "car-b")],
            )
            self.assertEqual(
                {row["gt_object_id"] for row in payload["ground_truth"]},
                {"car-a", "car-b"},
            )

    def test_reads_target_and_npc_gt_from_scenario_panel_run(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            sample = root / "run"
            associations = root / "associations.csv"
            states = root / "states.csv"
            output = root / "scenario.json"
            write_csv(
                associations,
                ["timestamp_ns", "track_id", "lidar_matched", "center_relative_x", "center_relative_y"],
                [{"timestamp_ns": 1_000_000, "track_id": 1, "lidar_matched": "true",
                  "center_relative_x": 10, "center_relative_y": 0}],
            )
            write_csv(
                states,
                ["timestamp_ns", "track_id", "velocity_x", "velocity_y", "position_x", "position_y"],
                [{"timestamp_ns": 1_000_000, "track_id": 1, "velocity_x": 1,
                  "velocity_y": 0, "position_x": 10, "position_y": 20}],
            )
            write_csv(
                sample / "target_gt" / "gt.csv",
                ["t_sim_us", "rel_x", "rel_y", "sus_x", "sus_y", "sus_vx", "sus_vy", "sus_yaw"],
                [{"t_sim_us": 1000, "rel_x": 10, "rel_y": 0, "sus_x": 10,
                  "sus_y": 20, "sus_vx": 3.6, "sus_vy": 0, "sus_yaw": 90}],
            )
            write_csv(
                sample / "npc_gt" / "gt.csv",
                ["t_sim_us", "npc_id", "rel_x", "rel_y", "npc_x", "npc_y",
                 "npc_vx", "npc_vy", "npc_yaw"],
                [{"t_sim_us": 1000, "npc_id": "npc_1", "rel_x": 20, "rel_y": 3.5,
                  "npc_x": 20, "npc_y": 23.5, "npc_vx": 7.2, "npc_vy": 0,
                  "npc_yaw": -90}],
            )

            completed = subprocess.run(
                [
                    sys.executable, str(SCRIPT), str(sample),
                    "--scenario-id", "MAP-MULTI-01",
                    "--associations", str(associations),
                    "--states", str(states),
                    "--output", str(output),
                ],
                capture_output=True,
                text=True,
            )

            self.assertEqual(completed.returncode, 0, completed.stdout + completed.stderr)
            payload = json.loads(output.read_text(encoding="utf-8"))
            self.assertEqual(
                [row["gt_object_id"] for row in payload["ground_truth"]],
                ["npc_1", "suspect"],
            )
            npc = payload["ground_truth"][0]
            self.assertEqual(npc["timestamp_ns"], 1_000_000)
            self.assertEqual(npc["velocity_x"], 2.0)
            self.assertAlmostEqual(npc["heading_rad"], -math.pi / 2)
            self.assertIn("target_gt/gt.csv+npc_gt/gt.csv", payload["construction"])


if __name__ == "__main__":
    unittest.main()
