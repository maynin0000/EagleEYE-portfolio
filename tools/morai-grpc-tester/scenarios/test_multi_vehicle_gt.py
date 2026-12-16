"""Offline tests; no simulator or gRPC dependencies required."""
import importlib.util
import json
import math
from pathlib import Path
import tempfile
import unittest

import multi_vehicle_gt as M


def state(x=0, y=0, yaw=0, vx=36):
    return {"transform": {"location": {"x": x, "y": y}, "rotation": {"z": yaw}},
            "global_velocity": {"x": vx}, "bounding_box": {"extent": {"x": 1, "y": 2, "z": 0.8}}}


def config():
    return {"run_id": "test-01", "scenario_id": "MAP-MULTI-01", "split": "validation",
            "ego_id": "0", "vehicles": [{"actor_id": "1", "gt_object_id": "a"},
                                           {"actor_id": "2", "gt_object_id": "b"}]}


class FakeSim:
    def __init__(self):
        self.actors = {"0": state(), "1": state(10), "2": state(20)}
        self.calls = []
        self.stamp = 1000000
        self.fail_activation = False

    def actor(self, vid):
        return {"id": {"value": vid}, "client_key": "panel", "object_type": "OBJECT_TYPE_VEHICLE"}

    def states(self):
        return self.actors.copy()

    def call(self, method, payload=None):
        self.calls.append((method, payload))
        if method.endswith("GetTimestamp"):
            self.stamp += 1000
            return {"value": str(self.stamp)}
        if method.endswith("SpawnVehicle"):
            self.actors[payload["spawn_info"]["actor_info"]["id"]["value"]] = state(30)
        if method.endswith("SetPhysics") and self.fail_activation:
            raise RuntimeError("activation rejected")
        if method.endswith("DestroyActor"):
            del self.actors[payload["id"]["value"]]
        return {"value": "fake-build"}


class Tests(unittest.TestCase):
    def test_units_rotation_size(self):
        row = M.make_row(100, "a", state(yaw=90), state(0, 10, yaw=180))
        self.assertAlmostEqual(row[2], 10)
        self.assertAlmostEqual(row[3], 0)
        self.assertEqual(row[6], 10)
        self.assertAlmostEqual(row[8], -math.pi)
        self.assertEqual(row[9:], [4, 2, 1.6])

    def test_missing_velocity_is_not_zero(self):
        target = state()
        del target["global_velocity"]
        with self.assertRaisesRegex(ValueError, "global_velocity"):
            M.make_row(100, "a", state(), target)

    def test_duplicate_config(self):
        with tempfile.TemporaryDirectory() as td:
            cfg = config()
            cfg["vehicles"][1]["gt_object_id"] = "a"
            path = Path(td) / "config.json"
            path.write_text(json.dumps(cfg))
            with self.assertRaisesRegex(ValueError, "duplicate"):
                M.load_config(path)

    def test_five_actors_and_exporter_compatibility(self):
        with tempfile.TemporaryDirectory() as td:
            out = Path(td)
            cfg = config()
            cfg["vehicles"] = [{"actor_id": str(i), "gt_object_id": f"car-{i}"} for i in range(1, 6)]
            writer = M.GTWriter(out, cfg)
            states = {str(i): state(i * 10) for i in range(6)}
            try:
                writer.sample(states, 1000, 1200, 1, 2)
                writer.sample(dict(reversed(list(states.items()))), 2000, 2200, 3, 4)
            finally:
                writer.close()
            # Use the real Story 182 exporter, not a copy of its parsing logic.
            path = Path(__file__).resolve().parents[3] / "ai/scripts/export_scenario_input.py"
            spec = importlib.util.spec_from_file_location("exporter", path)
            exporter = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(exporter)
            rows = exporter._ground_truth(out, out / "gt_objects.csv", "unused")
            self.assertEqual(len(rows), 10)
            self.assertEqual(rows[0]["timestamp_ns"], 1100000)
            self.assertEqual(rows[0]["velocity_x"], 10)
            self.assertEqual([r["gt_object_id"] for r in rows[:5]], [r["gt_object_id"] for r in rows[5:]])

    def test_missing_and_reappearing_keeps_id(self):
        with tempfile.TemporaryDirectory() as td:
            w = M.GTWriter(Path(td), config())
            try:
                w.sample({"0": state(), "1": state(10)}, 100, 110, 1, 2)
                w.sample(FakeSim().states(), 200, 210, 3, 4)
                self.assertEqual(w.counts, {"a": 2, "b": 1})
                self.assertEqual(w.missing, {"a": 0, "b": 1})
                with self.assertRaisesRegex(ValueError, "clock"):
                    w.sample(FakeSim().states(), 150, 160, 5, 6)
            finally:
                w.close()

    def test_existing_conflict_rejected_before_spawn(self):
        sim = FakeSim()
        cfg = config()
        cfg["vehicles"][0]["spawn"] = {"model": "G80"}
        with self.assertRaisesRegex(ValueError, "already exists"):
            M.prepare_vehicles(sim, cfg, [])
        self.assertFalse(sim.calls)

    def test_spawn_five_npcs_and_owned_cleanup(self):
        sim = FakeSim()
        cfg = config()
        cfg["vehicles"] = [{"actor_id": f"npc-{i}", "gt_object_id": f"gt-{i}",
            "spawn": {"model": "G80", "mode": "npc", "speed_kph": 20,
                      "position": [i * 10, 0, 0], "rotation": [0, 0, 0]}} for i in range(5)]
        with tempfile.TemporaryDirectory() as td:
            meta = M.run(sim, cfg, Path(td) / "run", 0.01, 100)
        self.assertEqual(meta["status"], "gt_complete")
        self.assertEqual(len(meta["object_samples"]), 5)
        self.assertEqual(set(sim.actors), {"0", "1", "2"})
        spawns = [p for m, p in sim.calls if m.endswith("SpawnVehicle")]
        self.assertEqual(len(spawns), 5)
        self.assertTrue(all(not p["multi_ego"] and p["velocity"] == 20 for p in spawns))

    def test_ego_disappears_and_empty_vectors(self):
        origin = {"transform": {"location": {}, "rotation": {}}, "global_velocity": {}}
        self.assertEqual(M.make_row(100, "a", origin, origin)[2:9], [0] * 7)
        with tempfile.TemporaryDirectory() as td:
            writer = M.GTWriter(Path(td), config())
            try:
                with self.assertRaisesRegex(ValueError, "ego disappeared"):
                    writer.sample({"1": state()}, 100, 110, 1, 2)
            finally:
                writer.close()

    def test_partial_spawn_failure_cleans_only_owned(self):
        sim = FakeSim()
        sim.fail_activation = True
        cfg = config()
        cfg["vehicles"].append({"actor_id": "new", "gt_object_id": "c",
            "spawn": {"model": "G80", "mode": "stationary", "position": [30, 0, 0], "rotation": [0, 0, 0]}})
        with tempfile.TemporaryDirectory() as td:
            meta = M.run(sim, cfg, Path(td) / "run", 0.01, 100)
            self.assertEqual(meta["status"], "failed")
            self.assertEqual(set(sim.actors), {"0", "1", "2"})
            self.assertEqual(meta["spawned_ids"], ["new"])

    def test_run_and_no_overwrite(self):
        with tempfile.TemporaryDirectory() as td:
            out = Path(td) / "run"
            sim = FakeSim()
            meta = M.run(sim, config(), out, 0.01, 100)
            self.assertEqual(meta["status"], "gt_complete")
            self.assertIn("gt_objects.csv", meta["files"])
            self.assertTrue(all(meta["object_samples"].values()))
            self.assertFalse(any(m.endswith("DestroyActor") for m, _ in sim.calls))
            with self.assertRaises(FileExistsError):
                M.run(sim, config(), out, 0.01, 100)


if __name__ == "__main__":
    unittest.main()
