"""Pure helper tests; no panel or simulator connection required."""
from pathlib import Path
import os
import unittest
from unittest.mock import patch

import run_multi_vehicle_sidecar as M


class Tests(unittest.TestCase):
    def test_explicit_target_is_not_changed(self):
        self.assertEqual(M.target_candidates("192.0.2.1:7789"), ["192.0.2.1:7789"])

    def test_auto_target_keeps_environment_first_and_deduplicates(self):
        with patch.dict(os.environ, {"MORAI_GRPC_TARGET": "192.0.2.2:7789"}, clear=False):
            targets = M.target_candidates("auto")
        self.assertEqual(targets[0], "192.0.2.2:7789")
        self.assertEqual(len(targets), len(set(targets)))
        self.assertIn("127.0.0.1:7789", targets)

    @unittest.skipUnless(os.name == "nt", "Windows path conversion")
    def test_converts_wsl_run_path_on_windows(self):
        path = M.local_run_path("/mnt/c/Users/SSAFY/project/ros2/runs/run-01")
        self.assertEqual(path, Path("C:/Users/SSAFY/project/ros2/runs/run-01"))


if __name__ == "__main__":
    unittest.main()
