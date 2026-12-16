from __future__ import annotations

import subprocess
import sys
import unittest
from pathlib import Path


TOOLS_DIR = Path(__file__).resolve().parents[2] / "tools"


class ToolCommandHelpTest(unittest.TestCase):
    def test_every_command_exposes_help(self) -> None:
        commands = {
            Path("morai-sensor-tester/morai_sensor_tool.py"): ("probe", "record", "inspect"),
            Path("morai-camera-tester/morai_camera_tool.py"): ("yolo", "capture"),
            Path("morai-fusion-tester/morai_fusion_tool.py"): ("overlay", "fuse", "video"),
        }

        for tool_path, subcommands in commands.items():
            for subcommand in subcommands:
                with self.subTest(tool=tool_path.name, command=subcommand):
                    result = subprocess.run(
                        [sys.executable, str(TOOLS_DIR / tool_path), subcommand, "--help"],
                        capture_output=True,
                        check=False,
                        text=True,
                    )

                    self.assertEqual(result.returncode, 0, result.stderr)
                    self.assertIn("usage:", result.stdout)


if __name__ == "__main__":
    unittest.main()
