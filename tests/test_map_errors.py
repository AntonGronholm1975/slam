#!/usr/bin/env python3
"""Tests of how `slam map` ends after an error, with the fake engine.

Usage: test_map_errors.py SLAM_PROGRAM FAKE_ENGINE_LIBRARY
"""
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

PROGRAM, ENGINE = sys.argv[1], sys.argv[2]


class MapErrorTest(unittest.TestCase):
    def test_stops_the_engine(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            (directory / "rgb").mkdir()
            camera = {"width": 64, "height": 48, "fx": 50, "fy": 50, "cx": 32, "cy": 24}
            (directory / "camera.json").write_text(json.dumps(camera))
            # Black images are never tracked, so mapping fails after the engine has started.
            (directory / "rgb" / "0.ppm").write_bytes(b"P6 64 48 255\n" + bytes(64 * 48 * 3))
            (directory / "rgb.txt").write_text("0.0 rgb/0.ppm\n")
            stopped = directory / "stopped"

            result = subprocess.run(
                [PROGRAM, "map", "--engine", ENGINE, "--calib", directory / "camera.json",
                 "--dataset", directory, "--out", directory / "map", "--fast", "--no-preview"],
                env={**os.environ, "SLAM_FAKE_STOPPED": str(stopped)}, capture_output=True,
                text=True, stdin=subprocess.DEVNULL, timeout=60)

            self.assertEqual(result.returncode, 1, result.stderr)
            self.assertIn("tracking never started", result.stderr)
            self.assertTrue(stopped.exists())
            self.assertFalse((directory / "map").exists())


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1])
