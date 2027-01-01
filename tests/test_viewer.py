#!/usr/bin/env python3
"""Tests of the viewer options of the slam tool, with the fake engine.

Usage: test_viewer.py SLAM_PROGRAM FAKE_ENGINE_LIBRARY WITH_VIEWER(ON|OFF)
"""
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

PROGRAM, ENGINE, WITH_VIEWER = sys.argv[1], sys.argv[2], sys.argv[3].upper() in ("ON", "TRUE", "1")


class ViewerTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.dir = Path(self.temporary.name)
        (self.dir / "rgb").mkdir()
        # Distorted, so that the images are undistorted for the viewer.
        camera = {"width": 64, "height": 48, "fx": 50, "fy": 50, "cx": 32, "cy": 24,
                  "distortion": [0.1, 0.0, 0.0, 0.0]}
        (self.dir / "camera.json").write_text(json.dumps(camera))
        lines = []
        for i in range(30):
            (self.dir / "rgb" / f"{i}.ppm").write_bytes(b"P6 64 48 255\n" + bytes([100]) * 64 * 48 * 3)
            lines.append(f"{i * 0.1:.3f} rgb/{i}.ppm\n")
        (self.dir / "rgb.txt").write_text("".join(lines))

    def tearDown(self):
        self.temporary.cleanup()

    def slam(self, *arguments):
        return subprocess.run([PROGRAM, *map(str, arguments)], capture_output=True, text=True,
                              stdin=subprocess.DEVNULL, timeout=60)

    def make_map(self, *options):
        return self.slam("map", "--engine", ENGINE, "--calib", self.dir / "camera.json", "--dataset",
                         self.dir, "--out", self.dir / "map", "--fast", "--no-preview",
                         "--mark-at", "1:door", *options)

    @unittest.skipIf(WITH_VIEWER, "built with the viewer")
    def test_says_that_there_is_no_viewer(self):
        result = self.make_map("--view")
        self.assertEqual(result.returncode, 1)
        self.assertIn("SLAM_BUILD_VIEWER", result.stderr)
        self.assertFalse((self.dir / "map").exists())

    @unittest.skipUnless(WITH_VIEWER, "built without the viewer")
    def test_saves_what_the_commands_show(self):
        commands = {
            "map": lambda file: self.make_map("--view-save", file),
            "localize": lambda file: self.slam(
                "localize", "--map", self.dir / "map", "--engine", ENGINE, "--dataset", self.dir,
                "--fast", "--no-preview", "--view-save", file),
            "show": lambda file: self.slam("show", "--map", self.dir / "map", "--view-save", file),
        }
        for name, command in commands.items():
            file = self.dir / f"{name}.rrd"
            result = command(file)
            self.assertEqual(result.returncode, 0, name + ": " + result.stderr)
            self.assertGreater(file.stat().st_size, 500, name)

    @unittest.skipUnless(WITH_VIEWER, "built without the viewer")
    def test_accepts_only_one_destination(self):
        result = self.make_map("--view", "--view-save", self.dir / "x.rrd")
        self.assertEqual(result.returncode, 1)
        self.assertIn("only one", result.stderr)


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1])
