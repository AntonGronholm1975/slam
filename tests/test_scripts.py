#!/usr/bin/env python3
"""Regression tests for the standalone dataset and evaluation scripts."""
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
DOWNLOAD = ROOT / "scripts" / "download_dataset.sh"
EVALUATE = ROOT / "scripts" / "evaluate_ate.py"

try:
    import numpy  # noqa: F401
except ImportError:
    numpy = None


class ScriptTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(dir=Path.cwd())
        self.addCleanup(self.temporary.cleanup)
        self.path = Path(self.temporary.name)

    def archive(self, name):
        archive = self.path / "sequence.tgz"
        with tarfile.open(archive, "w:gz") as tar:
            data = b"dataset"
            entry = tarfile.TarInfo(f"{name}/sample.txt")
            entry.size = len(data)
            tar.addfile(entry, io.BytesIO(data))
        return archive

    def download(self, archive, exit_code=0):
        binary = self.path / "bin"
        binary.mkdir(exist_ok=True)
        curl = binary / "curl"
        curl.write_text('#!/bin/sh\ncat "$ARCHIVE"\nexit "$CURL_EXIT"\n')
        curl.chmod(0o755)
        env = dict(os.environ, PATH=f"{binary}:{os.environ['PATH']}",
                   ARCHIVE=str(archive), CURL_EXIT=str(exit_code))
        return subprocess.run([str(DOWNLOAD), "freiburg1_xyz", str(self.path / "data")],
                              env=env, text=True, capture_output=True)

    def test_failed_download_is_cleaned_and_can_be_retried(self):
        archive = self.archive("rgbd_dataset_freiburg1_xyz")
        failed = self.download(archive, exit_code=22)
        self.assertNotEqual(failed.returncode, 0)
        self.assertEqual(list((self.path / "data").iterdir()), [])
        succeeded = self.download(archive)
        self.assertEqual(succeeded.returncode, 0, succeeded.stderr)
        target = self.path / "data" / "rgbd_dataset_freiburg1_xyz"
        self.assertEqual((target / "sample.txt").read_text(), "dataset")
        self.assertEqual(succeeded.stdout.strip(), str(target))
        self.assertEqual(list((self.path / "data").iterdir()), [target])

    def test_missing_expected_directory_is_not_published(self):
        result = self.download(self.archive("wrong_sequence"))
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("archive does not contain", result.stderr)
        self.assertEqual(list((self.path / "data").iterdir()), [])

    def test_corrupt_archive_is_not_published(self):
        archive = self.archive("rgbd_dataset_freiburg1_xyz")
        archive.write_bytes(archive.read_bytes()[:-10])
        result = self.download(archive)
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual(list((self.path / "data").iterdir()), [])

    @unittest.skipIf(numpy is None, "numpy is not installed")
    def test_rmse_and_threshold_must_be_finite(self):
        keyframes = [{"time_ns": i * 1_000_000_000, "position": [0, 0, 0]}
                     for i in range(3)]
        (self.path / "keyframes.json").write_text(json.dumps(keyframes))
        truth = self.path / "groundtruth.txt"
        truth.write_text("0 0 0 0\n1 1 0 0\n2 0 1 0\n")

        def evaluate(*args):
            return subprocess.run([sys.executable, str(EVALUATE), str(self.path), str(truth), *args],
                                  text=True, capture_output=True)

        for args in ((), ("--max-rmse", "1")):
            result = evaluate(*args)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("non-finite RMSE", result.stderr)
            self.assertNotIn("rmse_m=", result.stdout)
        for threshold in ("nan", "inf", "-inf"):
            result = evaluate("--max-rmse=" + threshold)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("--max-rmse must be finite", result.stderr)
        result = evaluate("--fixed-scale", "--max-rmse", "1")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("rmse_m=", result.stdout)
        result = evaluate("--fixed-scale", "--max-rmse", "0")
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("error above", result.stderr)


if __name__ == "__main__":
    unittest.main()
