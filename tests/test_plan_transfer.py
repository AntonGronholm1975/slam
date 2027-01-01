#!/usr/bin/env python3
"""Regression tests for map transfer."""
import io
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
import unittest


SLAM = sys.argv.pop(1)
NO_RENAME = sys.argv.pop(1)


class PlanTransferTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.path = Path(self.temporary.name)

    def archive(self, engine, files):
        archive = self.path / "map.tar.gz"
        manifest = {
            "format_version": 1, "engine": engine, "sensor_mode": "mono",
            "camera": {"model": "pinhole", "width": 4, "height": 4, "fps": 30,
                       "fx": 100, "fy": 100, "cx": 2, "cy": 2, "distortion": []},
            "marks": [],
        }
        entries = {
            "manifest.json": json.dumps(manifest).encode(),
            "keyframes.json": b"[]",
            "points.ply": (b"ply\nformat ascii 1.0\nelement vertex 0\n"
                           b"property double x\nproperty double y\nproperty double z\nend_header\n"),
            **files,
        }
        with tarfile.open(archive, "w:gz") as tar:
            for name, data in entries.items():
                entry = tarfile.TarInfo(name)
                entry.size = len(data)
                tar.addfile(entry, io.BytesIO(data))
        return archive

    def run_import(self, archive, out, env=None):
        return subprocess.run([SLAM, "import", "--in", str(archive), "--out", str(out)],
                              text=True, capture_output=True, env=env)

    def run_export(self, source, out, env=None):
        return subprocess.run([SLAM, "export", "--map", str(source), "--out", str(out)],
                              text=True, capture_output=True, env=env)

    def test_export_rejects_destinations_inside_map(self):
        archive = self.archive("other", {"engine/data": b"data"})
        source = self.path / "map"
        with tarfile.open(archive, "r:gz") as tar:
            tar.extractall(source)
        alias = self.path / "alias"
        alias.symlink_to(source, target_is_directory=True)
        for out in (source / "archive.tar.gz", source / "new/archive.tar.gz",
                    alias / "new/archive.tar.gz"):
            result = self.run_export(source, out)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("outside the map", result.stderr)
            self.assertFalse(out.exists())
        self.assertFalse((source / "new").exists())
        self.assertFalse(any(p.name.startswith(".slam-") for p in source.iterdir()))
        sibling = self.path / "map-sibling" / "archive.tar.gz"
        result = self.run_export(source, sibling)
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_export_holds_map_lock_during_archive_creation(self):
        archive = self.archive("other", {"engine/data": b"data"})
        source = self.path / "map"
        with tarfile.open(archive, "r:gz") as tar:
            tar.extractall(source)
        bindir = self.path / "bin"
        bindir.mkdir()
        wrapper = bindir / "tar"
        wrapper.write_text('#!/bin/sh\n'
                           'flock -n -x -E 42 "$MAP" -c true\n'
                           '[ "$?" -eq 42 ] || exit 1\n'
                           'exec /usr/bin/tar "$@"\n')
        wrapper.chmod(0o755)
        env = dict(os.environ, PATH=f"{bindir}:{os.environ['PATH']}", MAP=str(source))
        out = self.path / "export.tar.gz"
        result = self.run_export(source, out, env)
        self.assertEqual(result.returncode, 0, result.stderr)
        with tarfile.open(out, "r:gz") as tar:
            self.assertEqual(tar.extractfile("./engine/data").read(), b"data")

    def test_nested_engine_data_and_orb_atlas(self):
        out = self.path / "out"
        archive = self.archive("other", {"engine/nested/data": b"data"})
        result = self.run_import(archive, out)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual((out / "engine/nested/data").read_bytes(), b"data")
        for files in ({}, {"engine/nested/data": b"data"}, {"engine/atlas.osa": b""}):
            archive = self.archive("orbslam3", files)
            result = self.run_import(archive, self.path / "rejected")
            self.assertNotEqual(result.returncode, 0)
            self.assertFalse((self.path / "rejected").exists())
        archive = self.archive("orbslam3", {"engine/atlas.osa": b"atlas"})
        result = self.run_import(archive, self.path / "orb")
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_dangling_destination_is_not_replaced(self):
        archive = self.archive("other", {"engine/data": b"data"})
        out = self.path / "out"
        out.symlink_to(self.path / "missing")
        result = self.run_import(archive, out)
        self.assertNotEqual(result.returncode, 0)
        self.assertTrue(out.is_symlink())

    def test_publication_fails_closed_without_atomic_rename(self):
        archive = self.archive("other", {"engine/data": b"data"})
        env = dict(os.environ, LD_PRELOAD=NO_RENAME)
        out = self.path / "out"
        result = self.run_import(archive, out, env)
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse(out.exists())
        self.assertTrue(archive.exists())

        with tarfile.open(archive, "r:gz") as tar:
            tar.extractall(self.path / "map")
        destination = self.path / "export.tar.gz"
        result = subprocess.run([SLAM, "export", "--map", str(self.path / "map"),
                                 "--out", str(destination)],
                                text=True, capture_output=True, env=env)
        self.assertNotEqual(result.returncode, 0)
        self.assertFalse(destination.exists())
        self.assertTrue((self.path / "map/manifest.json").exists())

    def test_archive_replacement_after_listing_does_not_change_extraction(self):
        archive = self.archive("other", {"engine/data": b"original"})
        replacement = self.path / "replacement.tar.gz"
        archive.rename(replacement)
        self.archive("other", {"engine/data": b"replacement"})
        original = self.path / "original.tar.gz"
        replacement.rename(original)
        bindir = self.path / "bin"
        bindir.mkdir()
        wrapper = bindir / "tar"
        wrapper.write_text('#!/bin/sh\n'
                           'if [ "$1" = "--list" ]; then cp "$REPLACEMENT" "$INPUT"; fi\n'
                           'exec /usr/bin/tar "$@"\n')
        wrapper.chmod(0o755)
        env = dict(os.environ, PATH=f"{bindir}:{os.environ['PATH']}",
                   INPUT=str(original), REPLACEMENT=str(archive))
        out = self.path / "out"
        result = self.run_import(original, out, env)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual((out / "engine/data").read_bytes(), b"original")


if __name__ == "__main__":
    unittest.main()
