#!/usr/bin/env python3
"""Fail-closed publication and recovery tests. All maps here are synthetic fixtures."""
from pathlib import Path
import gzip
import json
import struct
import tempfile
import unittest
from unittest.mock import patch

from map_store import HERE, digest, handoff_fraction, operate


class RegistryTest(unittest.TestCase):
    def setUp(self):
        context = tempfile.TemporaryDirectory()
        self.addCleanup(context.cleanup)
        self.tmp = Path(context.name).resolve()
        self.registry = self.tmp / "site"
        self.old = self.fixture("old")
        self.new = self.fixture("new")
        self.assertEqual(operate(self.registry, "promote", self.old), self.old / "map")

    def write_poses(self, run, bend=0.):
        folder = run / "map"
        with (folder / "places.bin").open("wb") as f:
            f.write(struct.pack("<8sIIIQ", b"LLMPLACE", 1, 0x01020304, 16, 0))
            for i in range(16):
                f.write(struct.pack("<7d", i, bend if i == 8 else 0., 0., 0., 0., 0., 1.))
                f.write(bytes(4800))
        (run / "output.sha").write_text("".join(digest(folder / f) + "  " + str(folder / f) + "\n"
                                                  for f in ("places.bin", "global.pcd")))

    def fixture(self, name):
        run = self.tmp / name
        folder = run / "map"
        folder.mkdir(parents=True)
        for filename in ("places.bin", "global.pcd", "4.pcd"):
            (folder / filename).write_text(name + filename)
        (folder / "index.txt").write_text("0 0 0\n4 -1 0 4.pcd\n#\n")
        runtime = run / "runtime.sha256"
        runtime.write_bytes((HERE / "runtime.sha256").read_bytes())
        data = dict(case="offline", exit=0, loop_closing=True, input_counts=[12, 135], original_sha256="b" * 64,
                    source=dict(revision="v1.76.0-rc1", commit="runtime-sha256-" + digest(runtime)))
        (run / "run.json").write_text(json.dumps(data))
        (run / "summary.json").write_text(json.dumps(dict(input_counts=[12, 135], received=[12, 135],
                    worker=[12, 135], evicted=[0, 0], overflow_events=0, zero_matches=0)))
        (run / "mapped.sha").write_text("a" * 64 + "  /install/liblightning.libs.so\n")
        (run.parent / "lib.sha256").write_bytes((run / "mapped.sha").read_bytes())
        self.write_poses(run)
        with gzip.open(run / "details.gz", "wt") as f:
            for i in range(16):
                f.write(f"create kf {i}, export time: {1000+i}.0\n")
            f.write("Wide coast 0 lidar gaps 0 elapsed 20\n")
            f.write("Integrity arc 30 chord 0 gravity 0 missing 0 duration 20 verified_dz 0 tilt_delta 0\n")
            f.write(f"map saved: {folder}\n")
        return run

    def test_mid_route_disagreement(self):
        self.write_poses(self.new, 2.1)
        with self.assertRaisesRegex(ValueError, "disagreement"):
            operate(self.registry, "promote", self.new)
        self.assertEqual(operate(self.registry, "current"), self.old / "map")

    def test_missing_quarter(self):
        path = self.new / "details.gz"
        raw = gzip.decompress(path.read_bytes())
        for i in range(4, 8):
            raw = raw.replace(f"{1000+i}.0\n".encode(), f"{1000+i}.1\n".encode())
        path.write_bytes(gzip.compress(raw))
        with self.assertRaisesRegex(ValueError, "insufficient"):
            operate(self.registry, "promote", self.new)
        self.assertEqual(operate(self.registry, "current"), self.old / "map")

    def test_pinned_reference_prevents_creep(self):
        self.write_poses(self.new, 1.2)
        operate(self.registry, "promote", self.new)
        third = self.fixture("third")
        self.write_poses(third, 2.4)
        with self.assertRaisesRegex(ValueError, "disagreement"):
            operate(self.registry, "promote", third)
        self.assertEqual(operate(self.registry, "current"), self.new / "map")
        self.assertEqual(operate(self.registry, "rollback"), self.old / "map")

    def test_bad_export_order(self):
        path = self.new / "details.gz"
        raw = gzip.decompress(path.read_bytes()).replace(b"kf 4,", b"kf 3,")
        path.write_bytes(gzip.compress(raw))
        with self.assertRaisesRegex(ValueError, "invalid export order"):
            operate(self.registry, "promote", self.new)
        self.assertEqual(operate(self.registry, "current"), self.old / "map")

    def test_tilt_and_chord_conflict_or_missing_proof(self):
        path = self.new / "details.gz"
        raw = gzip.decompress(path.read_bytes())
        for change, error in [(raw.replace(b" tilt_delta 0", b""), "incomplete integrity"),
                              (raw.replace(b"tilt_delta 0", b"tilt_delta nan"), "incomplete integrity"),
                              (raw.replace(b"tilt_delta 0", b"tilt_delta -.1"), "invalid tilt"),
                              (raw.replace(b"tilt_delta 0", b"tilt_delta .10")
                                  .replace(b"chord 0 gravity 0 missing 0", b"chord 2.2 gravity 0 missing 6"),
                               "tilt and deformation")]:
            path.write_bytes(gzip.compress(change))
            with self.assertRaisesRegex(ValueError, error):
                operate(self.registry, "promote", self.new)
            self.assertEqual(operate(self.registry, "current"), self.old / "map")

    def test_reject_runaway(self):
        path = self.new / "details.gz"
        raw = gzip.decompress(path.read_bytes())
        path.write_bytes(gzip.compress(raw.replace(b"arc 30 ", b"arc 68779.4 ")))
        with self.assertRaisesRegex(ValueError, "implausible motion"):
            operate(self.registry, "promote", self.new)
        self.assertEqual(operate(self.registry, "current"), self.old / "map")

    def test_joint_limit_does_not_replace_previous(self):
        path = self.new / "details.gz"
        raw = gzip.decompress(path.read_bytes())
        # 80% on each axis, within the individual budgets, beyond the joint one.
        alt = b"arc 50 chord 2 gravity -2.4 missing 5"
        path.write_bytes(gzip.compress(raw.replace(b"arc 30 chord 0 gravity 0 missing 0", alt)))
        with self.assertRaisesRegex(ValueError, "combined deformation"):
            operate(self.registry, "promote", self.new)
        self.assertEqual(operate(self.registry, "current"), self.old / "map")

    def test_joint_check_is_specific_to_degradation(self):
        self.assertIsNone(handoff_fraction(50, 2, 3, 3, 20))
        self.assertAlmostEqual(handoff_fraction(50, 1.5, 2.4, 4, 20), 1.)
        with self.assertRaises(ValueError):
            handoff_fraction(50, -1, 1, 4, 20)
        with self.assertRaises(ValueError):
            handoff_fraction(50, 2, float("nan"), 4, 20)

    def test_reject_other_recording(self):
        info = self.new / "run.json"
        data = json.loads(info.read_text())
        data["original_sha256"] = "c" * 64
        info.write_text(json.dumps(data))
        with self.assertRaisesRegex(ValueError, "different reference recording"):
            operate(self.registry, "promote", self.new)
        self.assertEqual(operate(self.registry, "current"), self.old / "map")

    def test_reject_different_loaded_library(self):
        (self.new / "mapped.sha").write_text("f" * 64 + "  /install/liblightning.libs.so\n")
        with self.assertRaisesRegex(ValueError, "loaded library"):
            operate(self.registry, "promote", self.new)
        self.assertEqual(operate(self.registry, "current"), self.old / "map")

    def test_publication_interrupted_before_rename(self):
        with patch("map_store.os.replace", side_effect=OSError("simulated interrupt")):
            with self.assertRaises(OSError):
                operate(self.registry, "promote", self.new)
        self.assertEqual(operate(self.registry, "current"), self.old / "map")
        self.assertEqual({f.name for f in self.registry.iterdir()}, {"state.json", ".lock"})

    def test_previous_tile_cannot_be_shared_with_candidate(self):
        tile = self.new / "map/4.pcd"
        tile.unlink()
        tile.hardlink_to(self.old / "map/4.pcd")
        with self.assertRaisesRegex(ValueError, "must not share"):
            operate(self.registry, "promote", self.new)
        self.assertEqual(operate(self.registry, "current"), self.old / "map")

    def test_missing_tile(self):
        (self.new / "map/4.pcd").unlink()
        with self.assertRaises(ValueError):
            operate(self.registry, "promote", self.new)
        self.assertEqual(operate(self.registry, "current"), self.old / "map")

    def test_quarantine(self):
        with gzip.open(self.new / "details.gz", "at") as f:
            f.write("Map export blocked by quarantine\n")
        with self.assertRaises(ValueError):
            operate(self.registry, "promote", self.new)
        self.assertEqual(operate(self.registry, "current"), self.old / "map")

    def test_can_recover_from_corrupt_active_and_cannot_repromote(self):
        operate(self.registry, "promote", self.new)
        tile = self.new / "map/4.pcd"
        before = tile.read_bytes()
        tile.write_bytes(b"wrong tile")
        with self.assertRaises(ValueError):
            operate(self.registry, "current")
        self.assertEqual(operate(self.registry, "rollback"), self.old / "map")
        tile.write_bytes(before)
        with self.assertRaises(ValueError):
            operate(self.registry, "promote", self.new)
        self.assertEqual(operate(self.registry, "current"), self.old / "map")

    def test_do_not_restore_invalid_previous(self):
        operate(self.registry, "promote", self.new)
        (self.old / "map/global.pcd").write_bytes(b"broken")
        with self.assertRaises(ValueError):
            operate(self.registry, "rollback")
        self.assertEqual(operate(self.registry, "current"), self.new / "map")


if __name__ == "__main__":
    unittest.main()
