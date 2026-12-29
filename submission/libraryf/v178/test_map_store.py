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
from route_guard import check_height, coverage, height_advisory


class RegistryTest(unittest.TestCase):
    def setUp(self):
        context = tempfile.TemporaryDirectory()
        self.addCleanup(context.cleanup)
        self.tmp = Path(context.name).resolve()
        self.registry = self.tmp / "site"
        self.old = self.fixture("old")
        self.new = self.fixture("new")
        self.assertEqual(operate(self.registry, "promote", self.old), self.old / "map")

    def write_poses(self, run, bend=0., arch=0.):
        folder = run / "map"
        with (folder / "places.bin").open("wb") as f:
            f.write(struct.pack("<8sIIIQ", b"LLMPLACE", 1, 0x01020304, 16, 0))
            for i in range(16):
                f.write(struct.pack("<7d", i, bend if i == 8 else 0.,
                                    arch if 4 <= i < 12 else 0., 0., 0., 0., 1.))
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
                    source=dict(revision="v1.78.0-rc1", commit="runtime-sha256-" + digest(runtime)))
        (run / "run.json").write_text(json.dumps(data))
        (run / "summary.json").write_text(json.dumps(dict(input_counts=[12, 135], received=[12, 135],
                    worker=[12, 135], evicted=[0, 0], overflow_events=0, zero_matches=0)))
        (run / "mapped.sha").write_text("a" * 64 + "  /install/liblightning.libs.so\n")
        (run.parent / "lib.sha256").write_bytes((run / "mapped.sha").read_bytes())
        self.write_poses(run)
        with gzip.open(run / "details.gz", "wt") as f:
            for i in range(16):
                f.write(f"create kf {i}, export time: {1000+i}.0\n")
                f.write(f"Gravity odometry {1000+i}.0 0 0 0 0 0 0 1 0 0 1\n")
            f.write("Wide coast 0 lidar gaps 0 elapsed 20\n")
            f.write("Integrity arc 30 chord 0 gravity 0 missing 0 duration 20 verified_dz 0 tilt_delta 0\n")
            f.write(f"map saved: {folder}\n")
        return run

    def test_keyframe_coverage_without_a_reference(self):
        path = self.new / "details.gz"
        self.assertEqual(coverage([[0,0,0,0], [30,0,0,0]], path)["continuity"], "no_alert")
        text = gzip.decompress(path.read_bytes())
        # An otherwise valid, level map. Both time streams have the same hole.
        for i in reversed(range(16)):
            stamp = 1000 + 12*i + (9 if i >= 8 else 0)
            text = text.replace(f"{1000+i}.0".encode(), f"{stamp}.0".encode())
        text = b"History hold 1105 gap 20.5 coverage 0.90\n" + text
        path.write_bytes(gzip.compress(text.replace(b"duration 20", b"duration 189")
                                          .replace(b"elapsed 20", b"elapsed 189")))
        self.assertEqual(coverage([[0,0,0,0], [30,0,0,0]], path)["continuity"], "no_alert")
        self.assertEqual(coverage([[1084,0,0,0], [1105,0,0,0]], path)["continuity"], "review")
        reg = self.tmp / "fresh"
        for folder in (reg, self.registry):
            with self.assertRaisesRegex(ValueError, "unobserved keyframe"):
                operate(folder, "promote", self.new)
        self.assertFalse((reg / "state.json").exists())
        self.assertEqual(operate(self.registry, "current"), self.old / "map")

    def test_short_recovery_before_save(self):
        path = self.new / "details.gz"
        text = gzip.decompress(path.read_bytes())
        for i in reversed(range(16)):
            stamp = 1000 + 7*i if i < 8 else 1056 + i-8
            text = text.replace(f"{1000+i}.0".encode(), f"{stamp}.0".encode())
        text = text.replace(b"duration 20", b"duration 63").replace(b"elapsed 20", b"elapsed 63")
        path.write_bytes(gzip.compress(b"History hold 1056 gap 7\n" + text))
        for folder in (self.tmp / "unregistered", self.registry):
            with self.assertRaisesRegex(ValueError, "unobserved keyframe"):
                operate(folder, "promote", self.new)
        self.assertEqual(operate(self.registry, "current"), self.old / "map")
        self.assertFalse((self.tmp / "unregistered/state.json").exists())

    def test_revalidate_legacy_registry_on_read_and_rollback(self):
        # Model an earlier registry whose files are intact but predate the
        # post-outage observation requirement. Do not edit a published file.
        legacy = self.tmp / "legacy"
        path = self.new / "details.gz"
        path.write_bytes(gzip.compress(b"History hold 1010 gap 7\n" +
                                       gzip.decompress(path.read_bytes())))
        with patch("route_guard.coverage", return_value={"continuity": "no_alert"}):
            operate(legacy, "promote", self.new)
            operate(legacy, "promote", self.old)
            operate(self.registry, "promote", self.new)
        for root, action in ((self.registry, "current"), (legacy, "rollback")):
            before = (root / "state.json").read_bytes()
            with self.assertRaisesRegex(ValueError, "unobserved keyframe"):
                operate(root, action)
            self.assertEqual((root / "state.json").read_bytes(), before)
        self.assertEqual(operate(legacy, "current"), self.old / "map")
        self.assertEqual(operate(self.registry, "rollback"), self.old / "map")

    def test_recovery_epochs_are_independent(self):
        path = self.new / "details.gz"
        def timeline(*times):
            return [[t, 0, 0, 0] for t in times]
        path.write_bytes(gzip.compress(b"History hold 10 gap 6\n"))
        a = coverage(timeline(2, 4, 10, 27.9), path)
        self.assertEqual(a["continuity"], "review")
        self.assertEqual(coverage(timeline(4, 10, 28), path)["continuity"], "no_alert")
        self.assertEqual(coverage(timeline(2, 4), path)["min_followup_ratio"], 0.)
        path.write_bytes(gzip.compress(b"History hold 10 gap 6\nHistory hold 28 gap 7\n"))
        a = coverage(timeline(4, 10, 19, 28, 54), path)
        self.assertEqual(a["min_followup_ratio"], 1.5)
        self.assertEqual(a["continuity"], "review")
        self.assertEqual(coverage(timeline(60, 89), path)["continuity"], "no_alert")

    def test_first_and_replacement_endpoint_after_loss(self):
        log = self.new / "details.gz"
        original = gzip.decompress(log.read_bytes()).decode().replace("missing 0", "missing 5")
        for sign in (-1, 1):
            text = original
            for i in range(16):
                key = f"Gravity odometry {1000+i}.0 0 0 "
                text = text.replace(key + "0 ", key + str(sign * i * .21) + " ")
            log.write_bytes(gzip.compress(text.encode()))
            for registry in (self.tmp / "empty", self.registry):
                with self.assertRaisesRegex(ValueError, "endpoint height"):
                    operate(registry, "promote", self.new)
            self.assertEqual(operate(self.registry, "current"), self.old / "map")

    def test_first_and_replacement_arch(self):
        self.write_poses(self.new, arch=2.1)
        empty = self.tmp / "empty"
        for registry in (empty, self.registry):
            with self.assertRaisesRegex(ValueError, "interior height"):
                operate(registry, "promote", self.new)
        self.assertFalse((empty / "state.json").exists())
        self.assertEqual(operate(self.registry, "current"), self.old / "map")

    def test_shared_stairs_slope_and_linear_offset(self):
        levels = [(i, i // 4 + .25 * i) for i in range(40)]
        route = [[i, i, 0., z + 3. - .125 * i] for i, z in levels]
        self.assertAlmostEqual(check_height(route, levels)["peak_m"], 0.)
        for i in range(4, 10):
            route[i][3] += 2.
        self.assertEqual(check_height(route, levels)["decision"], "no_alert")
        for i in range(4, 10):
            route[i][3] += .01
        self.assertEqual(check_height(route, levels)["decision"], "review")

    def test_height_advisory_is_independent_of_packet_loss(self):
        shape = dict(above_2m=False, p95_m=1., endpoint_limit_m=10., drift_m=-10.)
        self.assertIsNone(height_advisory(shape))
        for drift in (-10.1, 10.1):
            self.assertIn("check floor levels", height_advisory(dict(shape, drift_m=drift)))
        warning = height_advisory(dict(shape, above_2m=True, p95_m=2.2, drift_m=0.))
        self.assertIn("p95=2.200", warning)

    def test_missing_duplicate_nonfinite_and_sparse_height(self):
        levels = [(i, 0.) for i in range(16)]
        route = [[i, i, 0., z] for i, z in levels]
        for bad in (levels[:-1], levels[:4]+levels[5:], levels[:4]+levels[3:],
                    levels+[(16, float("nan"))], []):
            with self.assertRaises(ValueError):
                check_height(route, bad)
        with self.assertRaises(ValueError):
            check_height(route[:5]+route[9:], levels)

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
            raw = raw.replace(f"odometry {1000+i}.0 ".encode(), f"odometry {1000+i}.1 ".encode())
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

    def test_empty_registry_checks_severe_loss_before_promotion(self):
        path = self.new / "details.gz"
        raw = gzip.decompress(path.read_bytes())
        reg = self.registry.parent / "empty-registry"
        for chord, gravity, verified, tilt, error in [
                (3.2, 0, 3.4, 0, "coupled deformation"),
                (2.2, -3.5, 2.2, .06, "unresolved tilt")]:
            change = raw.replace(b"arc 30 chord 0 gravity 0 missing 0 duration 20 verified_dz 0 tilt_delta 0",
                                 (f"arc 200 chord {chord} gravity {gravity} missing 6 duration 20 "
                                  f"verified_dz {verified} tilt_delta {tilt}").encode())
            path.write_bytes(gzip.compress(change))
            with self.assertRaisesRegex(ValueError, error):
                operate(reg, "promote", self.new)
            self.assertFalse((reg / "state.json").exists())

    def test_vertical_change_alone_is_not_a_failure(self):
        path = self.new / "details.gz"
        raw = gzip.decompress(path.read_bytes()).replace(b"missing 0", b"missing 6")
        path.write_bytes(gzip.compress(raw.replace(b"verified_dz 0", b"verified_dz 4")))
        reg = self.registry.parent / "empty-registry"
        operate(reg, "promote", self.new)
        self.assertEqual(operate(reg, "current"), self.new / "map")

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
