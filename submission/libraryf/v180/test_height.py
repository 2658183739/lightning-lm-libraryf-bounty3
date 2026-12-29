#!/usr/bin/env python3
"""Counterexamples for the two-frame audit. No ROS or bag required."""
import gzip
from math import sqrt
from pathlib import Path
import tempfile
import unittest
from inspect_height import logged, project, rotate


class HeightTest(unittest.TestCase):
    def setUp(self):
        self.pose = (0., 0., 0., 1.)
        self.route = [[10. + k, 3., -1., 50. + k] for k in range(20)]
        self.rotations = [self.pose] * 20
        self.levels = [(t, z - 5., (0., 0., 1.), 0) for t, _, _, z in self.route]

    def audit(self):
        return project(self.route, self.rotations, self.levels)

    def test_world_rotated_per_step(self):
        # The same physical motion in two tilted map bases at nonzero origin.
        q = (0., sqrt(.5), 0., sqrt(.5))
        for k, row in enumerate(self.route):
            row[1:] = [3. + min(k, 10), -1., 50. + max(k-10, 0)]
            if k <= 10:
                self.rotations[k] = q
        r = self.audit()
        self.assertAlmostEqual(r["native_peak_m"], 10.)
        self.assertAlmostEqual(r["gravity_peak_m"], 0.)
        self.assertEqual(r["frame_decision"], "no_alert")
        self.assertAlmostEqual(rotate(q, (1., 0., 0.), inverse=True)[2], 1.)

    def test_vertical_warp(self):
        for k, row in enumerate(self.route):
            row[3] += 6. * (1. - abs(k-10) / 5.) if 5 <= k <= 15 else 0.
        r = self.audit()
        self.assertAlmostEqual(r["gravity_drift_m"], 0.)
        self.assertEqual(r["frame_decision"], "review")

    def test_transfer_omits_only_the_unknown_step(self):
        self.route[1][3] += 1.
        for k in range(8, 20):
            self.route[k][3] += 70.
            t, h, up, _ = self.levels[k]
            self.levels[k] = t, h + 10., up, 1
        r = self.audit()
        self.assertEqual(r["transfers"], 1)
        self.assertAlmostEqual(r["excluded_chords_m"], 71.)
        self.assertAlmostEqual(r["gravity_peak_m"], 1.)
        self.assertAlmostEqual(r["vertical_map_m"], 18.)
        self.assertAlmostEqual(r["gravity_drift_m"], 0.)

    def test_missing_or_invalid(self):
        self.rotations[4] = (0., 0., 0., 0.)
        with self.assertRaises(ValueError):
            self.audit()
        self.rotations[4] = self.pose
        del self.levels[5]
        with self.assertRaises(ValueError):
            self.audit()

    def test_invalid_log(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "input.gz"
            row = "Gravity odometry 10 1 2 3 0 0 0 1 1 0 0 1\n"
            for text in (row * 2, row + "Level transfer 11 1\n",
                         "Level transfer 9 1\n" + row, row.replace("10", "nan")):
                with gzip.open(p, "wt") as stream:
                    stream.write(text)
                with self.assertRaises(ValueError):
                    list(logged(p, []))


if __name__ == "__main__":
    unittest.main()
