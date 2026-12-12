"""Regression tests for the published v1.9 evidence. No ROS installation needed."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest

from verify import HERE, load, report, verify


class EvidenceTest(unittest.TestCase):
    def test_published(self):
        with contextlib.redirect_stdout(io.StringIO()) as output:
            report(HERE)
        self.assertEqual(output.getvalue(), (HERE / "comparison.md").read_text(encoding="utf-8"))
        with contextlib.redirect_stdout(io.StringIO()) as output:
            verify(HERE)
        self.assertIn("Complete vs PR #6: 106 lower", output.getvalue())
        self.assertIn("Localization vs PR #6: 106 lower", output.getvalue())
        self.assertIn("Localization recovered 14/14", output.getvalue())

    def test_inconsistent_evidence(self):
        pr6 = load(HERE.parent / "v14/joint.json")["runs"]["pr6"]
        changes = [
            ("motion19.json", ("rotation_deg", "max"), 13.35, "Tracking excursion"),
            ("motion19.json", ("translation_m", "max"), .295, "Tracking excursion"),
            ("motion19.json", ("rotation_deg", "p99"), float("nan"), "Invalid motion statistics"),
            ("sensitivity.json", ("dense", "sha256"), "0" * 64, "Wrong map in bin audit"),
            ("sensitivity.json", ("uniform", "walls", "east", 1, "origin_offset_m"), -.3, "Invalid bin audit"),
            ("sensitivity.json", ("pr6", "walls", "east", 0, "rms_m"), .50, "Mismatched wall RMS"),
            ("layers.json", ("original_points_preserved",), 0, "Inconsistent uniform"),
            ("layers.json", ("added_fine_voxels",), 0, "Inconsistent uniform"),
            ("layers.json", ("dense_native", "walls", "west", "in_sample_rms_m"), .50, "Mismatched wall RMS"),
            ("ref19.json", ("runs", "ref19", "native", "corner_max_deg"), .6, "Regression against v1.7"),
            ("layers.json", ("dense_native", "walls", "east", "supported"), False, "Unsupported wall"),
            ("layers.json", ("dense_native", "corner_max_deg"), float("nan"), "Invalid dense control"),
            ("layers.json", ("trajectory_sha256", 1), "0" * 64, "Repeated localization"),
            ("layers.json", ("retained_metre_cells",), 0, "Incomplete coverage"),
            ("layers.json", ("retained_near_ground",), 0, "Incomplete coverage"),
            ("ref19.json", ("runs", "ref19", "native", "corner_max_deg"),
             pr6["native"]["corner_max_deg"], "Tied or higher"),
            ("ref19-win.json", ("-1.5", "all", "ref19", "p50_m"), .1, "Tied or higher"),
            ("ref19-win.json", ("-1.5", "all", "pr6", "p50_m"), .1, "Reference changed"),
            ("ref19-win.json", ("-1.5", "support"), [], "Pairs or support"),
            ("ref19-audit.json", ("accepted",), 190, "Late scan recovery changed"),
            ("loc19.json", ("dr_fallback_events",), 1, "Incomplete localization"),
            ("motion19.json", ("odom_sha256",), "0" * 64, "Odometry changed"),
            ("ref19.json", ("runs", "ref19", "raw", "walls", "east", "in_sample_rms_m"),
             float("nan"), "Invalid value"),
            ("half19-audit.json", ("odom_updates",), 5450, "Mapping or index"),
        ]
        with tempfile.TemporaryDirectory() as directory:
            work = Path(directory)
            for source in HERE.glob("*.json"):
                (work / source.name).write_bytes(source.read_bytes())
            for name, path, value, reason in changes:
                with self.subTest(name=name, path=path):
                    data = load(HERE / name)
                    obj = data
                    for key in path[:-1]:
                        obj = obj[key]
                    obj[path[-1]] = value
                    target = work / name
                    try:
                        target.write_text(json.dumps(data), encoding="utf-8")
                        with self.assertRaisesRegex(ValueError, reason), contextlib.redirect_stdout(io.StringIO()):
                            verify(work)
                    finally:
                        target.write_bytes((HERE / name).read_bytes())


if __name__ == "__main__":
    unittest.main()
