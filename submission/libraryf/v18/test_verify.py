"""Regression tests for the published v1.8 evidence. No ROS installation needed."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest

from verify import HERE, load, scorecard, verify


class EvidenceTest(unittest.TestCase):
    def test_published(self):
        with contextlib.redirect_stdout(io.StringIO()) as output:
            scorecard.report(HERE, version=18)
        self.assertEqual(output.getvalue(), (HERE / "comparison.md").read_text(encoding="utf-8"))
        with contextlib.redirect_stdout(io.StringIO()) as output:
            verify(HERE)
        self.assertIn("Full-density control: 104/106 lower. Tied or higher: native/west_rms_cm, native/east_rms_cm",
                      output.getvalue())
        self.assertIn("Strictly lower than PR #6: 106/106", output.getvalue())

    def test_inconsistent_evidence(self):
        pr6 = load(HERE.parent / "v14/joint.json")["runs"]["pr6"]
        changes = [
            ("layers.json", ("dense_native", "walls", "east", "supported"), False, "Unsupported wall"),
            ("layers.json", ("dense_native", "corner_max_deg"), float("nan"), "Invalid dense control"),
            ("layers.json", ("trajectory_sha256", 1), "0" * 64, "Repeated localization"),
            ("layers.json", ("retained_metre_cells",), 0, "Incomplete coverage"),
            ("layers.json", ("retained_near_ground",), 0, "Incomplete coverage"),
            ("ref18.json", ("runs", "ref18", "native", "corner_max_deg"),
             pr6["native"]["corner_max_deg"], "Tied or higher"),
            ("ref18-win.json", ("-1.5", "all", "ref18", "p50_m"), .1, "Tied or higher"),
            ("ref18-win.json", ("-1.5", "all", "pr6", "p50_m"), .1, "Reference changed"),
            ("ref18-win.json", ("-1.5", "support"), [], "Pairs or support"),
            ("ref18-audit.json", ("accepted",), 190, "Late scan recovery changed"),
            ("loc18.json", ("dr_fallback_events",), 1, "Incomplete localization"),
            ("motion18.json", ("odom_sha256",), "0" * 64, "Odometry changed"),
            ("ref18.json", ("runs", "ref18", "raw", "walls", "east", "in_sample_rms_m"),
             float("nan"), "Invalid value"),
            ("half18-audit.json", ("odom_updates",), 5450, "Mapping or index"),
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
