import os
from pathlib import Path
import tempfile
import unittest
from unittest import mock

import libraryf_health as health


class MonitorTests(unittest.TestCase):
    def test_progress(self):
        with tempfile.TemporaryDirectory() as directory:
            p = Path(directory) / "trajectory"
            p.write_text("a")
            watch = health.Progress(p, 5)
            watch.check(0)
            p.write_text("ab")
            watch.check(4)
            self.assertEqual(watch.advances, 1)
            with self.assertRaisesRegex(RuntimeError, "stopped growing"):
                watch.check(10)
            p.write_text("")
            with self.assertRaisesRegex(RuntimeError, "truncated"):
                watch.check(11)

    def test_process_reused(self):
        with mock.patch.object(health, "process", side_effect=[dict(start=2), dict(start=3)]):
            with self.assertRaisesRegex(RuntimeError, "PID reused"):
                health.monitor(os.getpid(), .01)

    def test_missing_measurements(self):
        with mock.patch.object(health, "temperatures", return_value=[]):
            result = health.monitor(os.getpid(), .01, max_temp=80)
            self.assertIsNone(result["zone_peak_c"])
            self.assertIn("thermal_data_missing", result["issues"])
            self.assertFalse(result["ok"])

    def test_limits(self):
        with mock.patch.object(health, "temperatures", return_value=[("cpu", 83)]):
            result = health.monitor(os.getpid(), .01, rss_limit=.001, max_temp=80)
            self.assertEqual(result["issues"], ["rss_limit", "thermal_limit"])

    def test_oom(self):
        with mock.patch.object(health, "group_events", side_effect=[{"oom": 0}, {"oom": 1}]):
            result = health.monitor(os.getpid(), .01)
            self.assertFalse(result["ok"])
            self.assertIn("oom", result["issues"])

    def test_growth_after_warmup(self):
        sample = health.process(Path("/proc/self"))
        samples = [dict(sample, rss_bytes=mb * 2**20) for mb in (1, 99, 10, 30, 11)]
        with mock.patch.object(health, "process", side_effect=samples), \
             mock.patch.object(health.time, "monotonic", side_effect=[0, 0, 1, 2, 3]), \
             mock.patch.object(health.time, "sleep"):
            result = health.monitor(os.getpid(), 3, warmup=1, max_growth=15)
            self.assertEqual(result["rss_change_mib"], 1)
            self.assertIn("rss_growth", result["issues"])


if __name__ == "__main__":
    unittest.main()
