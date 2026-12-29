"""Run the earlier registry regression cases with v1.79 evidence, plus new vetoes."""
import gzip
import json
import unittest

import map_store
from inspect_height import route_guard
import test_map_store as prior  # v178 on the search path, uses this release's map_store


class RegistryTest(prior.RegistryTest):
    def fixture(self, name):
        run = super().fixture(name)
        meta = json.loads((run / "run.json").read_text())
        meta["source"]["revision"] = "v1.79.0-rc1"
        (run / "run.json").write_text(json.dumps(meta))
        p = run / "details.gz"
        content = gzip.decompress(p.read_bytes()).replace(b" 0 0 0 1 0 0 1\n", b" 0 0 0 1 1 0 0 1\n")
        p.write_bytes(gzip.compress(content))
        self.fixture_report(run)
        return run

    @staticmethod
    def fixture_report(run):
        # These synthetic routes use identity rotations and no anchor changes.
        route = route_guard.load_route(run)
        path = run / "details.gz"
        text = gzip.decompress(path.read_bytes()).decode()
        rows = [line for line in text.splitlines() if not line.startswith("Paired heights ")]
        data = route_guard.check_record(route, path)
        drift, arc, p95 = (data[k+"_m"] for k in ("drift", "arc", "p95"))
        peak = max(abs(p[3] - route[0][3]) for p in route)
        peak = max(peak, abs(drift))
        report = (f"Paired heights samples 16 arc {arc} p95 {p95} drift {drift} native_peak {peak} "
                  f"gravity_peak {peak} gravity_drift {drift} gravity_p95 {p95} transfers 0 "
                  "enforced 0 status consistent")
        rows.insert(-1, report)
        path.write_bytes(gzip.compress(("\n".join(rows)+"\n").encode()))

    def write_poses(self, run, *args, **kwargs):
        super().write_poses(run, *args, **kwargs)
        if (run / "details.gz").exists():
            self.fixture_report(run)

    def test_first_and_replacement_endpoint_after_loss(self):
        path = self.new / "details.gz"
        original = gzip.decompress(path.read_bytes()).decode()
        for missing in (0, 5):
            for sign in (-1, 1):
                text = original.replace("missing 0", f"missing {missing}")
                for i in range(16):
                    key = f"Gravity odometry {1000+i}.0 0 0 "
                    text = text.replace(key + "0 ", key + str(sign * i * .21) + " ")
                path.write_bytes(gzip.compress(text.encode()))
                self.fixture_report(self.new)
                for root in (self.tmp / "empty", self.registry):
                    reason = "endpoint height" if missing else "gravity frame audit"
                    with self.assertRaisesRegex(ValueError, reason):
                        map_store.operate(root, "promote", self.new)
                self.assertEqual(map_store.operate(self.registry, "current"), self.old / "map")

    def test_incomplete_or_inconsistent_height_proof(self):
        path = self.new / "details.gz"
        original = gzip.decompress(path.read_bytes())
        for old, new in ((b"Paired heights", b"missing"), (b"samples 16", b"samples 15"),
                         (b"transfers 0", b"transfers 1"), (b"status consistent", b"status level-coverage"),
                         (b"gravity_peak 0", b"gravity_peak 3"), (b"gravity_p95 0", b"gravity_p95 3")):
            self.assertIn(old, original)
            path.write_bytes(gzip.compress(original.replace(old, new)))
            for root in (self.tmp / "empty", self.registry):
                with self.assertRaises(ValueError):
                    map_store.operate(root, "promote", self.new)
            self.assertFalse((self.tmp / "empty/state.json").exists())
            self.assertEqual(map_store.operate(self.registry, "current"), self.old / "map")


if __name__ == "__main__":
    unittest.main()
