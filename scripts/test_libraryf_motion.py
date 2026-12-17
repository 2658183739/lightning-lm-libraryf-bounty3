from pathlib import Path
import gzip
import struct
import tempfile
import unittest
import yaml

from libraryf_corridor import derive
from libraryf_motion import HEADER, STRIDE, check


class TestMotion(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.index = self.root / "data/map/places.bin"
        self.index.parent.mkdir(parents=True)
        self.log = self.root / "log/lightning-test/details.log.gz"
        self.log.parent.mkdir(parents=True)
        self.prepare()

    def prepare(self, dt=1, x=2):
        with gzip.open(self.log, "wt") as f:
            for k in range(2):
                f.write(f"LIO: create kf {k}, export time: {1+k*dt}\n")
        self.index.write_bytes(HEADER.pack(b"LLMPLACE", 1, 0x01020304, 2, 0) +
                               bytes(STRIDE) + struct.pack("<d", x) + bytes(STRIDE - 8))

    def test_speed_and_gap(self):
        self.assertEqual(check(self.root)["status"], "OK")
        self.assertEqual(check(self.root, max_speed=1)["status"], "REVIEW")
        self.prepare(dt=9)
        self.assertEqual(check(self.root, max_gap=5)["status"], "REVIEW")
        self.assertEqual(check(self.root)["delta_m"], [2, 0, 0])

    def test_invalid(self):
        for args in (dict(x=float("nan")), dict(dt=0)):
            self.prepare(**args)
            with self.assertRaises(ValueError):
                check(self.root)
        self.prepare()
        with self.assertRaises(ValueError):
            check(self.root, max_speed=float("nan"))
        self.index.write_bytes(self.index.read_bytes()[:-1])
        with self.assertRaises(ValueError):
            check(self.root)

    def test_corridor(self):
        config = Path(__file__).resolve().parents[1] / 'config'
        output = self.root / "corridor.yaml"
        with self.assertRaises(ValueError):
            derive(config / "mid360.yaml", output)
        source = config / "m20_pro.yaml"
        derive(source, output)
        data = yaml.safe_load(source.read_text())
        data["fasterlio"].update(point_filter_num=3, filter_size_scan=0.30,
                                 filter_size_map=0.30, ivox_grid_resolution=0.30)
        self.assertEqual(yaml.safe_load(output.read_text()), data)
        with self.assertRaises(FileExistsError):
            derive(source, output)


if __name__ == '__main__':
    unittest.main()
