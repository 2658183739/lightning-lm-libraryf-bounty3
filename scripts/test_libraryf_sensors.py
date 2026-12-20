import sqlite3
import struct
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj

import yaml
from libraryf_cloud import inspect_cloud, summarize
from libraryf_streams import check, compare, header_ns, attach, TOPICS


def cloud():
    fields = [Obj(name=key, offset=off, datatype=t, count=1)
              for key, off, t in zip(("x", "y", "z", "intensity", "ring", "timestamp"),
                                     (0, 4, 8, 12, 16, 18), (7, 7, 7, 7, 4, 8))]
    msg = Obj(header=Obj(stamp=Obj(sec=20, nanosec=0)), fields=fields,
              width=400, height=2, point_step=26, row_step=10404,
              is_bigendian=False, data=bytearray(20808))
    for i in range(800):
        row, col = divmod(i, 400)
        struct.pack_into("<d", msg.data, row * msg.row_step + col * 26 + 18, 20 + .000125 * i)
    return msg


class SensorTests(unittest.TestCase):
    def test_unaligned_and_padded(self):
        result = inspect_cloud(cloud())
        self.assertEqual(result["in_window"], 512)
        self.assertTrue(96 < result["central_span_ms"] < 100)
        self.assertFalse(summarize([dict(error="transient"), result])[1])
        self.assertTrue(summarize([])[1])
        self.assertTrue(summarize([dict(error="missing")])[1])

    def test_layout(self):
        for field, value in (("datatype", 7), ("offset", 19), ("offset", 8), ("count", 2)):
            msg = cloud()
            setattr(msg.fields[-1], field, value)
            with self.assertRaises(ValueError):
                inspect_cloud(msg)
        msg = cloud()
        msg.data.pop()
        with self.assertRaises(ValueError):
            inspect_cloud(msg)

    def test_relative_and_frozen_clock(self):
        for sec in (0, 20):
            msg = cloud()
            msg.data[:] = bytes(len(msg.data))
            msg.header.stamp.sec = sec
            with self.assertRaises(ValueError):
                inspect_cloud(msg)

    def test_cdr(self):
        for code, prefix in enumerate((">", "<")):
            self.assertEqual(header_ns(bytes([0, code, 0, 0]) + struct.pack(prefix + "iI", -1, 1)), -999999999)
        for value in (b"", b"\x00\x02" + bytes(10), bytes(8) + struct.pack(">I", 10**9)):
            with self.assertRaises(ValueError):
                header_ns(value)

    def test_equal_count_loss(self):
        result = compare([10, 11, 12, 12], [10, 10, 11, 12])
        self.assertEqual(result["missing"], result["extra"])
        self.assertEqual(result["missing_sample"], [dict(index=2, ns=12, repeated_stamp=True)])
        self.assertFalse(result["sequence_equal"])

    def test_split_sqlite(self):
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            names = ["part0.db3", "part1.db3"]
            for i, name in enumerate(names):
                db = sqlite3.connect(root / name)
                db.execute("CREATE TABLE topics(id, name, type, serialization_format)")
                db.execute("CREATE TABLE messages(id, topic_id, timestamp, data)")
                for tid, (topic, (key, kind)) in enumerate(TOPICS.items(), 1):
                    db.execute("INSERT INTO topics VALUES(?,?,?,?)", (tid, topic, kind, "cdr"))
                    db.execute("INSERT INTO messages VALUES(?,?,?,?)",
                               (tid, tid, 1, bytes(8) + struct.pack(">I", i)))
                    (root / (key + ".ns")).write_text("0\n1\n")
                db.commit()
                db.close()
            meta = dict(storage_identifier="sqlite3", relative_file_paths=names)
            (root / "metadata.yaml").write_text(yaml.safe_dump(dict(rosbag2_bagfile_information=meta)))
            self.assertEqual(check(root, root)["status"], "CLEAN")
            for mode, fmt, status in (("", "", "CLEAN"), ("none", "", "CLEAN"),
                                      ("file", "zstd", "REVIEW"), ("message", "", "REVIEW"),
                                      ("none", "zstd", "REVIEW"), ("unknown", "", "REVIEW")):
                meta.update(compression_mode=mode, compression_format=fmt)
                (root / "metadata.yaml").write_text(yaml.safe_dump(dict(rosbag2_bagfile_information=meta)))
                self.assertEqual(check(root, root)["status"], status)
            meta.update(compression_mode="none", compression_format="")
            (root / "metadata.yaml").write_text(yaml.safe_dump(dict(rosbag2_bagfile_information=meta)))
            (root / "imu.ns").write_text("1\n0\n")
            self.assertEqual(check(root, root)["status"], "REVIEW")
            (root / "imu.ns").write_text("0\n0\n")
            report = dict(status="REVIEW", failures=[])
            attach(report, root, root)
            self.assertEqual(report["status"], "FAIL")
            self.assertEqual(report["sensor_headers"]["imu"]["missing_sample"][0]["ns"], 1)


if __name__ == "__main__":
    unittest.main()
