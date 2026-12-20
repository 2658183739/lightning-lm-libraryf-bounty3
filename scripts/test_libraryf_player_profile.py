"""Workstation replay profile and failure-path tests."""
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from libraryf_player_profile import MIB, NS, write_profile


class PlayerTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.source = Path(temp.name) / "base.xml"
        self.output = Path(temp.name) / "player.xml"
        self.original = (Path(__file__).resolve().parents[1] / "config/fastdds.xml").read_bytes()
        self.source.write_bytes(self.original)

    def test_only_segment_size_changes(self):
        for size in ("128", "256", "512"):
            write_profile(self.source, self.output, size, (int(size) + 256) * MIB)
            self.assertEqual(self.source.read_bytes(), self.original)
            expected = ET.fromstring(self.original)
            expected.find(".//{%s}segment_size" % NS).text = str(int(size) * MIB)
            self.assertEqual(ET.tostring(expected), ET.tostring(ET.parse(self.output).getroot()))
            self.output.unlink()

    def test_reject_bad_size_and_space(self):
        for size in ("0", "64", "513", "-1", "512.0", "128 ", ""):
            with self.assertRaises(ValueError):
                write_profile(self.source, self.output, size, 2048 * MIB)
        with self.assertRaises(ValueError):
            write_profile(self.source, self.output, "512", 768 * MIB - 1)
        self.assertFalse(self.output.exists())

    def test_reject_unknown_base_and_malformed_xml(self):
        for old, new in ((b"lidar_shm", b"missing"), (b"SHM", b"UDPv4"),
                         (b"67108864", b"1234"), (b"segment_size", b"other"),
                         (b"</segment_size>", b"</segment_size><segment_size>67108864</segment_size>"),
                         (b"lidar_udp", b"lidar_shm")):
            self.source.write_bytes(self.original.replace(old, new))
            with self.assertRaises(ValueError):
                write_profile(self.source, self.output, "128", 2048 * MIB)
        self.source.write_text("<profiles>")
        with self.assertRaises(ET.ParseError):
            write_profile(self.source, self.output, "128", 2048 * MIB)
        self.assertFalse(self.output.exists())

    def test_do_not_clobber(self):
        self.output.write_text("existing")
        with self.assertRaises(FileExistsError):
            write_profile(self.source, self.output, "256", 2048 * MIB)
        self.assertEqual(self.output.read_text(), "existing")


if __name__ == "__main__":
    unittest.main()
