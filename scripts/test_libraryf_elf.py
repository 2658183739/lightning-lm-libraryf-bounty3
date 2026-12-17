import tempfile
import unittest
from pathlib import Path

from libraryf_elf import check_tbb, tbb_callers, HEADER, verify, check_target, verify_install


class TargetTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.f = Path(self.tmp.name) / "target"

    def header(self, arch, kind=3):
        return HEADER.pack(b"\x7fELF\x02\x01\x01", kind, arch, 1, 0, 0, 0, 0, HEADER.size, 0, 0, 0, 0, 0)

    def test_tbb_dependencies(self):
        output = """File: /lib/libopencv_core.so
  0x01 (NEEDED) Shared library: [libtbb.so.2]
File: /lib/libtbb.so.2
  0x0e (SONAME) Library soname: [libtbb.so.2]
File: bin/run_slam_online
  0x01 (NEEDED) Shared library: [libtbbmalloc.so.2]
  0x01 (NEEDED) Shared library: [libtbb.so.12]
"""
        self.assertEqual(set(tbb_callers(output)), {("libtbb.so.2", "/lib/libopencv_core.so"),
                                                    ("libtbb.so.12", "bin/run_slam_online")})

    def test_mixed(self):
        for target, good, bad in ((183, "arm64", "amd64"), (62, "x86_64", "aarch64")):
            self.f.write_bytes(self.header(target))
            verify(self.f, good, library=True)
            verify(self.f, good)
            with self.assertRaises(ValueError):
                verify(self.f, bad)

    def test_target(self):
        check_target("aarch64", "arm64")
        check_target("AMD64", "x86_64")
        for host, target in (("x86_64", "arm64"), ("armv7", "armv7"), ("arm64", "")):
            with self.assertRaises(ValueError):
                check_target(host, target)

    def test_installed_set(self):
        root = self.f
        lib = root / "install/lightning/lib"
        lib.mkdir(parents=True)
        (root / "bin").mkdir()
        files = [lib / "liblightning.libs.so", lib / "liblightning__rosidl_typesupport_cpp.so"]
        files.append(lib / "libtest.so.1.2")
        files += [root / f"bin/run_{app}_{mode}" for app in ("slam", "loc") for mode in ("online", "offline")]
        for folder, name in ((lib / "lightning", "run_loc_online"),
                             (root / ".deps/lib", "libpango_core.so.0")):
            folder.mkdir(parents=True)
            files.append(folder / name)
        for f in files:
            f.write_bytes(self.header(183))
        verify_install(root, "arm64")
        for f in files:
            f.write_bytes(self.header(62))
            with self.assertRaises(ValueError):
                verify_install(root, "aarch64")
            f.write_bytes(self.header(183))

    def test_tbb_runtime(self):
        text = "\tlibtbb.so.12 => /lib/libtbb.so.12\n"
        self.assertIsNone(check_tbb(text * 2 + "libtbbmalloc.so.2 => other", "1"))
        both = text + "  libtbb.so.2 => /lib/libtbb.so.2\n"
        self.assertIn("2, 12", check_tbb(both, "0"))
        with self.assertRaises(ValueError):
            check_tbb(both, "1")
        with self.assertRaises(ValueError):
            check_tbb(text, "bad")

    def test_invalid(self):
        h = self.header(183)
        for raw in (h[:20], b"x" + h[1:], h[:4] + b"\x01" + h[5:],
                    h[:5] + b"\x02" + h[6:], self.header(183, 1)):
            self.f.write_bytes(raw)
            with self.assertRaises(ValueError):
                verify(self.f, "aarch64")
        self.f.write_bytes(self.header(183, 2))
        verify(self.f, "aarch64")
        with self.assertRaises(ValueError):
            verify(self.f, "aarch64", library=True)
        with self.assertRaises(ValueError):
            verify(self.f, "armv7l")


if __name__ == "__main__":
    unittest.main()
