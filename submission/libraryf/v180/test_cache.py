"""Check successive field resets and run the earlier scalar refine oracle on this source."""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "v178"))
from test_refine import HEADER, ROOT, TEST

RESET = r"""
    SearchField field;
    for (int k = 0; k < 96; ++k) {
        Cloud points;
        if (k % 5 != 0) {
            for (int i = 0; i < 600; ++i) {
                float z = k % 3 == 0 ? 0.f : (k % 3 == 1 ? -9.25f : 9.25f);
                if (i % 19 == 0) z += 0.25f * (k % 2 ? 1 : -1);
                points.emplace_back((int(rng()%259)-129)*.25f, (int(rng()%259)-129)*.25f, z);
                if (i % 10 == 0) points.push_back(points.back());
            }
            points.emplace_back(std::nanf(""), 0.f, 0.f);
        }
        field.build(points);
        SearchField fresh(points);
        if (fresh.density != field.density) {
            std::cerr << "Previous anchor contaminated field " << k << "\n";
            return 1;
        }
    }
    std::cout << "96 field resets matched fresh build\n";
"""


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--sanitize", action="store_true")
    p.add_argument("--compiler", default="c++")
    p.add_argument("--eigen", default="/usr/include/eigen3")
    args = p.parse_args()
    lio = ROOT / "src/core/lio"
    src = (lio / "relock.cc").read_text(encoding="utf-8")
    section, marker, _ = src.partition("\nstruct Bounds {")
    if (not marker or section.count("View refine(") != 1 or section.count("struct SearchField {") != 1
            or TEST.count("SearchField field({});") != 1):
        raise ValueError("check source and test boundaries")
    code = section.replace('#include "laser_mapping.h"', HEADER) + TEST.replace("SearchField field({});", RESET)
    flags = ["-O2"]
    if args.sanitize:
        flags = ["-O1", "-fno-omit-frame-pointer", "-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
    with tempfile.TemporaryDirectory(prefix="field-check-") as tmp:
        unit = Path(tmp) / "field.cc"
        unit.write_text(code, encoding="utf-8")
        exe = Path(tmp) / "test"
        subprocess.run([args.compiler, "-I", args.eigen, "-I", str(lio), "-std=c++17", *flags,
                        str(unit), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
