"""Compare the production refine() to a direct scalar 3D lookup, including field boundaries.

Compiles only the helper section of relock.cc in a temporary directory. No ROS,
bag or copy of the algorithm under test is needed. Requires c++17 and Eigen 3.
"""
import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[3]
HEADER = r"""
#include <Eigen/Dense>
#include <array>
#include <iostream>
#include <memory>
#include <numeric>
#include <random>
using Vec3f = Eigen::Vector3f;
"""
TEST = r"""
View reference(const View& seed, const SearchField& field, const Cloud& scan, bool fine) {
    View best;
    const int step = fine ? 1 : 2, radius = 2 * step;
    const size_t stride = std::max<size_t>(1, scan.size() / (fine ? 550 : 150));
    for (int k = -2; k <= 2; ++k) {
        const float yaw = seed.yaw + k * (fine ? .75f : 2.f);
        std::vector<Cell> valid;
        int samples = 0;
        for (size_t i = 0; i < scan.size(); i += stride) {
            ++samples;
            auto p = spin(scan[i], std::cos(rad * yaw), std::sin(rad * yaw));
            const Cell index = SearchField::cell(p) + seed.cell + Cell(128, 128, 40);
            if (index.minCoeff() > radius && index.x() < 256 - radius &&
                index.y() < 256 - radius && index.z() < 80 - radius)
                valid.push_back(index);
        }
        if (valid.size() < size_t(samples / 3)) continue;
        for (int dz = -radius; dz <= radius; dz += step)
            for (int dy = -radius; dy <= radius; dy += step)
                for (int dx = -radius; dx <= radius; dx += step) {
                    int hits = 0;
                    for (const auto &v : valid)
                        hits += field.density.at(((v.z()+dz)*256 + v.y()+dy)*256 + v.x()+dx);
                    const float quality = hits * .25f / samples;
                    if (quality > best.fit)
                        best = {seed.cell + Cell(dx, dy, dz), yaw, quality};
                }
    }
    return best;
}
}  // anonymous namespace
}  // namespace lightning

int main() {
    using namespace lightning;
    static_assert(SearchField::n == 256 && SearchField::depth == 80);
    std::mt19937 rng(177);
    SearchField field({});
    int checks = 0;
    for (int pattern : {0, 1, 2}) {
        for (auto& d : field.density) d = pattern == 0 ? rng()%5 : (pattern == 1 ? 0 : 4);
        for (bool fine : {false, true}) {
            for (int count : {1, 2, 3, 149, 150, 299, 300, 549, 550, 1099, 1100, 1793}) {
                for (int plane : {0, 1, 2}) {
                    View seed{Cell(1, -2, 1), .5f, 0.f};
                    Cloud scan;
                    for (int i = 0; i < count; ++i) {
                        Vec3f p(int(rng()%241)-120, int(rng()%241)-120, int(rng()%65)-32);
                        // Exercise both inclusive and excluded cells next to every face.
                        if (i % 3) {
                            int edge = (plane == 2 ? 40 : 128) - (fine ? 2 : 4);
                            p[plane] = (i % 2 ? -1 : 1) * (edge - int(rng()%5) + 1);
                        }
                        scan.push_back(.25f * (p - seed.cell.cast<float>()));
                    }
                    const auto result = refine(seed, field, scan, fine);
                    const auto truth = reference(seed, field, scan, fine);
                    if (result.cell != truth.cell || result.yaw != truth.yaw || result.fit != truth.fit) {
                        std::cerr << "Mismatch " << pattern << " " << fine << " " << count << " " << plane << "\n";
                        return 1;
                    }
                    ++checks;
                }
            }
        }
    }
    std::cout << checks << " refine cases matched scalar\n";
}
"""


def main():
    cli = argparse.ArgumentParser()
    cli.add_argument("--sanitize", action="store_true")
    cli.add_argument("--compiler", default="c++")
    cli.add_argument("--eigen", default="/usr/include/eigen3")
    args = cli.parse_args()
    src = (ROOT / "src/core/lio/relock.cc").read_text(encoding="utf-8")
    section, marker, _ = src.partition("\nstruct Bounds {")
    if not marker or section.count("View refine(") != 1 or section.count('#include "laser_mapping.h"') != 1:
        raise ValueError("relock.cc structure changed. Inspect helper boundaries before testing.")
    src = section.replace('#include "laser_mapping.h"', HEADER) + TEST
    flags = ["-O2"]
    if args.sanitize:
        flags = ["-O1", "-fno-omit-frame-pointer", "-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
    with tempfile.TemporaryDirectory(prefix="check-refine-") as folder:
        path = Path(folder)
        unit = path / "refine.cc"
        unit.write_text(src, encoding="utf-8")
        exe = path / "test"
        subprocess.run([args.compiler, "-I", args.eigen, "-std=c++17", *flags, str(unit), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
