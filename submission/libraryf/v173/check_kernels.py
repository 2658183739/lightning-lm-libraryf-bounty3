"""Compare the actual staged relock kernels with their scalar fallbacks.

Run on Linux with Python 3, GCC and Eigen. No ROS, replay or map files.
"""
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

here = Path(__file__).resolve().parent
source = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("src/core/lio/relock.cc")
code = source.read_text()

def part(start, end):
    begin = code.index(start)
    return code[begin:code.index(end, begin)]

kernel = (part("struct SearchField {", "// Explicit margins") + "};\n"
          + part("struct Survey {", "// Keep spatially"))
scalar, n = re.subn(r"^#if .*", "#if 0", kernel, flags=re.MULTILINE)
if n != 2:
    raise ValueError("The SIMD guards have changed. Check the extraction.")

prelude = """
#include <Eigen/Core>
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <random>
#include <vector>
using Vec3f = Eigen::Vector3f;
using Cell = Eigen::Vector3i;
"""
prelude += part("struct View {", "float medianAxis") + part("Vec3f spin(", "struct Survey {")
cpp = prelude + "namespace oracle {\n" + scalar + "}\n" + kernel + r"""
template<int dx, int dz>
size_t sweep(const Cloud& rays, float yaw, const Survey& grid, const oracle::Survey& expected) {
    std::vector<View> a, b;
    grid.sweep<dx,dz>(rays, yaw, a);
    expected.sweep<dx,dz>(rays, yaw, b);
    assert(a.size() == b.size());
    for (size_t i=0; i<a.size(); ++i) {
        assert(a[i].cell == b[i].cell);
        assert(a[i].fit == b[i].fit && a[i].yaw == b[i].yaw);
    }
    return a.size();
}
int main() {
    std::mt19937 rng(131);
    Cloud points;
    for (int x : {-126,-125,-124,0,121,122,123,124,125,126})
        for (int y : {-126,-125,0,125,126})
            for (int z : {-38,-37,0,37,38}) points.emplace_back(x*.25f,y*.25f,z*.25f);
    points.emplace_back(NAN,0,0);
    points.emplace_back(0,INFINITY,0);
    auto draw = [&](float radius) { return std::uniform_real_distribution<float>(-radius,radius)(rng); };
    for (int j=0; j<12000; ++j) points.emplace_back(draw(32),draw(32),draw(10));
    SearchField field(points);
    oracle::SearchField expected(points);
    assert(field.density == expected.density);
    Survey grid({});
    oracle::Survey ref({});
    size_t peaks = 0, cases = 0;
    for (int style=0; style<3; ++style) {
        for (auto& byte : grid.field) byte = style == 0 ? 0 : style == 1 ? 4 : rng() % 5;
        ref.field = grid.field;
        for (int n : {59,60,104,105,106,209,210,211,240,314,315,5197}) {
            Cloud rays;
            for (int j=0; j<n; ++j) {
                Vec3f q(draw(24.99f),draw(24.99f),draw(14));
                if (q.squaredNorm() >= 625 || q.squaredNorm() <= 4)
                    q = Vec3f((j%2 ? 1 : -1)*24.99f,0,0);
                rays.push_back(q);
            }
            for (float yaw : {-180.f,0.f,84.f}) {
                peaks += sweep<7,2>(rays,yaw,grid,ref);
                peaks += sweep<18,5>(rays,yaw,grid,ref);
                cases += 2;
            }
        }
    }
    std::cout << "OK: " << field.density.size() << " density bytes; " << cases
              << " sweeps; " << peaks << " ordered peaks." << std::endl;
}
"""
with tempfile.TemporaryDirectory() as tmp:
    binary = str(Path(tmp) / "kernel")
    env = dict(os.environ, TMPDIR=tmp)
    subprocess.run([os.getenv("CXX", "g++"), "-std=c++17", "-I/usr/include/eigen3",
                    "-O1", "-g0", "-fsanitize=address,undefined", "-fno-sanitize-recover=all",
                    "-fno-omit-frame-pointer", "-no-pie", "-x", "c++", "-", "-o", binary],
                   input=cpp, text=True, check=True, env=env)
    subprocess.run([binary], check=True, env=env)
