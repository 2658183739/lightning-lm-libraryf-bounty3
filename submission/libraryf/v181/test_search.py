"""Exercise the production sweep, refinement, bounded heading cache and fallback with scalar oracles."""
import argparse
from pathlib import Path
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "v178"))
from test_refine import HEADER, ROOT, TEST

DENSE = r"""
// Frozen dense reference for the 3x3 visibility query. Keep the old
// component tie breaks as well as the nearest return in each bin.
class DenseSight {
    static constexpr int n = 112;
    struct Hit {
        Vec3f dir;
        float distance;
    };
    std::vector<int> slots;
    std::vector<Hit> samples;

    static int slot(const Vec3f &q) {
        const auto abs = q.cwiseAbs();
        const int k = abs.x() > abs.y() ? (abs.x() > abs.z() ? 0 : 2) : (abs.y() > abs.z() ? 1 : 2);
        const int face = 2 * k + (q[k] < 0.f);
        const float scale = (.5f * n - 2.01f) / abs[k];
        const int i = int(.5f * n + q[(k + 1) % 3] * scale);
        const int j = int(.5f * n + q[(k + 2) % 3] * scale);
        return (face * n + j) * n + i;
    }

   public:
    explicit DenseSight(const Cloud &rays) : slots(6 * n * n, -1) {
        samples.reserve(rays.size());
        for (const auto &p : rays) {
            if (!p.allFinite() || p.squaredNorm() < 4.f || p.squaredNorm() > 45.f * 45.f) continue;
            const float d = p.norm();
            int &index = slots[slot(p)];
            if (index >= 0 && samples[index].distance <= d) continue;
            index = int(samples.size());
            samples.push_back({p / d, d});
        }
    }
    float score(const Cloud &history, const Vec3f &from, float yaw, bool rough = false) const {
        const float c = std::cos(yaw), s = -std::sin(yaw);
        int agree = 0, blocked = 0;
        for (const auto &h : history) {
            const Vec3f q = spin(h - from, c, s);
            if (!q.allFinite() || q.squaredNorm() < 1.f || q.squaredNorm() > 1225.f) continue;
            const float d = q.norm();
            const Vec3f dir = q / d;
            const int center = slot(q);
            float dot = 1.f - .5f * .025f * .025f;
            float hit = 0.f;
            for (int y = -n; y <= n; y += n)
                for (int x = -1; x <= 1; ++x) {
                    const int j = slots[center + y + x];
                    if (j < 0) continue;
                    const auto &v = samples[j];
                    const float cosine = dir.dot(v.dir);
                    if (cosine > dot) {
                        hit = v.distance;
                        dot = cosine;
                    }
                }
            agree += hit > 0.f && std::abs(hit - d) < (rough ? .85f : .50f);
            blocked += hit - d > (rough ? 1.45f : 1.15f);
        }
        return agree / float(agree + blocked + (rough ? 4 : 35));
    }
};
"""
VISIBILITY = r"""
    {
        Cloud rays, history;
        for (int i = 0; i < 1800; ++i) {
            Vec3f v((i*17)%47-23, (i*29)%41-20, (i*11)%19-9);
            if (i%7 == 0) v.x() = v.z();
            if (i%5 == 0) v.y() = -v.x();
            if (i%11 == 0) v.z() = v.y();
            rays.push_back(v);
            rays.push_back(.77f*v);
            rays.push_back(1.01f*v);
            history.push_back(.77f*v);
            history.push_back(.52f*v);
            history.push_back(.795f*v);
        }
        const float inf = std::numeric_limits<float>::infinity();
        for (float d : {0.f, 1.f, 2.f, 30.f, 35.f, 45.f, inf, -inf, inf-inf}) {
            history.emplace_back(0.f, 0.f, d);
            rays.emplace_back(d, 0.f, 0.f);
        }
        const DenseSight reference(rays);
        const Sight subject(rays);
        int seen = 0;
        for (int k = -32; k <= 32; ++k) {
            const Vec3f pos(.015f*k, .023f*k, -.006f*k);
            for (bool rough : {false,true}) {
                const float yaw = k * (k%3 == 0 ? .001f : .13f);
                const float a = reference.score(history, pos, yaw, rough);
                const float b = subject.score(history, pos, yaw, rough);
                if (a != b || !std::isfinite(b)) return 41;
                seen += b > 0;
            }
        }
        if (seen < 10 || Sight({}).score(history, Vec3f::Zero(), 0.f) != 0.f) return 42;
        std::cout << "dense visibility comparisons=130\n";
    }
"""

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


CHECK = r"""
                    const auto result = refine(seed, field, scan, fine);
                    HeadingCache cache(scan);
                    const auto other = refine(seed, field, scan, fine, &cache);
                    if (other.cell != result.cell || other.fit != result.fit || other.yaw != result.yaw) return 6;
"""

SWEEP = r"""
    std::mt19937 gen(181);
    int sweeps = 0, fits = 0;
    Survey grid(Cloud{});
    for (int pattern = 0; pattern != 3; ++pattern) {
        for (auto &v : grid.field) v = pattern == 0 ? gen()%5 : (pattern == 1 ? 4 : 0);
        for (int count : {0, 1, 59, 60, 62, 63, 64, 125, 126, 127, 188, 189, 190, 209}) {
            std::vector<int> pix;
            for (int k = 0; k < count; ++k)
                pix.push_back(k == 0 ? Survey::idx(7,7,2) : k == 1 ? Survey::idx(88,88,29) :
                              Survey::idx(7 + gen()%82,7 + gen()%82,2 + gen()%28));
            std::vector<View> actual;
            grid.sweep<7,2>(pix, -138.f, actual);
            size_t next = 0;
            if (count >= 60) {
                for (int z = -2; z <= 2; ++z)
                    for (int y = -7; y <= 7; ++y) {
                        int row[15]{};
                        for (int p : pix)
                            for (int k = 0; k < 15; ++k) row[k] += grid.field.at(p + Survey::idx(k-7,y,z));
                        for (int k = 0; k < 15; ++k) {
                            const float fit = .25f * row[k] / count;
                            if (fit <= .125f || (k && row[k-1] >= row[k]) || (k < 14 && row[k+1] > row[k])) continue;
                            if (next == actual.size()) return 2;
                            const auto &v = actual[next++];
                            if (v.cell != Cell(k-7,y,z)*4 || v.fit != fit || v.yaw != -138.f) return 3;
                        }
                    }
            }
            if (next != actual.size()) return 4;
            ++sweeps;
        }
    }
    for (auto &v : field.density) v = gen()%5;
    for (int count : {0,1,2,63,64,126,149,150,209,299,300,549,550,1099,2400}) {
        Cloud scan;
        while (int(scan.size()) < count) {
            Vec3f p((int(gen()%399)-199)*.125f, (int(gen()%399)-199)*.125f, (int(gen()%127)-63)*.125f);
            if (p.squaredNorm() < 625.f) scan.push_back(p);
        }
        HeadingCache cache(scan);
        Cloud other(scan);
        if (cache.get(other, 0.f) || cache.get(scan, .1f) || cache.get(scan, 189.f)) return 7;
        for (float a : {-180.f, -1.5f, 0.f, .125f, 174.f, 180.f}) {
            if (count && a != .125f && !cache.get(scan, a)) return 8;
            for (bool fine : {false, true}) {
                View seed{Cell(1,-2,1), a, 0.f};
                const auto v = refine(seed, field, scan, fine, &cache);
                const auto t = reference(seed, field, scan, fine);
                if (v.cell != t.cell || v.fit != t.fit || v.yaw != t.yaw) return 9;
                if (structure(v, field, scan, &cache) != structure(v, field, scan)) return 10;
                ++fits;
            }
        }
        if (count == 2400) {
            int failed = 0;
            for (int i = -752; i <= 752; ++i) failed += !cache.get(scan, i * .25f);
            if (!failed || cache.bytes > HeadingCache::budget || !cache.get(scan, 0.f)) return 11;
        }
    }
    Cloud outside{Vec3f(25.f,25.f,0.f)};
    if (HeadingCache(outside).get(outside,45.f)) return 12;
    outside.front().x() = std::nanf("");
    if (HeadingCache(outside).get(outside,45.f)) return 13;
    std::cout << sweeps << " sweep rows/peak order checks, " << fits << " cached fits + structure checks\n";
"""


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--sanitize", action="store_true")
    p.add_argument("--compiler", default="c++")
    p.add_argument("--eigen", default="/usr/include/eigen3")
    p.add_argument("--scalar", action="store_true")
    args = p.parse_args()
    lio = ROOT / "src/core/lio"
    src = (lio / "relock.cc").read_text(encoding="utf-8")
    section, marker, _ = src.partition("\nstruct Bounds {")
    if (not marker or section.count("View refine(") != 1 or section.count("struct SearchField {") != 1
            or TEST.count("SearchField field({});") != 1):
        raise ValueError("check source and test boundaries")
    key = "const auto result = refine(seed, field, scan, fine);"
    if TEST.count(key) != 1:
        raise ValueError("test interface changed")
    start = src.index("class Sight {")
    section += "\n" + src[start:src.index("float structure(", start)] + DENSE
    start = src.index("float structure(")
    section += "\n" + src[start:src.index("\n}", start)+2] + "\n"
    code = (section.replace('#include "laser_mapping.h"', HEADER)
            + TEST.replace("SearchField field({});", RESET + SWEEP + VISIBILITY).replace(key, CHECK))
    flags = ["-O2"]
    if args.sanitize:
        flags = ["-O1", "-fno-omit-frame-pointer", "-fsanitize=address,undefined", "-fno-sanitize-recover=all"]
    if args.scalar:
        flags.append("-DLIGHTNING_RELOCK_SCALAR")
    with tempfile.TemporaryDirectory(prefix="field-check-") as tmp:
        unit = Path(tmp) / "field.cc"
        unit.write_text(code, encoding="utf-8")
        exe = Path(tmp) / "test"
        subprocess.run([args.compiler, "-I", args.eigen, "-I", str(lio), "-std=c++17", *flags,
                        str(unit), "-o", str(exe)], check=True)
        subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    main()
