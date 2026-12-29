#include "laser_mapping.h"
#include "island_coverage.h"
#include "recovery_seal.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <map>
#include <vector>

namespace lightning {
namespace {

// A temporary search field built exclusively from pre-interruption returns.
// Keep z in the likelihood. A good projection on a different storey is not a fix.
using Cell = Eigen::Vector3i;
using Clock = std::chrono::steady_clock;
struct Peak {
    Cell cell = Cell::Zero();
    float fit = 0.f;
    float rank = 0.f;
};

struct SearchField {
    static constexpr int n = 256, depth = 80;
    static constexpr float scale = 4.f;
    std::vector<uint8_t> density;

    static int index(const Cell &d) { return (d.z() * n + d.y()) * n + d.x(); }
    static Cell cell(const Vec3f &p) { return (p.array() * scale + .5f).floor().cast<int>(); }

    int first_plane = depth, last_plane = -1;
    SearchField() : density(n * n * depth) {}
    explicit SearchField(const std::vector<Vec3f> &points) : SearchField() { build(points); }
    void build(const std::vector<Vec3f> &points) {
        // Reuse the allocation across places. A stamp never reaches more
        // than two planes above/below its centre (also in the SIMD path).
        if (last_plane >= first_plane)
            std::fill(density.begin() + first_plane * n * n, density.begin() + (last_plane + 1) * n * n, 0);
        first_plane = depth;
        last_plane = -1;
        for (const auto &p : points) {
            if (!p.allFinite() || p.cwiseAbs().maxCoeff() > 32.f) continue;
            const auto d = cell(p);
            if (std::abs(d.x()) >= n / 2 - 2 || std::abs(d.y()) >= n / 2 - 2 || std::abs(d.z()) >= depth / 2 - 2)
                continue;
            uint8_t *v = density.data() + density.size() / 2 + n * n / 2 + n / 2 + index(d);
            if (*v == 4) continue;
            first_plane = std::min(first_plane, depth / 2 + d.z() - 2);
            last_plane = std::max(last_plane, depth / 2 + d.z() + 2);
#if (defined(__GNUC__) || defined(__clang__)) && (defined(__SSE2__) || defined(__ARM_NEON) || defined(__ARM_NEON__))
            // Exact Chebyshev weights for x=-2..2. The last three lanes take
            // max(value, 0), so they are unchanged. Stay inside this row.
            if (n / 2 + d.x() + 5 < n) {
                typedef uint8_t Row __attribute__((vector_size(8)));
                const Row edge{1, 1, 1, 1, 1, 0, 0, 0};
                const Row inner{1, 2, 2, 2, 1, 0, 0, 0};
                const Row core{1, 2, 4, 2, 1, 0, 0, 0};
                const auto stamp = [](uint8_t *dst, Row mask) {
                    Row row;
                    std::memcpy(&row, dst, sizeof row);
                    const Row next = (row < mask) ? mask : row;
                    std::memcpy(dst, &next, sizeof next);
                };
                const auto plane = [&](int z, Row band, Row center) {
                    auto *mid = v + z * n * n - 2;
                    stamp(mid - 2 * n, edge);
                    stamp(mid - n, band);
                    stamp(mid, center);
                    stamp(mid + n, band);
                    stamp(mid + 2 * n, edge);
                };
                plane(-2, edge, edge);
                plane(-1, inner, inner);
                plane(0, inner, core);
                plane(1, inner, inner);
                plane(2, edge, edge);
                continue;
            }
#endif
            for (int z = -2; z <= 2; ++z)
                for (int y = -2; y <= 2; ++y)
                    for (int x = -2; x <= 2; ++x) {
                        const int shell = std::max({std::abs(x), std::abs(y), std::abs(z)});
                        auto &w = v[(z * n + y) * n + x];
                        w = std::max(w, uint8_t(4 >> shell));
                    }
        }
    }

    // Explicit margins make all translations in the search volume safe.
    static std::vector<int> raster(const std::vector<Vec3f> &rays, int xy, int z) {
        std::vector<int> offsets;
        offsets.reserve(rays.size());
        for (const Vec3f &p : rays) {
            if (!p.allFinite() || p.squaredNorm() < 4.f || p.squaredNorm() > 625.f) continue;
            const auto q = cell(p);
            if (std::abs(q.x()) >= n / 2 - xy || std::abs(q.y()) >= n / 2 - xy || std::abs(q.z()) >= depth / 2 - z)
                continue;
            offsets.push_back(index(q) + (depth / 2 * n + n / 2) * n + n / 2);
        }
        return offsets;
    }

    Peak evaluate(const std::vector<int> &offsets, int limit, const Cell &d) const {
        const int count = int(offsets.size());
        const int step = (count + limit - 1) / limit;
        const auto *data = density.data();
        const int shift = index(d);
        int score = 0;
        for (int j = 0; j < count; j += step) score += data[offsets[j] + shift];
        const float fit = .25f * score / ((count + step - 1) / step);
        // Weak, bounded preference for physically plausible motion among repeated bays.
        return {d, fit, fit - .0024f * std::min(36.f, d.squaredNorm() / (scale * scale))};
    }

    Peak translate(const std::vector<Vec3f> &rays, float &margin) const {
        auto offsets = raster(rays, 26, 8);
        if (offsets.size() < 180) return {};
        std::vector<Peak> coarse;
        coarse.reserve(23 * 23 * 7);
        for (int z = -6; z <= 6; z += 2)
            for (int y = -22; y <= 22; y += 2)
                for (int x = -22; x <= 22; x += 2) coarse.push_back(evaluate(offsets, 350, {x, y, z}));
        std::partial_sort(coarse.begin(), coarse.begin() + 250, coarse.end(),
                          [](const Peak &a, const Peak &b) { return a.fit > b.fit; });
        std::vector<Cell> selected;
        std::vector<Peak> refined;
        Peak best;
        for (size_t i = 0; i < 250 && selected.size() < 12; ++i) {
            const auto &d = coarse[i].cell;
            if (std::any_of(selected.begin(), selected.end(),
                            [&](const Cell &p) { return (p - d).squaredNorm() < 15; }))
                continue;
            selected.push_back(d);
            for (int z = -2; z <= 2; ++z)
                for (int y = -2; y <= 2; ++y)
                    for (int x = -2; x <= 2; ++x) {
                        const auto q = evaluate(offsets, 800, d + Cell(x, y, z));
                        if (q.rank > best.rank) best = q;
                        refined.push_back(q);
                    }
        }
        margin = best.rank;
        for (const auto &q : refined)
            if ((q.cell - best.cell).squaredNorm() > 16) margin = std::min(margin, best.rank - q.rank);
        return best;
    }
};

// A position-free search over retained geometry. Rotation about gravity is
// unknown. Never substitute the filter pose for a geometric observation.
struct View {
    Cell cell = Cell::Zero();
    float yaw = 0.f, fit = 0.f, sight = 0.f;
};
using Cloud = std::vector<Vec3f>;

float medianAxis(const Cloud &points, int axis, size_t count) {
    std::vector<float> v;
    for (size_t i = 0; i < std::min(points.size(), count); ++i)
        if (points[i].allFinite()) v.push_back(points[i][axis]);
    if (v.empty()) return 0.f;
    std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
    return v[v.size() / 2];
}

struct Match {
    Vec3f position = Vec3f::Zero();
    float yaw = 0.f, fit = 0.f, rival = 0.f, sight = 0.f;
};

bool sameView(const View &a, const View &b, float radius, float angle) {
    return (a.cell - b.cell).squaredNorm() <= radius * radius &&
           std::fabs(std::remainder(a.yaw - b.yaw, 360.f)) <= angle;
}

Vec3f spin(const Vec3f &p, float c, float s) { return {c * p.x() - s * p.y(), s * p.x() + c * p.y(), p.z()}; }

constexpr float rad = .01745329252f;
#if !defined(LIGHTNING_RELOCK_SCALAR) && (defined(__SSE2__) || defined(__ARM_NEON) || defined(__ARM_NEON__)) && \
    defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__ && \
    ((defined(__GNUC__) && __GNUC__ >= 10) || (defined(__clang__) && __clang_major__ >= 12))
#define LIGHTNING_RELOCK_VECTORS 1
#endif

struct Survey {
    static constexpr int n = 96, depth = 32;
    std::vector<uint8_t> field;
    static int idx(int x, int y, int z) { return (z * n + y) * n + x; }

    explicit Survey(const Cloud &points) : field(n * n * depth + 1) {
        for (const Vec3f &p : points) {
            if (!p.allFinite() || p.cwiseAbs().maxCoeff() > 48.f) continue;
            const auto d = (p.array() + .5f).floor().cast<int>().eval();
            if (std::abs(d.x()) >= n / 2 - 1 || std::abs(d.y()) >= n / 2 - 1 || std::abs(d.z()) >= depth / 2 - 1)
                continue;
            auto *v = field.data() + idx(n / 2 + d.x(), n / 2 + d.y(), depth / 2 + d.z());
            if (*v == 4) continue;
            for (int z = -1; z <= 1; ++z)
                for (int y = -1; y <= 1; ++y)
                    for (int x = -1; x <= 1; ++x) {
                        auto &w = v[idx(x, y, z)];
                        w = std::max(w, uint8_t(4 - std::min(3, x * x + y * y + z * z + 1)));
                    }
            *v = 4;
        }
    }

    template <int dz>
    static std::vector<int> project(const Cloud &rays, float yaw) {
        const float c = std::cos(rad * yaw), s = std::sin(rad * yaw);
        std::vector<int> pix;
        pix.reserve(209);
        for (size_t j = 0; j < rays.size(); j += std::max<size_t>(1, rays.size() / 105)) {
            const auto q = (spin(rays[j], c, s).array() + .5f).floor().cast<int>().eval();
            if (std::abs(q.z()) < depth / 2 - dz) pix.push_back(idx(n / 2 + q.x(), n / 2 + q.y(), depth / 2 + q.z()));
        }
        return pix;
    }
    template <int dx, int dz>
    void sweep(const std::vector<int> &pix, float yaw, std::vector<View> &out) const {
        if (pix.size() < 60) return;
        constexpr int width = 2 * dx + 1;
        for (int z = -dz; z <= dz; ++z)
            for (int y = -dx; y <= dx; ++y) {
                uint16_t row[width] = {};
                const auto *base = field.data();
                const int shift = idx(-dx, y, z);
#if defined(LIGHTNING_RELOCK_VECTORS)
                if constexpr (width == 15) {
                    // Field has one trailing byte of padding. Ignore lane
                    // 15. Widen every 63 samples, before 4 * 64 can wrap.
                    using Bytes = uint8_t __attribute__((vector_size(16)));
                    using Half = uint8_t __attribute__((vector_size(8)));
                    using Words = uint16_t __attribute__((vector_size(16)));
                    Words lo{}, hi{};
                    for (size_t first = 0; first < pix.size(); first += 63) {
                        Bytes sum{};
                        const size_t end = std::min(first + 63, pix.size());
                        for (size_t i = first; i != end; ++i) {
                            Bytes v;
                            std::memcpy(&v, base + (pix[i] + shift), sizeof v);
                            sum += v;
                        }
                        Half a, b;
                        std::memcpy(&a, &sum, sizeof a);
                        std::memcpy(&b, reinterpret_cast<const uint8_t *>(&sum) + sizeof a, sizeof b);
                        lo += __builtin_convertvector(a, Words);
                        hi += __builtin_convertvector(b, Words);
                    }
                    std::memcpy(row, &lo, sizeof lo);
                    std::memcpy(row + 8, &hi, 7 * sizeof(uint16_t));
                } else
#endif
                {
#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
                    // Sampling with stride max(1, rays.size()/105) takes at most
                    // 209 rays. Each 16-bit lane therefore holds at most 209 * 4.
                    static_assert(width >= 8, "sweep requires at least eight columns");
                    constexpr int groups = (width + 7) / 8;
                    constexpr uint64_t mask = 0x00ff00ff00ff00ffULL;
                    uint64_t even[groups]{}, odd[groups]{};
                    for (int p : pix) {
                        const auto *v = base + (p + shift);
                        for (int g = 0; g < groups; ++g) {
                            // Overlap the final word with the previous one. Never
                            // read past the last scalar sample, even at a border.
                            const int first = std::min(8 * g, width - 8);
                            uint64_t word;
                            std::memcpy(&word, v + first, sizeof word);
                            even[g] += word & mask;
                            odd[g] += (word >> 8) & mask;
                        }
                    }
                    for (int g = 0; g < groups; ++g) {
                        const int first = std::min(8 * g, width - 8);
                        for (int k = 0; k < 4; ++k) {
                            // Repeated columns have identical sums. Assign, never add.
                            row[first + 2 * k] = uint16_t(even[g] >> (16 * k));
                            row[first + 2 * k + 1] = uint16_t(odd[g] >> (16 * k));
                        }
                    }
#else
                    for (int p : pix) {
                        const auto *v = base + (p + shift);
                        for (int x = 0; x < width; ++x) row[x] += v[x];
                    }
#endif
                }
                // Suppress adjacent samples along x before ranking.
                for (int x = 0; x < width; ++x) {
                    if ((x && row[x - 1] >= row[x]) || (x + 1 < width && row[x + 1] > row[x])) continue;
                    const float fit = .25f * row[x] / pix.size();
                    if (fit > .125f) out.push_back({Cell(x - dx, y, z) * 4, yaw, fit});
                }
            }
    }
};

// Keep spatially different explanations, including repeated corridors.
std::vector<View> distinct(std::vector<View> &peaks, int count, float radius, float angle) {
    const size_t n = std::min(peaks.size(), size_t(count * 60));
    std::partial_sort(peaks.begin(), peaks.begin() + n, peaks.end(),
                      [](const View &a, const View &b) { return a.fit > b.fit; });
    std::vector<View> out;
    for (size_t i = 0; i < n && int(out.size()) < count; ++i) {
        const auto &p = peaks[i];
        if (std::none_of(out.begin(), out.end(), [&](const View &q) { return sameView(q, p, radius, angle); }))
            out.push_back(p);
    }
    return out;
}

#if defined(LIGHTNING_RELOCK_VECTORS)
// The search window has five rows per plane. Load each row once,
// widening before any byte can saturate. The caller verifies that even
// the unused lanes in the last vector are within the allocated field.
template <int Step>
void scorePlane(const std::vector<int> &offsets, const uint8_t *field, int shift, int (&sums)[5][5]) {
    using Bytes = uint8_t __attribute__((vector_size(16)));
    using Half = uint8_t __attribute__((vector_size(8)));
    using Words = uint16_t __attribute__((vector_size(16)));
    Words total[5]{};
    for (size_t first = 0; first < offsets.size(); first += 63) {
        Bytes acc[5]{};
        const size_t end = std::min(first + 63, offsets.size());
        for (size_t i = first; i < end; ++i) {
            const auto *line = field + (offsets[i] + shift);
            for (int j = 0; j < 5; ++j) {
                Bytes v;
                std::memcpy(&v, line + j * Step * SearchField::n, sizeof v);
                acc[j] += v;
            }
        }
        for (int j = 0; j < 5; ++j) {
            if constexpr (Step == 1) {
                Half a;
                std::memcpy(&a, acc + j, sizeof a);
                total[j] += __builtin_convertvector(a, Words);
            } else {
                Words w;
                std::memcpy(&w, acc + j, sizeof w);
                total[j] += w & uint16_t(255);
            }
        }
    }
    for (int j = 0; j < 5; ++j)
        for (int i = 0; i < 5; ++i) sums[j][i] = total[j][i];
}
#endif

// Refinement and structure repeatedly visit the same sensor-frame
// heading at different places. Cache only quantised rays, never votes,
// poses or map data. The cache dies with the current scan.
struct HeadingCache {
    struct Ray {
        int8_t x, y, z;
        Cell cell() const { return {x, y, z}; }
    };
    // Input to revisit() is strictly within 25 m (100 cells). All search
    // headings lie on the quarter-degree grid. Unusual inputs fall back
    // to projection in the caller, without truncating or skipping rays.
    static constexpr size_t budget = 2u << 20;
    std::array<std::vector<Ray>, 1505> bins;
    size_t bytes = 0;

    const Cloud *source = nullptr;

    explicit HeadingCache(const Cloud &input) {
        if (input.empty() || input.size() > budget / sizeof(Ray)) return;
        for (const auto &p : input)
            if (!p.allFinite() || p.squaredNorm() > 900.f) return;
        source = &input;
    }

    const Ray *get(const Cloud &rays, float yaw) {
        if (&rays != source) return nullptr;
        if (!(yaw >= -188.f && yaw <= 188.f)) return nullptr;
        const int i = int(yaw * 4.f);
        if (.25f * i != yaw) return nullptr;
        auto &bin = bins[i + 752];
        if (!bin.empty()) return bin.data();
        if (rays.size() > (budget - bytes) / sizeof(Ray)) return nullptr;
        bytes += rays.size() * sizeof(Ray);
        const float c = std::cos(rad * yaw), s = std::sin(rad * yaw);
        bin.reserve(rays.size());
        for (const auto &q : rays) {
            const Cell p = SearchField::cell(spin(q, c, s));
            bin.push_back({int8_t(p.x()), int8_t(p.y()), int8_t(p.z())});
        }
        return bin.data();
    }
};

View refine(const View &v, const SearchField &field, const Cloud &rays, bool fine, HeadingCache *cache = nullptr) {
    View best;
    const int step = fine ? 1 : 2, extent = step * 2;
    const size_t stride = std::max<size_t>(1, rays.size() / (fine ? 550 : 150));
    const float spacing = fine ? .75f : 2.f;
    std::vector<int> offsets;
    const size_t total = (rays.size() + stride - 1) / stride;
    offsets.reserve(total);
    for (int k = -2; k <= 2; ++k) {
        const float yaw = v.yaw + k * spacing;
        const auto *bin = cache ? cache->get(rays, yaw) : nullptr;
        const float c = bin ? 0.f : std::cos(rad * yaw), s = bin ? 0.f : std::sin(rad * yaw);
        offsets.clear();
        for (size_t j = 0; j < rays.size(); j += stride) {
            const Cell p = (bin ? bin[j].cell() : SearchField::cell(spin(rays[j], c, s))) + v.cell;
            if (std::abs(p.x()) >= SearchField::n / 2 - extent || std::abs(p.y()) >= SearchField::n / 2 - extent ||
                std::abs(p.z()) >= SearchField::depth / 2 - extent)
                continue;
            offsets.push_back(SearchField::index(p) + int(field.density.size() / 2) +
                              (SearchField::n + 1) * SearchField::n / 2);
        }
        if (offsets.empty() || offsets.size() < total / 3) continue;
#if defined(LIGHTNING_RELOCK_VECTORS)
        const int limit = int(field.density.size()) - 16 - SearchField::index({-extent, extent, extent});
        const bool wide = *std::max_element(offsets.begin(), offsets.end()) <= limit;
#endif
        for (int z = -extent; z <= extent; z += step) {
            int sums[5][5]{};
            const int shift = SearchField::index({-extent, -extent, z});
#if defined(LIGHTNING_RELOCK_VECTORS)
            if (wide) {
                if (fine)
                    scorePlane<1>(offsets, field.density.data(), shift, sums);
                else
                    scorePlane<2>(offsets, field.density.data(), shift, sums);
            } else
#endif
            {
#if defined(__BYTE_ORDER__) && defined(__ORDER_LITTLE_ENDIAN__) && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
                uint64_t lanes[5]{};
                int last[5]{};
                // Group neighbouring rows. Each 16-bit lane accumulates at
                // most 4 * 1099 and the final load stays inside the field.
                if (fine) {
                    for (const int offset : offsets) {
                        const auto *line = field.density.data() + (offset + shift);
                        for (int j = 0; j < 5; ++j) {
                            const auto *p = line + j * SearchField::n;
                            uint32_t w;
                            std::memcpy(&w, p, sizeof w);
                            lanes[j] += (w & 0xff00ffu) | (uint64_t(w & 0xff00ff00u) << 24);
                            last[j] += p[4];
                        }
                    }
                } else {
                    for (const int offset : offsets) {
                        const auto *line = field.density.data() + (offset + shift);
                        for (int j = 0; j < 5; ++j) {
                            const auto *p = line + j * 2 * SearchField::n;
                            uint64_t w;
                            std::memcpy(&w, p, sizeof w);
                            lanes[j] += w & 0x00ff00ff00ff00ffULL;
                            last[j] += p[8];
                        }
                    }
                }
                for (int j = 0; j < 5; ++j) {
                    sums[j][0] = uint16_t(lanes[j]);
                    sums[j][1] = uint16_t(lanes[j] >> (fine ? 32 : 16));
                    sums[j][2] = uint16_t(lanes[j] >> (fine ? 16 : 32));
                    sums[j][3] = uint16_t(lanes[j] >> 48);
                    sums[j][4] = last[j];
                }
#else
                for (const int offset : offsets)
                    for (int j = 0; j < 5; ++j)
                        for (int i = 0; i < 5; ++i)
                            sums[j][i] += field.density[offset + shift + (j * SearchField::n + i) * step];
#endif
            }
            for (int j = 0; j < 5; ++j)
                for (int i = 0; i < 5; ++i) {
                    const float fit = .25f * sums[j][i] / total;
                    if (fit > best.fit) best = {v.cell + Cell(i * step - extent, j * step - extent, z), yaw, fit};
                }
        }
    }
    return best;
}

struct Bounds {
    Vec3f last = Vec3f::Zero();
    float age = 1.e6f;
    float turn = 0.f;
    Vec3f forward = Vec3f::UnitX();
    Vec3f velocity = Vec3f::Zero();
    bool coast = false, validate = false, retry = false, fallback = false;
    float heading_uncertainty = 0.f;
    float cost(const View &v, const Vec3f &center) const {
        if (!coast || age <= .01f || age > 25.f) return 0.f;
        const Vec3f delta = v.cell.cast<float>() / SearchField::scale + center - last;
        const float heading = std::abs(std::remainder(v.yaw * rad - turn, 360.f * rad));
        if (age < 6.6f && heading_uncertainty == 0.f) {
            const float drift = (delta - velocity * age).norm() / (.48f + age * .43f);
            const float error = heading / (.12f + .15f * age);
            return .059f * std::log1p(.65f * drift * drift) +
                   (.006f + .022f * std::min(1.f, velocity.head<2>().norm())) * std::log1p(error * error);
        }
        const float denom = .48f + age * (velocity.head<2>().norm() > .6f ? .30f : .65f);
        const float drift = (delta - velocity * age).norm() / denom;
        if (heading_uncertainty > 0.f) {
            const float correction = std::abs(std::remainder(v.yaw * rad, 360.f * rad));
            return .22f * std::log1p(.92f * drift * drift) +
                   .08f * std::log1p(std::pow(correction / heading_uncertainty, 2.f));
        }
        const float a = std::remainder(v.yaw * rad - turn, 360.f * rad);
        const float speed = velocity.head<2>().norm();
        if (speed < .45f && validate && age > 10.f) {
            const float behind = std::max(0.f, -forward.dot(delta));
            const float normal = delta.z() - forward.z() * forward.dot(delta);
            return .022f * std::log1p(.48f * drift * drift) + .011f * heading +
                   .12f * std::log1p(.28f * behind * behind) + .065f * std::log1p(.64f * normal * normal);
        }
        if (speed < .45f) return .046f * std::log1p(.48f * drift * drift) + .015f * std::log1p(heading * heading);
        const float u = heading < .05f ? 1.f : std::sin(a) / a;
        const float w = heading < .05f ? .5f * a : (1.f - std::cos(a)) / a;
        const float x = delta.head<2>().dot(velocity.head<2>()) / speed;
        const float y = (-delta.x() * velocity.y() + delta.y() * velocity.x()) / speed;
        const float along = .68f + age * .39f;
        const float across = .70f + age * (.15f + .145f * heading);
        const float h = .64f + age * .17f;
        const float dx = (x - age * speed * u) / along, dy = (y - age * speed * w) / across;
        const bool ramp = validate && !fallback && age > 6.6f && std::abs(forward.z()) > .12f;
        return ((ramp                                  ? .165f
                 : validate && age > 10.f && !fallback ? .142f
                                                       : .107f) *
                    std::log1p(.72f * (dx * dx + dy * dy)) +
                .016f * heading + .046f * std::log1p(delta.z() * delta.z() / (h * h)));
    }
    bool possible(const View &v, const Vec3f &center, float slack = 0.f) const {
        if (age <= 0.f || age > 25.f) return true;
        const float d = (v.cell.cast<float>() / SearchField::scale + center - last).norm();
        const float angle = std::abs(std::remainder(v.yaw * rad - turn, 360.f * rad));
        // Repeating an ambiguous fit is not an outage. With live scans a
        // fresh local conflict cannot turn into a several-aisle move just
        // because validation takes a few seconds. Bound the reachable
        // set from the last independent velocity, not the disputed poses.
        const float speed = retry && !coast && age < 8.f ? std::clamp(velocity.norm() + 1.05f, 1.85f, 3.7f) : 3.7f;
        return d <= .59f + speed * age + slack && angle < .15f + 2.2f * age + .12f * slack;
    }
};

// A laser hit behind many mapped surfaces is evidence *against* the pose.
// A shorter live ray is not: it could have hit a newly arrived object.
// Index directions on a small cube map. Reuse it for all candidate poses.
class Sight {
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
    explicit Sight(const Cloud &rays) : slots(6 * n * n, -1) {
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

float structure(const View &v, const SearchField &field, const Cloud &rays, HeadingCache *cache = nullptr) {
    const auto *bin = cache ? cache->get(rays, v.yaw) : nullptr;
    const float a = rad * v.yaw, ca = bin ? 0.f : std::cos(a), sa = bin ? 0.f : std::sin(a);
    float hit = 0.f, weight = 0.f;
    for (size_t j = 0; j != rays.size(); ++j) {
        const auto &q = rays[j];
        const Cell d = (bin ? bin[j].cell() : SearchField::cell(spin(q, ca, sa))) + v.cell;
        if (std::abs(d.x()) >= SearchField::n / 2 || std::abs(d.y()) >= SearchField::n / 2 ||
            std::abs(d.z()) >= SearchField::depth / 2)
            continue;
        const uint8_t s =
            field.density[field.density.size() / 2 + (SearchField::n + 1) * SearchField::n / 2 + SearchField::index(d)];
        float w = q.z() > .20f ? 1.f : .075f;
        hit += w * (s >= 2 ? 1.f : .4f * s);
        weight += w;
    }
    return hit / (weight + 30.f);
}

// The search translates points to the local grid in place. Keep the input
// snapshot immutable if a second attitude hypothesis is required.
Match locate(Cloud points, const Cloud &scan, const Bounds &limits) {
    Cloud rays;
    for (const auto &p : scan)
        if (p.allFinite() && p.squaredNorm() >= 4.f && p.squaredNorm() < 625.f) rays.push_back(p);
    if (points.size() < 900 || rays.size() < 240) return {};
    Vec3f center;
    for (int k = 0; k < 3; ++k) center[k] = medianAxis(points, k, 1200);
    if (limits.coast && limits.age > 6.f && limits.age < 25.f)
        center.head<2>() = (limits.last + limits.velocity * std::min(10.f, .55f * limits.age)).head<2>();
    center.z() -= medianAxis(rays, 2, rays.size());
    if (limits.fallback) center.z() = limits.last.z();
    for (auto &p : points) p -= center;
    std::vector<View> peaks;
    Survey grid(points);
    for (int k = -180; k < 180; k += 6) grid.sweep<18, 5>(Survey::project<5>(rays, k), k, peaks);
    // Prune unreachable peaks *before* truncation so that strong but
    // distant repetitions cannot remove the correct bay from the shortlist.
    auto prune = [&](std::vector<View> &v, float slack) {
        v.erase(std::remove_if(v.begin(), v.end(), [&](const View &p) { return !limits.possible(p, center, slack); }),
                v.end());
        if (limits.coast)
            for (auto &p : v) p.fit -= limits.cost(p, center);
    };
    prune(peaks, 1.5f);
    auto selected = distinct(peaks, limits.fallback ? 1152 : (limits.validate ? 176 : 80), 6.f, 9.f);
    std::unique_ptr<Sight> survey;
    Cloud mini;
    auto rank = [&](float weight) {
        for (auto &p : selected) p.fit += weight * survey->score(mini, p.cell.cast<float>() / 4.f, rad * p.yaw, true);
    };
    if (limits.fallback) {
        survey = std::make_unique<Sight>(scan);
        for (size_t j = 0; j < points.size(); j += std::max<size_t>(1, points.size() / 1200)) mini.push_back(points[j]);
        rank(2.6f);
        selected = distinct(selected, 160, 6.f, 9.f);
    }
    SearchField field(points);
    for (auto &p : selected) p = refine(p, field, rays, false);
    prune(selected, .56f);
    if (limits.fallback) rank(1.1f);
    selected = distinct(selected, limits.fallback ? 80 : (limits.validate ? 52 : 20), 4.f, 7.f);
    for (auto &p : selected) p = refine(p, field, rays, true);
    prune(selected, 0.f);
    if (limits.validate) {
        selected = distinct(selected, limits.fallback ? 80 : 48, 4.f, 7.f);
        const Sight sight(scan);
        const float weight = limits.fallback ? 1.f : .46f;
        const float geometry = !limits.retry && !limits.fallback && limits.heading_uncertainty == 0.f &&
                                       limits.age > 6.6f && std::abs(limits.forward.z()) > .12f &&
                                       limits.velocity.head<2>().norm() > .45f
                                   ? .37f
                                   : 0.f;
        for (auto &p : selected) {
            const auto from = p.cell.cast<float>() / SearchField::scale;
            p.sight = sight.score(points, from, rad * p.yaw);
            p.fit += weight * p.sight;
            if (geometry) p.fit += geometry * structure(p, field, rays);
            if (limits.fallback && p.sight < .46f) p.fit -= .19f;
        }
        selected = distinct(selected, 2, 4.f, 7.f);
        if (selected.empty()) return {};
        const auto &v = selected[0];
        const float overlap =
            v.fit + limits.cost(v, center) - weight * v.sight - (geometry ? geometry * structure(v, field, rays) : 0.f);
        const float margin = selected.size() > 1 ? v.fit - selected[1].fit : .10f;
        // In an extended corridor the two best poses may agree in
        // heading and differ by just one repeated plane. Break that
        // ambiguity only if elevated structure singles out one of them.
        if (!geometry && !limits.fallback && !limits.retry && limits.velocity.head<2>().norm() > .45f &&
            selected.size() > 1 && margin < .03f && (v.cell - selected[1].cell).norm() < 15.f &&
            std::abs(std::remainder(v.yaw - selected[1].yaw, 360.f)) < 6.f) {
            const float a = structure(v, field, rays), b = structure(selected[1], field, rays);
            const auto &best = a >= b ? v : selected[1];
            const float separation = .5f * std::abs(a - b) - margin;
            if (best.sight > .30f && std::max(a, b) > .36f && separation > .03f && limits.cost(best, center) < .15f) {
                const float support = best.fit + limits.cost(best, center) - weight * best.sight;
                return {center + best.cell.cast<float>() / SearchField::scale, rad * best.yaw, support,
                        support - separation, best.sight};
            }
        }
        const float need =
            limits.retry ? .51f
                         : (limits.fallback
                                ? .46f
                                : (limits.age < 10.f ? .32f
                                                     : (limits.cost(v, center) < .15f &&
                                                                limits.velocity.head<2>().norm() > .45f && margin > .03f
                                                            ? .344f
                                                            : .434f)));
        return {center + v.cell.cast<float>() / SearchField::scale, rad * v.yaw, v.sight >= need ? overlap : 0.f,
                overlap - margin, v.sight};
    }
    selected = distinct(selected, 2, 4.f, 7.f);
    if (selected.empty()) return {};
    const auto &v = selected[0];
    return {center + v.cell.cast<float>() / SearchField::scale, rad * v.yaw, v.fit + limits.cost(v, center),
            selected.size() < 2 ? 0.f : selected[1].fit + limits.cost(v, center)};
}

// Estimate a local support plane for *search only*. Requiring spread in
// both horizontal directions rules out a single step edge or narrow rail.
// Never constrain the filter's altitude or assume a level robot.
bool supportPlane(const Cloud &points, const Vec3f &origin, Eigen::Matrix3f &basis) {
    Cloud local;
    local.reserve(1600);
    const size_t stride = std::max<size_t>(1, points.size() / 6400);
    for (size_t j = 0; j < points.size(); j += stride) {
        const Vec3f q = points[j] - origin;
        if (q.z() < .45f && q.z() > -2.5f && q.squaredNorm() > 1.44f && q.squaredNorm() < 121.f) local.push_back(q);
    }
    if (local.size() < 100) return false;
    // Deterministic triplets, followed by truncated least squares.
    unsigned random = 981719u;
    auto take = [&]() -> const Vec3f & {
        random = 1664525u * random + 1013904223u;
        return local[random % local.size()];
    };
    Vec3f best = Vec3f::Zero();
    int hits = 0;
    for (int j = 0; j < 900; ++j) {
        const auto &p = take();
        const auto &q = take();
        const auto &r = take();
        Vec3f u = (p - q).cross(p - r);
        if (std::abs(u.z()) < .5f) continue;
        u /= u.z();
        if (u.head<2>().squaredNorm() > .045f) continue;
        const float h = -u.dot(p);
        if (h < .1f || h > 1.6f) continue;
        int count = 0;
        for (const auto &v : local) count += std::abs(u.dot(v) + h) < .06f;
        if (count > hits) {
            hits = count;
            best = Vec3f(u.x(), u.y(), h);
        }
    }
    if (hits < 80 || hits * 6 < int(local.size())) return false;
    for (int pass = 0; pass < 3; ++pass) {
        Eigen::Matrix3f A = Eigen::Matrix3f::Zero();
        Vec3f b = Vec3f::Zero();
        for (const Vec3f &p : local) {
            const Vec3f xy1(p.x(), p.y(), 1.f);
            if (std::abs(best.dot(xy1) + p.z()) > .06f) continue;
            A.noalias() += xy1 * xy1.transpose();
            b -= p.z() * xy1;
        }
        if (A(2, 2) < 80.f || A.determinant() < .16f * A(2, 2) * A(2, 2) * A(2, 2)) return false;
        best = A.inverse() * b;
        if (!best.allFinite() || best.head<2>().squaredNorm() > .0225f) return false;
    }
    // Shortest rotation of the observed plane normal to z.
    const Vec3f n = Vec3f(best.x(), best.y(), 1.f).normalized();
    const Vec3f v = n.cross(Vec3f::UnitZ());
    Eigen::Matrix3f K;
    K << 0.f, -v.z(), v.y(), v.z(), 0.f, -v.x(), -v.y(), v.x(), 0.f;
    basis = Eigen::Matrix3f::Identity() + K + K * K / (1.f + n.z());
    return true;
}

// Retrieve a pose without a position or yaw prior, from durable keyframes.
// A volume belongs to one anchor. Neighbouring keyframes add coverage, but
// the support ratio is always normalized by the same live returns.
struct AtlasPeak {
    static constexpr float min_overlap = .50f, min_visibility = .48f;
    static constexpr float sight_weight = .115f, separation = .18f;
    // Even perfect visibility cannot promote a peak below this bound
    // to a winner or to a veto of any admissible winner (allow for roundoff).
    static constexpr float rival_floor =
        (min_overlap + sight_weight * min_visibility) * (1.f - separation) - sight_weight - .0001f;
    Vec3f position;
    float yaw, overlap, visible, quality;
    int id;
};
// Immutable, pre-gap LIO views only. Keep the exact order, floating point
// transform and sample stride of each anchor. No live scan or search result
// is cached. At most 26 * 23 * 1200 xyz samples, released at landing.
struct AtlasSamples {
    static constexpr int limit = 26;
    int count = -1;
    struct Frame {
        Vec3f position;
        Cloud rotated;
    };
    std::map<int, Frame> frames;
};
template <class Center, class Fetch>
std::vector<AtlasPeak> revisit(const Cloud &scan, int count, Center center, Fetch fetch, AtlasSamples &atlas) {
    std::vector<AtlasPeak> out;
    Cloud rays;
    for (const Vec3f &q : scan)
        if (q.allFinite() && q.squaredNorm() > 4.f && q.squaredNorm() < 625.f) rays.push_back(q);
    if (count < 3 || rays.size() < 240) return out;
    const Sight sight(scan);
    // Reuse only live-ray offsets. All 60 headings, rival scores and
    // independent anchor volumes are still evaluated for every place.
    std::vector<std::vector<int>> headings;
    headings.reserve(60);
    for (int k = -180; k < 180; k += 6) headings.push_back(Survey::project<2>(rays, k));
    std::vector<Vec3f> used;
    const int stride = std::max(1, (count + 191) / 192);
    if (atlas.count != count) {
        atlas = {};
        atlas.count = count;
    }
    std::vector<View> peaks;
    Cloud points;
    points.reserve(23 * 1200);
    HeadingCache projection(rays);
    SearchField field;
    for (int j = 0; j < count && used.size() < AtlasSamples::limit; j += stride) {
        const Vec3f c = center(j);
        if (!c.allFinite() ||
            std::any_of(used.begin(), used.end(), [&](const Vec3f &p) { return (p - c).squaredNorm() < 121.f; }))
            continue;
        used.push_back(c);
        points.clear();
        for (int k = std::max(0, j - 11); k < std::min(count, j + 12); ++k) {
            if (!((center(k) - c).squaredNorm() < 225.f)) continue;
            auto [it, fresh] = atlas.frames.try_emplace(k);
            auto &frame = it->second;
            if (fresh) fetch(k, frame);
            if (frame.rotated.empty()) continue;
            const Vec3f delta = frame.position - c;
            for (const auto &p : frame.rotated) points.push_back(p + delta);
        }
        if (points.size() < 1600) continue;
        peaks.clear();
        Survey grid(points);
        for (int k = -180; k < 180; k += 6) grid.sweep<7, 2>(headings[(k + 180) / 6], k, peaks);
        auto selected = distinct(peaks, 54, 5.5f, 9.f);
        if (selected.empty()) continue;
        field.build(points);

        for (auto &p : selected) {
            p = refine(p, field, rays, false, &projection);
            p.fit += structure(p, field, rays, &projection);
        }
        selected = distinct(selected, 12, 4.f, 7.f);
        for (auto &p : selected) {
            p = refine(p, field, rays, true, &projection);
            p.fit = structure(p, field, rays, &projection) + .2f * p.fit;
        }
        for (const auto &p : distinct(selected, 6, 4.f, 6.f)) {
            if (p.fit < AtlasPeak::rival_floor) continue;
            const Vec3f delta = p.cell.cast<float>() / SearchField::scale;
            const float see = sight.score(points, delta, rad * p.yaw);
            out.push_back({c + delta, p.yaw * rad, p.fit, see, p.fit + AtlasPeak::sight_weight * see, j});
        }
    }
    std::sort(out.begin(), out.end(), [](const auto &a, const auto &b) { return a.quality > b.quality; });
    return out;
}

}  // namespace
struct LaserMapping::RelockState {
    bool export_quarantined = false;
    // Once a disconnected branch lands, keep the last proven grid and
    // its graph prefix immutable. Only the transactional export sees both.
    std::unique_ptr<IVoxType> layer;
    bool branched = false;
    size_t prefix = 0, retained = 0, cells = 0;
    size_t anchor = 0;
    Vec3d landing_origin = Vec3d::Zero();
    bool surveyed = false, bridge = false;
    Vec3d bridge_velocity = Vec3d::Zero();
    RecoverySeal seal;
    double checked_stamp = 0., checked_fit = 0.;
    uint64_t version = 0;
    std::vector<GravityOdometry::Anchor> anchors;
    // Body coordinates are common to the live and optimized poses at t.
    // An anchor transfer is a new integration segment, never a measured step.
    struct Level { double stamp, height; Vec3f body_up; unsigned segment; };
    std::vector<Level> levels;
    unsigned segment = 0;
    double tilt = 0.;
    int pending_anchor = -1;
    // Only the provisional branch may consume evidence collected since
    // this particular landing. A retry must not inherit these observations.
    struct LandingGravity {
        bool required = false;
        Vec3d sum = Vec3d::Zero(), home = Vec3d::Zero();
        double last = 0., first = 0., energy = 0., grace = 0.;
        int frames = 0, count = 0;
        double window() const { return required ? 3.2 + grace : 1.8; }
    } gravity;
    bool missing_motion = false, outage = false, disputed = false;
    Vec3d landing = Vec3d::Zero(), approach = Vec3d::Zero();
    // The keyframe log can be several seconds apart. Retain a short,
    // fixed-size trace of *trusted* observations for pre-gap velocity.
    struct Sample { double t = 0.; Vec3d p = Vec3d::Zero(); };
    std::array<Sample, 12> approach_trace{};
    std::size_t trace_next = 0;
    Vec3d forecast = Vec3d::Zero(), integrated_velocity = Vec3d::Zero();
    double integrated = 0.;
    bool chord_checked = false, incomplete = false, turn_candidate = false;
    bool hold = false, seeded = false, survey = false;
    double since = 0., last = 0., output = 0., good = 0., attempt = 0.;
    double fit = 0., rival = 0., cost = 0.;
    int votes = 0;
    unsigned adjacent_fits = 0;
    double reentry = 0.;
    double revisit_due = 0.;
    double retry_by = 0.;
    bool promising = false;
    float last_heading = 0.f;
    Vec3f first_place = Vec3f::Zero();
    bool preview = false;
    std::shared_ptr<IVoxType> patch, reference;
    AtlasSamples atlas;
    // Local coordinates only. No atlas lookups, keyframes, public poses
    // or export until a separate historical landing has been confirmed.
    struct Island {
        std::unique_ptr<IVoxType> grid;
        IslandCoverage imu;
        struct Slice { SE3 sensor; Cloud rays; };
        std::array<Slice, 8> slices;
        size_t next = 0;
        int tracked = 0;
        double saved = 0., stamp = 0.;
        SE3 local_at_seed, world_from_local;
        bool aligned = false;
    } island;
    // Already in the global frame, never used to validate their own landing.
    PointVector reintegration;
    int followups = 0;
    std::unique_ptr<IVoxType> scratch;
    ESKF::CovType healthy = ESKF::CovType::Identity();
    Vec3d velocity = Vec3d::Zero();
    Vec3d travel = Vec3d::Zero();
    Vec3d position = Vec3d::Zero(), reliable = Vec3d::Zero();
    SO3 orientation, reliable_attitude;
};

bool LaserMapping::RelockPending() const { return relock_ && relock_->hold; }

void LaserMapping::ObserveIslandIMU(bool coasted) {
    auto& island = relock_->island;
    if (!island.grid) return;
    if (coasted || measures_.imu_.empty()) {
        island.imu = {};
        return;
    }
    for (const auto& sample : measures_.imu_) {
        if (!sample) { island.imu = {}; continue; }
        island.imu.Observe(sample->timestamp, sample->angular_velocity.allFinite() &&
                                             sample->linear_acceleration.allFinite());
    }
}

size_t LaserMapping::HistorySize() const {
    return relock_ && relock_->branched ? relock_->prefix : all_keyframes_.size();
}

Keyframe::Ptr LaserMapping::GetKeyframe() const {
    // Do not send provisional vertices to loop closure or the live occupancy map.
    if (relock_ && relock_->branched) return relock_->prefix ? all_keyframes_[relock_->prefix - 1] : nullptr;
    return last_kf_;
}

LaserMapping::IVoxType *LaserMapping::RecoveryLayer() const {
    return relock_ ? relock_->layer.get() : nullptr;
}

void LaserMapping::ReleaseRecoveryLayer() {
    if (!RecoveryLayer()) return;
    auto &r = *relock_;
    LOG(INFO) << "RecoveryLayer discard " << r.layer->NumValidGrids() << " " << r.cells << " "
              << ivox_->NumValidGrids() << " " << r.version << " " << ivox_->Generation() << " "
              << r.prefix << " " << all_keyframes_.size();
    r.layer.reset();
    r.scratch.reset();
    PointVector().swap(r.reintegration);
}

void LaserMapping::QuarantineExport() {
    if (!relock_) relock_ = std::make_shared<RelockState>();
    relock_->export_quarantined = true;
    if (relock_->branched) {
        auto &r = *relock_;
        ReleaseRecoveryLayer();
        // The optimizer only owns the prefix. A failed transaction restores
        // its poses separately. Remove every suffix owner, including details.
        all_keyframes_.resize(r.prefix);
        if (detail_scans_.size() > r.prefix) detail_scans_.resize(r.prefix);
        if (upper_scans_.size() > r.prefix) upper_scans_.resize(r.prefix);
        if (export_tilt_.size() > r.prefix) export_tilt_.resize(r.prefix);
        recovered_map_.resize(r.retained);
        pending_scans_.clear();
        last_kf_ = r.prefix ? all_keyframes_.back() : nullptr;
        LOG(INFO) << "RecoveryLayer rollback " << r.prefix;
    }
}

bool LaserMapping::ExportQuarantined() const { return relock_ && relock_->export_quarantined; }

bool LaserMapping::RecoveryReady() const {
    if (!relock_ || !relock_->branched) return true;
    const auto &r = *relock_;
    // The terminal exporter releases both indices together. While tracking,
    // any mutation of the frozen parent invalidates the original votes.
    return r.seal.Ready() && (!r.layer || (ivox_ && ivox_->Generation() == r.version &&
                                           ivox_->NumValidGrids() == r.cells));
}

bool LaserMapping::AlignRecoveredFrames() {
    if (!relock_ || !relock_->branched) return true;
    const auto &r = *relock_;
    if (!r.seal.Ready() || r.anchor >= r.prefix || r.prefix >= all_keyframes_.size()) return false;
    // Transfer the correction at re-entry. Only a short local bridge with
    // agreement on both sides may extrapolate the last graph correction.
    const auto &anchor = all_keyframes_[r.anchor];
    const SE3 rigid = anchor->GetOptPose() * anchor->GetLIOPose().inverse();
    if (!rigid.matrix().allFinite() || !r.landing_origin.allFinite()) return false;
    const Vec3d target = rigid * r.landing_origin;
    unsigned votes = 0, local_votes = 0;
    const Vec3d base = anchor->GetLIOPose().translation();
    for (size_t i = 0; i < r.prefix; ++i) {
        const auto &p = all_keyframes_[i];
        const Vec3d location = p->GetLIOPose().translation();
        const double range2 = (location - base).squaredNorm();
        if (!location.allFinite()) return false;
        if (range2 < 1.) continue;
        // On a bridge use ALL nearby corrections as vetoes, including other
        // floors. Only observations near the trusted side count as support.
        if ((location - r.landing_origin).squaredNorm() > (r.bridge ? 400. : 100.) &&
            !(r.bridge && range2 <= 36.)) continue;
        const SE3 other = p->GetOptPose() * p->GetLIOPose().inverse();
        if (!other.matrix().allFinite() ||
            (other * r.landing_origin - target).norm() > (r.bridge ? .12 : .45) ||
            (rigid.so3().inverse() * other.so3()).log().norm() > (r.bridge ? .025 : .08)) return false;
        if (range2 <= 36.) ++local_votes;
        ++votes;
    }
    if ((!votes && r.surveyed) || (r.bridge && local_votes < 2)) return false;
    for (size_t i = r.prefix; i < all_keyframes_.size(); ++i) {
        const auto &kf = all_keyframes_[i];
        const SE3 pose = rigid * kf->GetLIOPose();
        if (!pose.matrix().allFinite()) return false;
        kf->SetOptPose(pose);
    }
    LOG(INFO) << "RecoveryLayer align " << r.anchor << " " << votes << " "
              << all_keyframes_.size() - r.prefix << " " << (target - r.landing_origin).norm();
    return true;
}

LaserMapping::IVoxType *LaserMapping::QuarantinedLayer(bool keep) {
    if (!relock_) return nullptr;
    if (!keep) {
        relock_->scratch.reset();
    } else if (!relock_->scratch) {
        auto options = ivox_options_;
        options.capacity_ = std::min<size_t>(options.capacity_, 65536);
        relock_->scratch = std::make_unique<IVoxType>(options);
    }
    return relock_->scratch.get();
}

LaserMapping::IVoxType *LaserMapping::QuarantinedLayer() const { return relock_ ? relock_->scratch.get() : nullptr; }

LaserMapping::IVoxType *LaserMapping::TrackingTarget() const {
    if (relock_ && relock_->hold && !relock_->seeded && relock_->island.grid)
        return relock_->island.grid.get();
    if (relock_ && relock_->patch && (relock_->hold || lidar_end_time_ < relock_->reentry - .65))
        return relock_->patch.get();
    if (relock_ && relock_->hold && relock_->reference) return relock_->reference.get();
    if (relock_ && !relock_->hold && relock_->scratch) return relock_->scratch.get();
    if (relock_ && !relock_->hold && relock_->layer) return relock_->layer.get();
    return ivox_.get();
}

double LaserMapping::MaxLevelTilt() const { return relock_ ? relock_->tilt : 0.; }

bool LaserMapping::LevelHeight(double stamp, double& height, Vec3d& body_up, unsigned& segment) const {
    if (!relock_) return false;
    const auto& v = relock_->levels;
    const auto it = std::lower_bound(v.begin(), v.end(), stamp,
                                     [](const auto& p, double t) { return p.stamp < t; });
    if (it == v.end() || it->stamp != stamp) return false;
    height = it->height;
    body_up = it->body_up.cast<double>();
    segment = it->segment;
    return true;
}

bool LaserMapping::UpdateLevel(bool trusted) {
    const auto& s = state_point_;
    const auto* anchor = relock_ && relock_->pending_anchor >= 0 ?
        &relock_->anchors[relock_->pending_anchor] : nullptr;
    if (!gravity_pose_.Update(s.timestamp_, s.pos_, s.rot_, s.grav_.vec_, s.ba_, trusted, anchor))
        return false;
    if (anchor) {
        relock_->pending_anchor = -1;
        ++relock_->segment;
        LOG(INFO) << "Level transfer " << std::setprecision(16) << s.timestamp_ << " " << relock_->segment;
    }
    if (!relock_) relock_ = std::make_shared<RelockState>();
    auto& v = relock_->levels;
    if (v.empty() || v.back().stamp < s.timestamp_) {
        const Vec3d up = gravity_pose_.orientation.inverse() * Vec3d::UnitZ();
        v.push_back({s.timestamp_, gravity_pose_.position.z(), up.cast<float>(), relock_->segment});
    } else {
        QuarantineExport();
    }
    return true;
}

void LaserMapping::RememberFix(double support) {
    if (!relock_) relock_ = std::make_shared<RelockState>();
    auto &r = *relock_;
    if (r.patch && !r.hold && lidar_end_time_ >= r.reentry - .65) r.patch.reset();
    if (r.branched && r.seal.Waiting() && !r.export_quarantined) {
        const bool clean = !r.hold && !witness_.Active() && !recovery_.samples && !r.scratch &&
                           support > .40 && r.checked_stamp == lidar_end_time_;
        r.seal.Observe(lidar_end_time_, clean ? r.checked_fit : 0.);
        LOG(INFO) << "RecoveryLayer proof " << r.seal.Elapsed(lidar_end_time_) << " "
                  << (clean ? r.checked_fit : 0.) << " " << r.seal.Count();
        if (r.seal.Ready() && r.bridge) {
            // Use the displacement over the independent observations. A
            // single, freshly reset IMU velocity is not a departure estimate.
            const double dt = r.seal.Elapsed(lidar_end_time_);
            const Vec3d departure = (state_point_.pos_ - r.landing_origin) / dt;
            if (!departure.allFinite() || (departure - r.bridge_velocity).norm() > .35 * r.bridge_velocity.norm()) {
                LOG(WARNING) << "Quarantine inconsistent departure";
                QuarantineExport();
            }
        }
        if (r.seal.Expired()) {
            LOG(WARNING) << "Quarantine missing independent post-gap support";
            QuarantineExport();
        }
    }
    if (!r.reintegration.empty()) {
        // Do not commit a disconnected traversal. After the five historical
        // votes, wait for ordinary, published observations against history
        // without the temporary tracker. Drop the batch on any new fault.
        const bool invalid = r.hold || r.export_quarantined || witness_.Active() || recovery_.samples ||
                             r.scratch || !r.reference || lidar_end_time_ > r.reentry + .40;
        const bool independent = !r.patch && support > .55 && !r.levels.empty() &&
                                 r.levels.back().stamp == lidar_end_time_;
        if (!invalid && independent) ++r.followups;
        if (invalid || lidar_end_time_ >= r.reentry) {
            const bool commit = !invalid && independent && r.followups >= 3 && r.seal.Ready();
            if (commit && r.layer) r.layer->AddPoints(r.reintegration, ivox_.get());
            LOG(INFO) << "RecoveryLayer staged " << r.followups << " "
                      << (commit && r.layer ? r.reintegration.size() : 0);
            PointVector().swap(r.reintegration);
        }
    }
    if (!r.hold && lidar_end_time_ >= r.reentry &&
        (r.export_quarantined || !r.seal.InWindow(lidar_end_time_))) r.reference.reset();
    r.output = state_point_.timestamp_;
    r.position = state_point_.pos_;
    r.orientation = state_point_.rot_;
    r.velocity = state_point_.vel_;
    if (!r.hold && !witness_.Active() && !recovery_.samples && support > .4) {
        r.good = r.output;
        if (gravity_pose_.stamp == r.good && gravity_pose_.refreshed && !all_keyframes_.empty() &&
            all_keyframes_.back()->GetState().timestamp_ == r.good) {
            if (!r.branched) r.anchors.push_back({r.position, gravity_pose_.position, gravity_pose_.up});
            if (!r.anchors.empty()) r.tilt = std::max(r.tilt, (gravity_pose_.up - r.anchors.front().up).norm());
        }
        r.approach_trace[r.trace_next] = {r.good, r.position};
        r.trace_next = (r.trace_next + 1) % r.approach_trace.size();
        r.healthy = kf_.GetP();
        r.reliable = r.position;
        r.travel = r.velocity;
        r.reliable_attitude = r.orientation;
    }
}

bool LaserMapping::ProbeRelock(const NavState &previous, double span, double coverage) {
    if (!relock_) relock_ = std::make_shared<RelockState>();
    auto &r = *relock_;
    const bool outlier = span > .04 && span < .46 && r.output > 0. &&
                         ((kf_.GetX().pos_ - r.position).norm() > .48 + 4.8 * span ||
                          (kf_.GetX().rot_.inverse() * r.orientation).log().norm() > .24 + 3.4 * span);
    const bool discontinuity =
        outlier ||
        (r.output > 0. && std::abs(r.output - previous.timestamp_) < .001 &&
         ((r.position - previous.pos_).norm() > .4 || (r.orientation.inverse() * previous.rot_).log().norm() > .12));
    const double interval = std::min(3.5, .75 + .32 * (r.attempt - r.since));
    const bool scheduled = r.hold && (lidar_end_time_ - r.attempt > (r.seeded ? r.gravity.window() : interval) ||
                                      (r.retry_by > 0. && lidar_end_time_ > r.retry_by));
    // Two consecutive strong but ambiguous global views can signal re-entry.
    // Add at most one mid-interval probe, preserving the original deadline
    // and all place, rival and independent confirmation requirements.
    const bool extra = r.hold && !r.seeded && !scheduled && r.revisit_due > 0. &&
                       lidar_end_time_ >= r.revisit_due && lidar_end_time_ - r.attempt <= 2.9;
    const bool retry = scheduled || extra;
    // Short gaps with usable inertial data keep the existing chord estimate.
    // A long interval with neither stream needs independent verification.
    // When the IMU has recovered at the scan boundary, keep the existing
    // joint-gap estimator. A stale end-of-scan pose needs a full survey.
    const bool blind = span >= 3.5 && measures_.imu_.size() < span * 40. &&
                       (measures_.imu_.empty() ||
                        (measures_.imu_.size() < 8 && lidar_end_time_ - measures_.imu_.back()->timestamp > .35));
    // A complete IMU stream can still drift quadratically during a lidar blackout.
    const auto &propagated = kf_.GetX();
    const bool sliding = span >= 2.6 && span <= 5. && measures_.imu_.size() > span * 120. &&
                         previous.vel_.norm() > .60 &&
                         (propagated.vel_ - propagated.rot_ * (previous.rot_.inverse() * previous.vel_)).norm() > .55;
    auto start_island = [&] {
        if (!r.hold || !r.outage || r.seeded || r.good <= 0. || r.since - r.good <= 20.) return;
        if (span > .45 || r.island.aligned) r.island = {};
        if (r.island.grid) return;
        auto bounded = ivox_options_;
        bounded.capacity_ = std::min<size_t>(bounded.capacity_, 8192);
        r.island.grid = std::make_unique<IVoxType>(bounded);
        auto local = kf_.GetX();
        local.pos_.setZero();
        local.vel_.setZero();
        kf_.ChangeX(local);
        kf_.ChangeP(r.healthy);
    };
    if (r.hold ? !retry : (span <= 5. && !sliding && !blind && !discontinuity)) {
        if (r.hold) start_island();
        return false;
    }
    if (!r.hold) {
        r.promising = false;
        r.adjacent_fits = 0;
        r.disputed = false;
        r.preview = false;
        r.outage = span > 5. || blind || sliding;
        if (r.outage && r.branched && !r.export_quarantined) {
            // A second unknown transform cannot share the first branch.
            LOG(WARNING) << "Quarantine unresolved second outage";
            QuarantineExport();
        }
        r.missing_motion =
            !discontinuity && (measures_.imu_.size() < span * 40. || (span > 10. && r.travel.head<2>().norm() < .45));
        // Count alone cannot distinguish a full stream from the tail of
        // a truncated queue. Keep a usable turn prior, but demand an
        // independent geometric check for any long unobserved segment.
        r.incomplete = r.missing_motion;
        r.approach.setZero();
        if (r.outage && r.missing_motion) {
            const auto n = r.approach_trace.size();
            for (std::size_t i = 1; i <= n; ++i) {
                const auto& obs = r.approach_trace[(r.trace_next + n - i) % n];
                const double dt = r.good - obs.t;
                if (dt < .55) continue;
                if (obs.t > 0. && dt < 1.1) r.approach = (r.reliable - obs.p) / dt;
                break;
            }
        }
        if (r.outage && !r.missing_motion && span > 2.5) {
            double stamp = lidar_end_time_ - span;
            for (const auto &imu : measures_.imu_) {
                if (imu->timestamp <= stamp || !imu->angular_velocity.allFinite()) continue;
                if (imu->timestamp - stamp > .35) r.incomplete = true;
                stamp = imu->timestamp;
            }
            if (lidar_end_time_ - stamp > .35) r.incomplete = true;
        }
        r.atlas = {};
        r.since = lidar_end_time_;
        witness_ = {};
        witness_.since = r.since;
        witness_.requires_history = true;
        LOG(WARNING) << "History hold " << std::setprecision(16) << r.since << " gap " << span << " coverage "
                     << coverage;
    }
    if (r.disputed && lidar_end_time_ - r.good <= 20.) return false;
    const bool pending = r.hold && r.gravity.required;
    r.turn_candidate = false;
    r.gravity = {};
    r.gravity.required = pending;
    // Never take a rejected landing (or a second blackout) back into
    // the local tracker as a valid relative-motion constraint.
    if (r.seeded || span > .45 || r.island.aligned) r.island = {};
    r.hold = true;
    r.seeded = false;
    r.patch.reset();
    r.reference.reset();
    r.survey = discontinuity || retry || span > 6.6 || measures_.imu_.size() < span * 40.;
    // Keep seed age (used for independent votes) separate from the next
    // regular survey. A rejected early hypothesis cannot delay that survey.
    r.retry_by = extra ? r.attempt + interval : 0.;
    if (!extra) r.attempt = lidar_end_time_;
    r.revisit_due = 0.;
    r.votes = 0;
    recovery_ = {};
    const auto tic = Clock::now();
    if (scan_down_body_->size() < 300) {
        r.promising = false;
        return false;
    }
    auto prior = kf_.GetX();
    r.integrated = 0.;
    if (r.outage && !r.incomplete && !retry && span > 2.5 && span < 18.) {
        r.forecast = prior.pos_;
        r.integrated_velocity = prior.vel_;
        r.integrated = span;
        // A long turn with continuous IMU can accumulate enough roll/pitch
        // error to reverse the velocity projected into the new heading.
        // Use this only as a tilt seed. A scan still needs a place match
        // and confirmation. Do not infer a turn across missing IMU.
        if (span > 6.6 && r.travel.norm() > .6) {
            const Vec3d advected = prior.rot_ * (r.reliable_attitude.inverse() * r.travel);
            const Vec3d dv = prior.vel_ - advected;
            const double heading = (prior.rot_ * r.reliable_attitude.inverse()).log().z();
            if (prior.vel_.dot(advected) < -.707 * prior.vel_.norm() * advected.norm() && std::abs(heading) > .785 &&
                dv.norm() < 5. && std::abs(dv.z()) < .35) {
                const Vec3d tilt = (1.75 / (9.81 * span)) * Vec3d(dv.y(), -dv.x(), 0.);
                prior.rot_ = SO3::exp(tilt) * prior.rot_;
            }
        }
    }
    const bool steep = r.missing_motion && (r.travel.head<2>().norm() > .45 || lidar_end_time_ - r.good < 10.) &&
                       lidar_end_time_ - r.good > 6.6 && prior.rot_.matrix()(2, 2) < std::cos(.119);
    const auto incoming = prior.rot_;
    if (steep) {
        const auto axis = prior.rot_.matrix().col(0).eval();
        prior.rot_ = SO3::exp(Vec3d(0., 0., std::atan2(axis.y(), axis.x())));
    }
    std::vector<Vec3f> rays;
    rays.reserve(scan_down_body_->size());
    const Mat3f R = (prior.rot_ * prior.offset_R_lidar_).matrix().cast<float>();
    const Vec3f t = (prior.rot_ * prior.offset_t_lidar_).cast<float>();
    for (const auto &pt : *scan_down_body_) rays.push_back(R * pt.getVector3fMap() + t);
    std::vector<Vec3f> recent;
    if (!r.survey) {
        const auto bridge = [&]() -> bool {
            // Retain the angular solution, remove the quadratic position component
            // consistent with a nearly constant acceleration error over the gap.
            const Vec3d advected = prior.rot_ * (previous.rot_.inverse() * previous.vel_);
            const Vec3d seed = prior.pos_ - .5 * span * (prior.vel_ - advected);
            if (!seed.allFinite() || (seed - previous.pos_).norm() > 4. * span + 1.) return false;
            ivox_->RecentSamples(seed.cast<float>(), recent);
            if (recent.size() < 900) return false;
            float margin = 0.f;
            const auto best = SearchField(recent).translate(rays, margin);
            r.fit = best.fit;
            r.rival = best.fit - margin;
            const Vec3d fix = seed + best.cell.cast<double>() / SearchField::scale;
            const Vec3d dv = (2. / span) * (fix - prior.pos_);
            r.seeded = best.fit > .245f && margin > .012f && (fix - previous.pos_).norm() <= 3.5 * span + .8 &&
                       (prior.vel_ + dv).norm() < 4.5;
            // With little rotation a weak longitudinal maximum can be a parallel wall.
            // Keep the inertial bridge for resolved peaks or a well observed corner.
            if (span > 5.65 && !r.incomplete &&
                (!r.seeded || (margin < .04f && std::abs((prior.rot_ * previous.rot_.inverse()).log().z()) < .55))) {
                r.seeded = false;
                return false;
            }
            if (r.seeded) {
                prior.pos_ = fix;
                prior.vel_ += dv;
                kf_.ChangeX(prior);
            }
            LOG(INFO) << "GapBridge " << std::setprecision(16) << lidar_end_time_ << " " << span << " " << best.fit
                      << " " << margin << " " << r.seeded << " " << fix.transpose() << " "
                      << std::chrono::duration<double, std::milli>(Clock::now() - tic).count();
            return r.seeded;
        };
        if (bridge()) return true;
        if (span <= 5.65 || r.incomplete) return false;
        r.survey = true;
        recent.clear();
    }
    if (r.survey) {
        Bounds limits;
        limits.last = r.reliable.cast<float>();
        limits.age = lidar_end_time_ - r.good;
        limits.turn = (r.reliable_attitude * prior.rot_.inverse()).log().z();
        limits.velocity = r.travel.cast<float>();
        limits.forward = r.reliable_attitude.matrix().col(0).cast<float>();
        // After a confirmed re-entry the covariance checkpoint can still be
        // on the far side of the gap. An adjacent pose jump must respect
        // motion since the last released pose, not the whole outage budget.
        const double adjacent = lidar_end_time_ - r.output;
        // During a hold only stationary map evidence can refresh the
        // search radius. Never extend it to the age of a stale checkpoint
        // when several consecutive scans already verify nearby motion.
        const bool refreshed = retry && !r.outage && !discontinuity && r.adjacent_fits >= 3 &&
                               (r.position - r.reliable).norm() < .60 + 3.8 * (r.output - r.good) &&
                               r.output > r.good && adjacent > .04 && adjacent < .46 && std::abs(adjacent - span) < .02;
        r.adjacent_fits = 0;
        if (((!retry && discontinuity) || refreshed) && !r.outage && r.output > r.good && adjacent > .04 &&
            adjacent < .46 && std::abs(adjacent - span) < .02) {
            limits.last = r.position.cast<float>();
            limits.age = adjacent;
            limits.turn = (r.orientation * prior.rot_.inverse()).log().z();
            limits.velocity = r.velocity.cast<float>();
            limits.forward = r.orientation.matrix().col(0).cast<float>();
        }
        // Use the final age after any adjacent-pose refresh. The
        // global search uses keyframes, never the local voxel sample.
        const bool global = limits.age > 20.f;
        if (!global) ivox_->RecentSamples(Vec3f::Zero(), recent);
        limits.coast = r.outage;
        limits.retry = retry && !refreshed;
        limits.validate = r.incomplete && limits.age >= 6.6f;
        Vec3d body = r.reliable_attitude.inverse() * r.travel;
        if (r.outage && !r.missing_motion && span > 6.6 && span < 24. && r.good > 0.) {
            auto rotation = r.reliable_attitude;
            Vec3d path = Vec3d::Zero();
            double stamp = r.good, observed = 0.;
            if (std::abs(body.x()) > .6 && body.tail<2>().norm() < .45) body.tail<2>().setZero();
            for (const auto &imu : measures_.imu_) {
                const double dt = std::min(lidar_end_time_, imu->timestamp) - stamp;
                if (dt <= 0. || !imu->angular_velocity.allFinite()) continue;
                path += dt * (rotation * body);
                const double part = std::min(.012, dt);
                rotation *= SO3::exp(part * (imu->angular_velocity - previous.bg_));
                stamp += dt;
                observed += part;
            }
            path += (lidar_end_time_ - stamp) * (rotation * body);
            if (observed > .55 * limits.age) {
                limits.velocity = (path / limits.age).cast<float>();
                limits.validate = true;
                limits.heading_uncertainty = .10f + .225f * std::max(0., limits.age - observed);
            }
        }
        // Long simultaneous outages can change roll and pitch as well as
        // heading. Compare the two neighbourhoods in their own tangent
        // frames and transform the winning full 3D hypothesis back.
        Mat3f local, map;
        const bool paired = !global && !steep && r.missing_motion && limits.age < 11.f &&
                            supportPlane(rays, Vec3f::Zero(), local) && supportPlane(recent, limits.last, map);
        if (paired) {
            for (auto &p : rays) p = local * p;
            for (auto &p : recent) p = limits.last + map * (p - limits.last);
            limits.velocity = map * limits.velocity;
        }
        if (!paired && !steep && r.missing_motion && limits.age <= 6.6f && prior.rot_.matrix()(2, 2) < std::cos(.12))
            limits.validate = true;
        Match m;
        bool boundary = false;
        if (global) {
            // No trustworthy displacement bound. Query pre-gap keyframes
            // directly. They can lie well outside the iVox eviction radius.
            const int count = int(HistorySize());
            auto center = [&](int i) -> Vec3f { return all_keyframes_[i]->GetLIOPose().translation().cast<float>(); };
            auto collect = [&](int i, const Vec3f &origin, Cloud &cloud, size_t limit, Vec3f *offset = nullptr) {
                const auto &view = all_keyframes_[i];
                const auto &past = view->GetState();
                if (past.timestamp_ >= r.since) return;
                const auto data = view->GetCloud();
                if (!data || data->empty()) return;
                const SE3 pose = view->GetLIOPose() * SE3(past.offset_R_lidar_, past.offset_t_lidar_);
                const Mat3f rot = pose.so3().matrix().cast<float>();
                const Vec3f pos = pose.translation().cast<float>() - origin;
                const size_t n = std::min(limit, data->size());
                if (offset) {
                    *offset = pos;
                    cloud.reserve(n);
                    for (size_t k = 0; k < n; ++k)
                        cloud.push_back(rot * data->points[k * data->size() / n].getVector3fMap());
                    return;
                }
                for (size_t k = 0; k < n; ++k)
                    cloud.push_back(rot * data->points[k * data->size() / n].getVector3fMap() + pos);
            };
            auto fetch = [&](int i, AtlasSamples::Frame &frame) {
                collect(i, Vec3f::Zero(), frame.rotated, 1200, &frame.position);
            };
            const auto axis = prior.rot_.matrix().col(0).eval();
            const auto level = SO3::exp(Vec3d(0., 0., std::atan2(axis.y(), axis.x())));
            const Mat3f tilt = (level * prior.rot_.inverse()).matrix().cast<float>();
            for (auto &p : rays) p = tilt * p;
            prior.rot_ = level;
            const auto peaks = revisit(rays, count, center, fetch, r.atlas);
            if (!peaks.empty()) {
                const auto &q = peaks.front();
                float gap = q.quality;
                for (const auto &v : peaks) {
                    if ((v.position - q.position).norm() > 3.f ||
                        std::abs(std::remainder(q.yaw - v.yaw, 360.f * rad)) > .23f) {
                        gap = q.quality - v.quality;
                        break;
                    }
                }
                m = {q.position, q.yaw, q.overlap, q.overlap - gap, q.visible};
                // A place near either end of the atlas may first be seen
                // through a narrow field of view. An extra survey cannot
                // authorize a pose or relax independent confirmation.
                const auto c = center(q.id);
                const bool emerging = r.island.tracked >= 6 && q.visible > .40f &&
                                      q.overlap > .50f && gap > .015f;
                boundary = ((q.visible > .48f && q.overlap > .38f) || emerging) &&
                           std::min((c - center(0)).norm(), (c - center(count - 1)).norm()) < 22.f;
                LOG(INFO) << "RecoveryCheck " << std::setprecision(16) << lidar_end_time_ << " " << q.id << " "
                          << gap << " " << q.visible << " " << q.overlap;
                // Test distinctiveness relative to the complete hypothesis, not
                // just an absolute score. Repeated ramp bays can each match
                // almost every high return and still be mutually ambiguous.
                if (q.overlap > AtlasPeak::min_overlap && q.visible > AtlasPeak::min_visibility &&
                    gap > AtlasPeak::separation * q.quality) {
                    // Rebuild a read-only witness at higher resolution.
                    // Separate it from subsequent provisional observations.
                    Cloud evidence;
                    for (int k = std::max(0, q.id - 11); k < std::min(count, q.id + 12); ++k)
                        if ((center(k) - q.position).squaredNorm() < 144.f) collect(k, Vec3f::Zero(), evidence, 4300);
                    PointVector pts;
                    pts.reserve(evidence.size());
                    for (const auto &p : evidence)
                        if (p.allFinite()) {
                            PointType hit{};
                            hit.getVector3fMap() = p;
                            pts.push_back(hit);
                        }
                    auto options = ivox_options_;
                    options.capacity_ = 32768;
                    r.reference = std::make_shared<IVoxType>(options);
                    r.reference->AddPoints(pts);
                }
            }
        } else
            m = locate(recent, rays, limits);
        // After a blind climb/descent the stale pitch can align a different
        // stair. Only challenge a weak, unlevelled match. Prefer a level
        // hypothesis if the observed free space independently favours it.
        if (!global && !paired && !steep && r.missing_motion && limits.age <= 6.6f &&
            prior.rot_.matrix()(2, 2) < std::cos(.12) && m.sight < .62f) {
            const auto axis = prior.rot_.matrix().col(0).eval();
            const auto level = SO3::exp(Vec3d(0., 0., std::atan2(axis.y(), axis.x())));
            const Mat3f tilt = (level * prior.rot_.inverse()).matrix().cast<float>();
            for (auto &p : rays) p = tilt * p;
            const Match alternative = locate(recent, rays, limits);

            if (alternative.sight > m.sight + .10f && alternative.fit > .2f &&
                alternative.fit + .6f * alternative.sight > m.fit + .6f * m.sight &&
                alternative.fit > alternative.rival + .014f) {
                prior.rot_ = level;
                m = alternative;
            }
        }
        // A repeated bay may match the floor and still contradict the
        // direction of travel. Challenge only a candidate that would have
        // been vetoed. The second search ranks free space before pruning.
        if (!global && paired && !retry && limits.validate && limits.age >= 6.6 && m.sight < .53f &&
            m.fit - m.rival < .05f && (m.position - limits.last).norm() < .9f * limits.age) {
            auto other = limits;
            other.fallback = true;
            const auto challenger = locate(recent, rays, other);
            LOG(INFO) << "RecoveryCheck bay " << challenger.position.transpose() << " "
                      << challenger.fit << " " << challenger.rival << " " << challenger.sight;
            const float separation = challenger.fit - challenger.rival;
            const bool visible = challenger.sight > std::max(.5f, m.sight + .12f) ||
                (challenger.sight > .60f && challenger.sight > m.sight + .08f && separation > .08f);
            if (visible && challenger.fit > .20f && separation > .04f) {
                m = challenger;
                limits.fallback = true;
            }
        }
        if (!global && limits.validate && limits.age >= 11. && !retry && m.fit <= .174f) {
            const auto axis = prior.rot_.matrix().col(0).eval();
            const auto level = (!steep && m.sight > .275f && m.sight < .42f && std::abs(m.yaw) < .42f)
                                   ? prior.rot_
                                   : SO3::exp(Vec3d(0., 0., std::atan2(axis.y(), axis.x())));
            const Mat3f tilt = (level * prior.rot_.inverse()).matrix().cast<float>();
            if ((level.inverse() * prior.rot_).log().norm() > .001)
                for (auto &p : rays) p = tilt * p;
            prior.rot_ = level;
            limits.fallback = true;
            m = locate(recent, rays, limits);
        }
        bool contested = false;
        // Whenever we discard a moving prior's pitch or roll, compare the
        // incoming attitude on the same rays, even on the first survey.
        if (!global && steep && !retry && limits.velocity.head<2>().norm() > .45f) {
            // The grade may continue through the outage. Do not discard
            // the original pitch until both hypotheses face the same map.
            const Mat3f tilt = (incoming * prior.rot_.inverse()).matrix().cast<float>();
            for (auto &p : rays) p = tilt * p;
            Bounds slope = limits;
            slope.fallback = false;
            const Match other = locate(recent, rays, slope);
            auto quality = [&](const Match &q) {
                const float dx = (q.position - limits.last - limits.velocity * limits.age).norm();
                return q.fit + .46f * q.sight - .16f * std::log1p(dx * dx / (.09f * limits.age * limits.age));
            };
            LOG(INFO) << "GapSlope " << other.fit << " " << other.rival << " " << other.sight << " "
                      << other.position.transpose() << " " << quality(other) << " " << quality(m);
            if (other.fit > .23f && other.fit > other.rival + .003f && quality(other) > quality(m) + .045f) {
                prior.rot_ = incoming;
                m = other;
                limits.fallback = false;
            } else if (other.fit > m.fit + .08f && other.sight >= m.sight &&
                       (other.position - m.position).norm() > 1.5f) {
                // The motion prior is the only reason a much weaker,
                // spatially inconsistent hypothesis would win.
                contested = true;
            }
        }
        if (paired) m.position = limits.last + map.transpose() * (m.position - limits.last);
        r.fit = m.fit;
        r.rival = m.rival;
        r.turn_candidate = paired && !retry && limits.validate && m.sight > .54f &&
                           m.fit > .30f && m.fit - m.rival > .075f;
        r.cost = std::chrono::duration<double, std::milli>(Clock::now() - tic).count();
        const bool far = r.outage && (limits.age > 6.6f || (!r.incomplete && limits.age > 5.65f));
        const bool clear_view =
            limits.fallback &&
            (m.sight > .58f || ((m.position - limits.last - limits.velocity * limits.age).norm() < limits.age * .92f &&
                                m.sight > .465f)) &&
            m.fit - m.rival > .033f;
        r.seeded = global ? bool(r.reference)
                          : m.fit > (far ? (clear_view ? .14f : .174f) : (m.sight > .7f ? .22f : .285f)) &&
                                m.fit - m.rival > (far ? .002f : .013f);
        // Near-complete gyro coverage provides a direction check independent
        // of place votes. A sharp turn between similar corridors can produce
        // a stable match behind the integrated direction of travel. Defer
        // only strong contradictions, never localize from this estimate.
        if (r.seeded && !global && r.integrated > 6.6 && limits.validate && limits.age > 0.f &&
            std::isfinite(limits.age) && limits.heading_uncertainty < .25f && limits.velocity.allFinite() &&
            m.position.allFinite() && limits.last.allFinite() && std::isfinite(limits.turn) &&
            std::abs(limits.turn) > .785f && limits.velocity.head<2>().norm() > .55f) {
            const Vec3f chord = (m.position - limits.last) / limits.age;
            const float along = chord.head<2>().dot(limits.velocity.head<2>().normalized());
            if (along < -.15f && (chord - limits.velocity).head<2>().norm() > .8f) contested = true;
        }
        // A retry has no fresh motion anchor. A tied alternate bay
        // remains ambiguous even if both support the next few scans.
        if (contested) {
            r.seeded = false;
            r.disputed = true;
        }
        const double elapsed = lidar_end_time_ - r.since;
        const bool agrees = r.preview && !r.incomplete && std::abs(m.yaw) < .085f && elapsed < 1.8 &&
                            (m.position - r.first_place).norm() < .2 + 2.1 * elapsed;
        if (!global && !retry && std::abs(m.yaw) < .085f) {
            r.preview = true;
            r.first_place = m.position;
        }
        const bool leap = retry && !r.outage && !discontinuity && adjacent > .04 && adjacent < .46 &&
                          (m.position - r.position.cast<float>()).norm() > .6 + 4. * adjacent;
        if (!global && retry && (r.incomplete || far || leap) && !agrees && m.fit - m.rival < .04f) r.seeded = false;
        if (!global && far && r.missing_motion &&
            ((std::abs(m.yaw) > 1.35f && m.sight < .58f) ||
             (m.fit - m.rival < .035f && m.sight < .53f && (m.position - limits.last).norm() < .9f * limits.age))) {
            r.seeded = false;
            r.disputed = true;
        }
        if (!global && limits.validate && limits.age > 10.f) {
            const float reach = (m.position - limits.last).norm();
            if (limits.velocity.head<2>().norm() < .45f &&
                (m.fit - m.rival < .047f || (reach < limits.age * .24f && m.sight < .69f)))
                r.seeded = false;
            if (limits.fallback && m.sight < .58f && std::abs(m.yaw) > 1.35f) r.seeded = false;
        }
        if (!extra) {
            const bool promising = global && r.outage && !r.seeded && r.good > 0. && r.since - r.good > 20. &&
                                   m.fit > .50f && m.sight > .48f;
            if (r.promising && promising && std::cos(m.yaw - r.last_heading) > .88 &&
                lidar_end_time_ - r.since > 8.6)
                r.revisit_due = lidar_end_time_ + (r.island.tracked >= 6 && boundary ? .50 : 2.20);
            if (boundary && !r.seeded && r.outage && limits.age > 20.f && r.revisit_due == 0.) {
                // Recheck a distinct partial view before it leaves the sensor's field.
                // This changes the polling interval only. Landing still needs fresh votes.
                const bool partial = r.island.tracked >= 6 && m.fit > .70f && m.sight > .50f &&
                                     m.fit - m.rival > .08f;
                r.revisit_due = lidar_end_time_ + ((m.fit > .50f && m.sight > .55f) || partial ? .60 :
                                                   r.island.tracked >= 6 && m.fit > .45f ? 1.45 : 2.05);
            }
            r.promising = promising;
            r.last_heading = m.yaw;
        } else {
            if (r.seeded) r.attempt = lidar_end_time_;
            r.promising = false;
        }
        if (r.seeded) {
            r.atlas = {};
            auto spin = SO3::exp(Vec3d(0., 0., m.yaw));
            if (paired)
                spin = SO3(Eigen::Quaterniond(map.cast<double>()).normalized()).inverse() * spin *
                       SO3(Eigen::Quaterniond(local.cast<double>()).normalized());
            prior.pos_ = m.position.cast<double>();
            prior.rot_ = spin * prior.rot_;
            if (global && r.island.grid && r.island.tracked >= 6 && span > .04 && span < .35 &&
                kf_.GetX().vel_.norm() < 3.8) {
                auto &island = r.island;
                island.local_at_seed = kf_.GetX().GetPose();
                island.world_from_local = prior.GetPose() * island.local_at_seed.inverse();
                island.aligned = true;
                prior.vel_ = island.world_from_local.so3() * kf_.GetX().vel_;
                island.grid.reset();
            } else if (r.outage) prior.vel_ = prior.rot_ * body;
            else
                prior.vel_ = spin * prior.vel_;
            if (prior.vel_.norm() > 4.5) prior.vel_.setZero();
            // Once tilt is disputed a new seed must bring fresh evidence,
            // including a retry from a different part of the map.
            if (r.gravity.required || (!retry && !global && far && r.missing_motion && !paired &&
                                       (steep || m.fit - m.rival < .04f))) {
                r.gravity.required = true;
                r.gravity.home = gravity_pose_.up;
                r.gravity.last = r.attempt;
            }
            if (far) {
                // The world pose now comes from the survey. Do not let its
                // innovation update velocity or biases through stale cross-terms
                // accumulated along a discarded prediction.
                auto P = r.good > 0. ? r.healthy : kf_.GetP();
                for (int i : {0, 1, 2, 3, 4, 5, 12, 13, 14}) {
                    P.row(i).setZero();
                    P.col(i).setZero();
                    P(i, i) = i < 3 ? .025 : (i < 6 ? .0007 : .04);
                }
                kf_.ChangeP(P);
            }
            kf_.ChangeX(prior);
        }
        if (r.seeded && !r.island.aligned) r.island = {};
        if (global) start_island();
        LOG(INFO) << "GapSurvey " << std::setprecision(16) << lidar_end_time_ << " " << r.fit << " " << r.rival << " "
                  << r.seeded << " " << m.position.transpose() << " " << m.yaw << " " << r.cost << " " << paired << " "
                  << m.sight;
        if (!r.seeded)
            LOG(INFO) << "GapPlace " << std::setprecision(16) << lidar_end_time_ << " -2 " << r.fit << " 0 " << r.rival
                      << " 0 " << r.cost << " 0 " << all_keyframes_.size();
        return r.seeded;
    }
    return false;
}

// The search scan never counts as a confirmation. Both partitions of
// subsequent observations must agree with the still-frozen local map.
bool LaserMapping::GuardRelock(double span, double support, bool &jumped, bool &continuation) {
    if (!relock_) return false;
    auto &r = *relock_;
    const bool fresh = r.output > 0. && !jumped && !recovery_.samples && span >= .045 && span < .48 &&
                       (!r.hold || (r.seeded && lidar_end_time_ > r.attempt + .045));
    // Check the committed transform against the last inlier planes.
    // A large match count says nothing about a later, inconsistent pose.
    bool stale = false, invalidated = false;
    if (fresh && effect_feat_num_ >= 120 && support > .22) {
        const SE3 sensor = state_point_.GetPose() * SE3(state_point_.offset_R_lidar_, state_point_.offset_t_lidar_);
        const Mat3f R = sensor.so3().matrix().cast<float>();
        const Vec3f t = sensor.translation().cast<float>();
        double old = 0., final = 0., change = 0.;
        int n = 0;
        for (int i = 0; i < effect_feat_num_; i += 1 + effect_feat_num_ / 256) {
            const auto &p = corr_pts_[i], &plane = corr_norm_[i];
            const Vec3f world = R * p.head<3>() + t;
            const float e = plane.head<3>().dot(world) + plane[3];
            old += std::min(.24f, std::abs(p[3]));
            final += std::min(.24f, std::abs(e));
            change += std::min(.24f, std::abs(e - p[3]));
            ++n;
        }
        stale = change > .017 * n && final > 1.11 * old + .006 * n;
        invalidated = stale && (r.hold || change > .060 * n);
        if (stale)
            LOG(INFO) << "GapSurface " << std::setprecision(16) << lidar_end_time_ << " " << old / n << " " << final / n
                      << " " << change / n;
    }
    if (fresh) {
        // A good IEKF inlier count can belong to a stale linearisation.
        // Use one held map and the same rays to challenge the final solution.
        const double correction = (state_point_.pos_ - predicted_tilt_.pos_).norm();
        const double turn = (state_point_.rot_.inverse() * predicted_tilt_.rot_).log().norm();
        auto error = [&](const NavState &s) {
            return (s.pos_ - r.position - .5 * span * (r.velocity + s.vel_)).norm();
        };
        const double residual = error(state_point_);
        const bool abrupt = (state_point_.pos_ - r.position).norm() > .32 + 4. * span || residual > .28 + .6 * span ||
                            turn > .21 || (turn > .10 && residual > .1);
        const bool suspect =
            stale || abrupt || (residual > .048 + .055 * span && (turn > .016 || correction > .062)) || turn > .062;
        if (suspect) {
            const SE3 extrinsic(state_point_.offset_R_lidar_, state_point_.offset_t_lidar_);
            auto fit = [&](const NavState &s) {
                const SE3 pose = s.GetPose() * extrinsic;
                const Mat3f rot = pose.so3().matrix().cast<float>();
                const Vec3f pos = pose.translation().cast<float>();
                const size_t stride = (scan_down_body_->size() + 511) / 512;
                double score = 0.;
                int n = 0;
                for (size_t i = 0; i < scan_down_body_->size(); i += stride) {
                    const Vec3f ray = (*scan_down_body_)[i].getVector3fMap();
                    if (!(ray.squaredNorm() > 4.f && ray.squaredNorm() < 625.f)) continue;
                    PointType test{};
                    test.getVector3fMap() = rot * ray + pos;
                    const double d2 = ivox_->CappedSquaredDistance(test, .09f);
                    score += (1. - d2 / .09) / (1. + d2 / .02);
                    ++n;
                }
                return n < 80 ? 0. : score / n;
            };
            const double before = fit(predicted_tilt_), after = fit(state_point_);
            const bool contradicted =
                stale && (after < before || (residual > .06 && turn > .015 && after < before + .06) || after < .27);
            // A large but beneficial final IEKF increment can also invalidate
            // the old planes. An independent improvement rules out stale
            // linearisation only for small rotations and consistent motion.
            // With a partially observed chord, the fit before correction
            // may be poor. Defer to the independent history check instead
            // of discarding a strongly supported, low-turn correction.
            const bool chord = span >= .20 && turn < .04 && residual < .055 + .32 * span && support > .74 &&
                               after > .20 && after > before + .055;
            // During a coast the final increment can be small in SE(3)
            // yet change many planes at long range. Require improvement
            // against the unmodified map and a consistent velocity chord.
            const bool refined = support > .78 && turn < .015 && correction < .035 + .22 * span && residual < .045 &&
                                 after > .23 && after > before + .015;
            const bool supported =
                !r.hold && !abrupt &&
                (chord || refined ||
                 (turn < .035 && residual < .11 && support > .55 && after > .23 && after > before + .038 &&
                  (after > .26 || (turn < .025 && support > .72 && after > before + .055))));
            // A correlated patch can shift the fitted plane slightly as the robot turns.
            // Require actual loss of surface support before undoing an ordinary update.
            const bool consistent = !r.hold && !abrupt && !invalidated && support > .82 &&
                                    std::min(before, after) > .38 && after >= before - .025 &&
                                    correction < .10 + .75 * span && residual < .06 + .60 * span && turn < .05;
            const bool rejected = !consistent && ((!supported && (invalidated || contradicted)) || abrupt ||
                                                  (before > .12 && after < before - .021));
            if (rejected) {
                // Coast for one scan only if propagation itself agrees with
                // both geometry and recent speed. Never insert this scan.
                const bool coast = before > .185 && (stale || before > after + .021) &&
                                   error(predicted_tilt_) < .065 + .18 * span &&
                                   (predicted_tilt_.rot_.inverse() * r.orientation).log().norm() < .1 + 3.5 * span;
                if (!r.hold) {
                    r.reference.reset();
                    r.outage = false;
                    r.missing_motion = r.incomplete = false;
                    r.since = lidar_end_time_;
                    witness_ = {};
                    witness_.since = r.since;
                    witness_.requires_history = true;
                }
                if (r.hold && r.gravity.required) {
                    r.gravity = {};
                    r.gravity.required = true;
                    r.gravity.home = gravity_pose_.up;
                    r.gravity.last = lidar_end_time_;
                }
                r.hold = true;
                r.survey = !coast;
                r.adjacent_fits = 0;
                r.seeded = coast;
                r.votes = 0;
                r.attempt = lidar_end_time_ - (coast ? 0. : 1.);
                r.revisit_due = 0.;
                r.retry_by = 0.;
                r.promising = false;
                if (coast) {
                    state_point_ = predicted_tilt_;
                    state_point_.timestamp_ = lidar_end_time_;
                    kf_.ChangeX(state_point_);
                    euler_cur_ = state_point_.rot_;
                    pos_lidar_ = state_point_.pos_ + state_point_.rot_ * state_point_.offset_t_lidar_;
                }
                LOG(WARNING) << "GapConflict " << std::setprecision(16) << lidar_end_time_ << " " << support << " "
                             << correction << " " << turn << " " << residual << " " << before << " " << after << " "
                             << coast;
            }
        }
    }
    // Evaluate the first clean scan straddling the re-entry deadline, too.
    // Its held-out fit may seal the map but cannot extend pose continuation.
    const bool proving = r.branched && r.seal.InWindow(lidar_end_time_) &&
                         !r.export_quarantined && !r.patch && (!r.surveyed || r.reference);
    const bool emerging = !r.hold && fresh && !stale && !witness_.Active() &&
                          (lidar_end_time_ <= r.reentry || proving) &&
                          span < .35 && support > .19 && (state_point_.pos_ - predicted_tilt_.pos_).norm() < .22 &&
                          (state_point_.rot_.inverse() * predicted_tilt_.rot_).log().norm() < .055;
    if (!r.hold && !emerging) return false;
    if (r.hold) {
        // Without a surveyed place there is no absolute reference for velocity.
        // Bound the private propagation used by the next scan's deskew.
        if (!r.seeded && !r.island.grid && r.good > 0. && lidar_end_time_ - r.good > 20.) {
            if (state_point_.vel_.squaredNorm() > 16.) state_point_.vel_.setZero();
            kf_.ChangeX(state_point_);
            kf_.ChangeP(r.healthy);
        }
        recovery_ = {};
        {
            std::lock_guard<std::mutex> lock(mtx_buffer_);
            while (!delayed_scans_.empty() && delayed_scans_.front().end <= lidar_end_time_) delayed_scans_.pop_front();
        }
        // During an unseeded outage neither tracking nor adjacent
        // validation can vote. Keep the hold and all propagation safeguards.
        // GapAwait records stamp, support and attempt age. No fit was sampled.
        if (r.outage && r.survey && !r.seeded && !r.reference && !r.patch && r.good > 0. &&
            lidar_end_time_ - r.good > 20.) {
            r.adjacent_fits = 0;
            r.votes = 0;
            auto &local = r.island;
            if (local.grid) {
                const auto &s = state_point_;
                const bool initial = local.stamp == 0.;
                // A missed scan at a reduced acquisition rate can leave a
                // 0.4 s gap even while inertial propagation remains valid.
                // Only bridge inside this private grid. Never count a bridge
                // as history evidence or relax the landing/write gates.
                const bool covered = span <= .45 && support > .40 && local.stamp > 0. &&
                                     local.imu.Covers(local.stamp, lidar_end_time_);
                const bool smooth = span > .04 && (span < .35 || covered) &&
                                    (s.pos_ - r.position).norm() < .20 + 3.8 * span &&
                                    (s.rot_.inverse() * r.orientation).log().norm() < .10 + 3.5 * span;
                if ((!smooth && !initial) || scan_down_body_->size() < 300 || !(s.vel_.norm() < 4.) ||
                    (!initial && support <= .22 && lidar_end_time_ - local.stamp > .3)) {
                    local = {};
                    kf_.ChangeP(r.healthy);
                } else if (initial || support > .22) {
                    const SE3 sensor = s.GetPose() * SE3(s.offset_R_lidar_, s.offset_t_lidar_);
                    // Register every frame. After bootstrapping, reduce correlated
                    // insertions and churn in the private, capacity-limited map.
                    if (initial || local.tracked < 5 || local.tracked % 2 == 0) {
                        const Mat3f R = sensor.so3().matrix().cast<float>();
                        const Vec3f t = sensor.translation().cast<float>();
                        PointVector points;
                        points.reserve(scan_down_body_->size());
                        for (auto pt : *scan_down_body_) {
                            pt.getVector3fMap() = R * pt.getVector3fMap() + t;
                            if (pt.getVector3fMap().allFinite()) points.push_back(pt);
                        }
                        local.grid->AddPoints(points);
                    }
                    local.stamp = lidar_end_time_;
                    if (!initial) ++local.tracked;
                    if (local.tracked >= 2 && local.stamp - local.saved > .34) {
                        auto &slice = local.slices[local.next++ % local.slices.size()];
                        slice.sensor = sensor;
                        slice.rays.clear();
                        const auto stride = (scan_down_body_->size() + 639) / 640;
                        for (size_t i = 0; i < scan_down_body_->size(); i += stride) {
                            const Vec3f p = (*scan_down_body_)[i].getVector3fMap();
                            if (p.squaredNorm() > 4.f && p.squaredNorm() < 625.f) slice.rays.push_back(p);
                        }
                        local.saved = local.stamp;
                    }
                    if (initial || local.tracked % 50 == 0)
                        LOG(INFO) << "RecoveryCheck local " << std::setprecision(16) << lidar_end_time_
                                  << " " << local.tracked << " " << support << " " << s.pos_.transpose();
                }
            }
            LOG(INFO) << "GapAwait " << std::setprecision(16) << lidar_end_time_ << " " << support << " "
                      << (lidar_end_time_ - r.attempt);
            return true;
        }
    }
    std::vector<Vec3f> rays;
    const size_t step = (scan_down_body_->size() + 799) / 800;
    for (size_t j = 0; j < scan_down_body_->size(); j += step) {
        const Vec3f p = (*scan_down_body_)[j].getVector3fMap();
        if (p.squaredNorm() > 4.f && p.squaredNorm() < 625.f) rays.push_back(p);
    }
    const SE3 sensor = state_point_.GetPose() * SE3(state_point_.offset_R_lidar_, state_point_.offset_t_lidar_);
    double fit = 0.;
    if (rays.size() >= 160) {
        fit = 1.;
        for (size_t k = 0; k < 2; ++k) {
            const double part = SupportScore(rays, sensor.translation().cast<float>(),
                                             sensor.so3().matrix().cast<float>(), k, .16f, r.reference.get()) /
                                ((rays.size() + 1 - k) / 2);
            fit = std::min(fit, part);
        }
    }
    if (emerging) {
        if (proving) {
            r.checked_stamp = lidar_end_time_;
            r.checked_fit = fit;
        }
        if (lidar_end_time_ > r.reentry) return false;
        continuation = fit > .14;
        if (!continuation) r.reentry = 0.;
        return false;
    }
    const double age = lidar_end_time_ - r.attempt;
    if (r.survey && r.seeded && age == 0.) jumped = true;
    if (r.seeded && r.island.aligned && age == 0.)
        r.island.world_from_local = state_point_.GetPose() * r.island.local_at_seed.inverse();
    // Classify the blackout at reacquisition, not at the current frame.
    // Crossing the threshold later must not manufacture an uninitialized landing.
    const bool long_gap =
        r.outage && r.survey && r.attempt - r.good > 5.65 && (!r.incomplete || r.attempt - r.good > 6.6);
    const bool far = long_gap || (r.outage && !r.incomplete && r.survey && lidar_end_time_ - r.good > 6.6);
    // Deskew of the landing scan still used the pre-survey velocity.
    // An incompatible relative update against that one scan must not
    // reverse the recovered motion in less than a sweep.
    if (long_gap && r.seeded && r.integrated > 0. && age > .04 && age < .32 && r.votes == 0) {
        const Vec3d dv = state_point_.vel_ - predicted_tilt_.vel_;
        if (dv.norm() > 1.6 && predicted_tilt_.vel_.dot(state_point_.vel_) < 0. &&
            (r.integrated_velocity - predicted_tilt_.vel_).norm() > 2.) {
            state_point_.vel_ = predicted_tilt_.vel_;
            kf_.ChangeX(state_point_);
        }
    }
    const bool tracked = r.seeded && age > .045 && span < .46 && support > (far ? .165 : .27) &&

                         (state_point_.pos_ - r.position).norm() < 3.8 * span + .20 &&
                         (state_point_.rot_.inverse() * r.orientation).log().norm() < 3.5 * span + .10;
    const bool consistent = tracked && fit > (r.reference ? .36 : (far ? .115 : .24));
    // A provisional track may guide the next query, but these samples
    // cannot release a pose, insert points or substitute for place votes.
    const bool adjacent_fit = !r.outage && !r.reference && span > .045 && span < .46 && support > .65 && fit > .42 &&
                              (state_point_.pos_ - r.position).norm() < 3.8 * span + .20 &&
                              (state_point_.rot_.inverse() * r.orientation).log().norm() < 3.5 * span + .10;
    r.adjacent_fits = adjacent_fit ? std::min(8u, r.adjacent_fits + 1) : 0;
    // Temporary frame-to-frame constraints are NEVER queried by SupportScore:
    // the held global map is the sole witness for re-entry.
    if (far && r.seeded && age >= 0. && age < r.gravity.window()) {
        if (!r.patch) {
            auto bounded = ivox_options_;
            bounded.capacity_ = 12288;
            r.patch = std::make_shared<IVoxType>(bounded);
        }
        PointVector points;
        points.reserve(scan_down_body_->size());
        const auto R = sensor.so3().matrix().cast<float>().eval();
        const auto t = sensor.translation().cast<float>().eval();
        for (auto pt : *scan_down_body_) {
            pt.getVector3fMap() = R * pt.getVector3fMap() + t;
            points.push_back(pt);
        }
        r.patch->AddPoints(points);
    }
    auto &g = r.gravity;
    if (g.required && r.seeded && age > 0.) {
        bool added = false;
        for (const auto &imu : measures_.imu_) {
            if (!imu || !(imu->timestamp > g.last && imu->timestamp <= lidar_end_time_)) continue;
            if (!imu->linear_acceleration.allFinite()) continue;
            // One continuous interval per hypothesis. The tail of a second
            // outage must not revive votes or tilt evidence from its head.
            if (imu->timestamp - g.last > .35) {
                // Keep the original search epoch and bound the total grace
                // per candidate, even if the stream keeps stalling.
                g.grace = std::clamp(imu->timestamp - r.attempt, 0., 2.4);
                g.sum.setZero();
                g.energy = 0.;
                g.count = g.frames = r.votes = 0;
            }
            if (!g.count) g.first = imu->timestamp;
            added = true;
            g.energy += imu->linear_acceleration.squaredNorm();
            g.sum += state_point_.rot_ * imu->linear_acceleration;
            g.last = imu->timestamp;
            ++g.count;
        }
        if (added) ++g.frames;
    }
    const bool partial =
        tracked && far && !r.reference && !r.missing_motion && support > .65 && fit > .05 && r.votes > 0;
    if ((!consistent && !partial) || lidar_end_time_ - r.last > .46) r.votes = 0;
    if (consistent && lidar_end_time_ - r.last > .045) {
        ++r.votes;
        r.last = lidar_end_time_;
    }
    LOG(INFO) << "GapGuard " << std::setprecision(16) << lidar_end_time_ << " " << support << " " << fit << " "
              << r.votes << " " << age;
    // After a blind grade change, successive scans can all fit the same
    // wrong ramp. Compare the hypothesized chord with motion measured
    // independently on the temporary submap. On straight crossings, re-test similar bays before a veto.
    const double gap = r.attempt - r.good;
    const bool tied = r.outage && !r.reference && gap > 2.5 && (r.fit - r.rival < .040 || r.integrated > 0.);
    const bool grade = (long_gap || (tied && (r.missing_motion || gap < 5.))) && !r.reference && r.travel.norm() > .45;
    if (grade && r.seeded && (age == 0. || !r.chord_checked)) {
        if (age == 0.) {
            r.landing = state_point_.pos_;
            r.chord_checked = false;
        }
        if (age < .5) return true;
        // Use the first exit velocity only. Later braking or turns do not
        // describe motion during the missing segment.
        r.chord_checked = true;
        const Vec3d exit = (state_point_.pos_ - r.landing) / age;
        const Vec3d chord = (r.landing - r.reliable) / gap;
        const double mismatch = (chord - .5 * (r.travel + exit)).norm();
        LOG(INFO) << "GapChord " << gap << " " << mismatch << " " << exit.transpose();
        bool bends = false;
        // The turn need not be halfway through a blackout. Fit the unknown
        // turn time, but only to an independently identified, level landing.
        if (r.turn_candidate && gap <= 8. && r.integrated == 0. && r.votes >= 3 && fit > .25 && support > .55 &&
            exit.norm() > .5 && r.approach.norm() > .5 && std::abs(chord.z()) < .15 &&
            r.approach.normalized().dot(exit.normalized()) < .95) {
            double miss = chord.norm();
            for (int i = 1; i <= 20; ++i) {
                const Vec3d v = exit + (.05 * i) * (r.approach - exit);
                if (v.squaredNorm() < .25) continue;
                const double scale = std::clamp(v.dot(chord) / v.squaredNorm(), .8, 1.4);
                miss = std::min(miss, (chord - scale * v).norm());
            }
            LOG(INFO) << "GapBend " << miss << " " << r.approach.transpose();
            bends = miss < .20 && gap * miss < 1.5;
        }
        if (r.integrated > 0.) {
            const Vec3d inertial = r.forecast + .5 * r.integrated * (exit - r.integrated_velocity) - r.landing;
            const Vec3d avg = .5 * gap * (r.travel + exit) + r.reliable - r.landing;
            const Vec3d direction = (r.travel + exit).normalized();
            double di = direction.dot(inertial), dj = direction.dot(avg);
            LOG(INFO) << "GapDrift " << di << " " << dj << " " << (inertial - di * direction).norm() << " "
                      << (avg - dj * direction).norm() << " " << r.travel.normalized().dot(exit.normalized()) << " "
                      << exit.norm() << " " << r.travel.norm() << " " << r.fit << " " << fit;
            const double straight = r.travel.normalized().dot(exit.normalized());
            // A constant velocity chord cuts across a curve. Admit disagreement
            // only with a distinct place and a second scan, or an independently
            // plausible endpoint from the complete inertial segment.
            bends = (mismatch < .60 && r.fit - r.rival > .10 && fit > .13) ||
                    (di * dj < 0. && inertial.norm() < .15 * gap && fit > .36) ||
                    (inertial.norm() < .22 * gap && straight < .95 && fit > .22) ||
                    (straight < .95 && mismatch < .38 && (avg - dj * direction).norm() > .115 * gap &&
                     r.fit - r.rival > .04 && fit > .20) ||
                    (straight < .80 && r.fit - r.rival > .06 && r.fit > .22 && fit > .07);
            // Longitudinal alias correction requires independent agreement
            // laterally as well. Curved paths cut across the endpoint chord.
            // Repeated walls can also give a high local fit at the wrong
            // range. A large along-track conflict with little transverse
            // uncertainty must pass the independent place check even then.
            const double lateral = (inertial - di * direction).norm();
            const bool unsupported = std::abs(di) > .45 * gap && straight > .60 &&
                                     ((fit < .10 && r.fit - r.rival < .06 && lateral < .18 * gap) ||
                                      (lateral < .10 * gap && (avg - dj * direction).norm() >= .115 * gap));
            const bool concordant =
                fit < .245 && straight > .60 && di < -.18 * gap && dj < -.18 * gap && std::abs(di - dj) < .12 * gap;
            const bool overshoot = di < -.20 * gap && dj < -.10 * gap && straight > .60 && lateral < .27 * gap &&
                                   (avg - dj * direction).norm() >= .115 * gap && !concordant;
            const bool aligned =
                overshoot || concordant ||
                (straight > .93 && di > .48 * gap && dj > .35 * gap && (avg - dj * direction).norm() >= .115 * gap &&
                 (inertial - di * direction).norm() < .23 * gap);
            const bool ambiguous =
                fit < .19 && r.fit < .22 && r.fit - r.rival < .04 && inertial.norm() > .20 * gap && straight > .6;
            if (ambiguous || (di * dj > 0 && std::abs(di) > .60 && std::abs(dj) > 1 &&
                              (unsupported || aligned || (avg - dj * direction).norm() < std::min(2.1, .115 * gap)))) {
                Cloud live, points;
                const auto R = sensor.so3().matrix().cast<float>().eval();
                const auto o = (sensor.translation() - state_point_.pos_).cast<float>().eval();
                for (auto &pt : *scan_down_body_) live.push_back(R * pt.getVector3fMap() + o);
                ivox_->RecentSamples(state_point_.pos_.cast<float>(), points);
                SearchField field(points);
                const auto ids = SearchField::raster(live, 44, 18);
                if (ids.size() >= 300) {
                    Sight sight(live);
                    const float old = field.evaluate(ids, 1400, Cell::Zero()).fit;
                    Peak best;
                    const Vec3d side = Vec3d::UnitZ().cross(direction);
                    const Vec3d start = r.reliable_attitude.matrix().col(0);
                    const bool parallel = (avg - dj * direction).norm() < .55 &&
                                          (inertial - di * direction).norm() < .4 && straight > .985 && dj > 1.7 &&
                                          dj > di;
                    const bool reaching = std::abs(di) > .58 * gap && direction.dot(start) > .82;
                    const Vec3d center = ambiguous   ? Vec3d(0., 0., 0.)
                                         : overshoot ? Vec3d(di * direction)
                                         : aligned   ? Vec3d(dj * direction)
                                         : parallel  ? Vec3d(avg)
                                         : reaching  ? Vec3d(.50 * (inertial + di * start))
                                                     : Vec3d(inertial - .60 * (inertial - di * direction));
                    const int side_bins = ambiguous ? 6 : unsupported ? 9 : (aligned ? 6 : 2);
                    for (double u = ambiguous ? -6. : -1.25; u <= (ambiguous ? 6. : 1.26); u += .125)
                        for (int l = -side_bins; l <= side_bins; l++)
                            for (int z = -2; z <= 2; z++) {
                                const Vec3f delta =
                                    (center + u * direction + .25 * l * side + .25 * z * Vec3d::UnitZ()).cast<float>();
                                if (!delta.allFinite() || delta.norm() < 1.5f || delta.norm() > 10.f ||
                                    std::abs(delta.z()) > 4.f)
                                    continue;
                                const Cell cell = SearchField::cell(delta);
                                auto test = field.evaluate(ids, 1400, cell);
                                test.rank = test.fit - (ambiguous  ? .0008f
                                                        : reaching ? .005f
                                                                   : .042f) *
                                                           float(u * u + .0625 * (l * l + z * z));
                                if (test.rank > best.rank) best = test;
                            }
                    const Vec3f shift = best.cell.cast<float>() * .25f;
                    const float original = sight.score(points, Vec3f::Zero(), 0.f);
                    const float rival = sight.score(points, shift, 0.f);
                    if (ambiguous || unsupported || aligned) {
                        LOG(INFO) << "GapCountercheck " << shift.transpose() << " " << old << " " << best.fit << " "
                                  << original << " " << rival << " " << center.transpose();
                    }
                    if ((!overshoot || (best.fit >= 1.12 * old && rival >= .90f * original)) &&
                        (ambiguous || unsupported || aligned || parallel ||
                         (std::abs(di) > 2. && (avg - dj * direction).norm() < 1.6) ||
                         (std::abs(di) > .87 && std::abs(di - dj) < 1.2 && (inertial - di * direction).norm() < .6 &&
                          rival >= original - .025))) {
                        const bool supported_shift = unsupported && best.fit > .10 && best.fit > 1.25 * old &&
                                                     rival > .42f && rival > original + .15f;
                        if (ambiguous) {
                            if (best.fit < .13 || best.fit < 1.18 * old || rival < original - .10f) {
                                r.disputed = true;
                                r.seeded = false;
                                r.votes = 0;
                                r.patch.reset();
                                return true;
                            }
                        }
                        // Do not let a velocity chord move a well-observed peak
                        // down a repetitive aisle when both scan overlap and
                        // visibility independently prefer the original peak.
                        const bool prefer_original = original > .45f && rival < original - .18f &&
                                                     best.fit < .85 * old && std::abs(di) < .36 * gap;
                        if (!prefer_original && (ambiguous || best.fit > .16 || supported_shift) &&
                            best.fit > .54 * old && (rival >= original - .16 || std::abs(di) > .36 * gap || dj > 0.)) {
                            state_point_.pos_ += shift.cast<double>();
                            kf_.ChangeX(state_point_);
                            pos_lidar_ += shift.cast<double>();
                            r.patch.reset();
                            r.votes = 0;
                            r.landing += shift.cast<double>();
                            jumped = true;
                            return true;
                        }
                        if (std::abs(di) > .38 * gap || (rival >= original - .16 && best.fit > .35 * old)) {
                            r.disputed = true;
                            r.seeded = false;
                            r.votes = 0;
                            r.patch.reset();
                            return true;
                        }
                    }
                }
            }
        }
        const bool shortfall = r.missing_motion && r.fit - r.rival < .08 && mismatch > .14 + .65 / gap &&
                               chord.norm() < .80 * (.5 * (r.travel + exit)).norm();
        const bool shell = r.missing_motion && r.fit - r.rival > .115 && r.fit > .27 && mismatch < .83;
        if (!shell && !bends && exit.norm() > .45 && (shortfall || mismatch > .22 + .80 / gap)) {
            if (r.missing_motion && age < .9 && r.travel.normalized().dot(exit.normalized()) > .9 && exit.norm() < 3.) {
                const Vec3d center = .5 * gap * (r.travel + exit) + r.reliable - r.landing;
                const Vec3d direction = (r.travel + exit).normalized();
                const Vec3d side = Vec3d::UnitZ().cross(direction);
                Cloud live, points;
                const auto R = sensor.so3().matrix().cast<float>().eval();
                const auto o = (sensor.translation() - state_point_.pos_).cast<float>().eval();
                for (auto &pt : *scan_down_body_) live.push_back(R * pt.getVector3fMap() + o);
                ivox_->RecentSamples(state_point_.pos_.cast<float>(), points);
                SearchField field(points);
                const auto ids = SearchField::raster(live, 44, 18);
                if (ids.size() >= 300) {
                    Sight sight(live);
                    const float old = field.evaluate(ids, 1400, Cell::Zero()).fit;
                    std::vector<View> peaks;
                    for (double u = -2.75; u <= 2.76; u += .125)
                        for (int l = -2; l <= 2; l++)
                            for (int z = -2; z <= 2; z++) {
                                const Vec3f delta =
                                    (center + u * direction + .25 * l * side + .25 * z * Vec3d::UnitZ()).cast<float>();
                                if (!delta.allFinite() || delta.norm() < 1.5f || delta.norm() > 10.f ||
                                    std::abs(delta.z()) > 4.f)
                                    continue;
                                const Cell cell = SearchField::cell(delta);
                                auto test = field.evaluate(ids, 1400, cell);
                                peaks.push_back({cell, 0.f, test.fit - .002f * float(u * u + .0625 * (l * l + z * z))});
                            }
                    auto choices = distinct(peaks, 6, 4.f, 7.f);
                    Vec3f candidate = Vec3f::Zero();
                    float best = 0.f, second = 0.f, support_at_peak = 0.f;
                    for (const auto &p : choices) {
                        const Vec3f shift = p.cell.cast<float>() * .25f;
                        const float visible = sight.score(points, shift, 0.f);
                        if (visible > best) {
                            second = best;
                            best = visible;
                            candidate = shift;
                            support_at_peak = p.fit;
                        } else
                            second = std::max(second, visible);
                    }
                    const float original = sight.score(points, Vec3f::Zero(), 0.f);
                    LOG(INFO) << "GapChoice " << std::setprecision(16) << lidar_end_time_ << " "
                              << candidate.transpose() << " " << best << " " << second << " " << support_at_peak << " "
                              << old << " " << original;
                    if (best > .46f && best > second + .021f && support_at_peak > .70f * old && best > original - .1f &&
                        support_at_peak > .32f) {
                        state_point_.pos_ += candidate.cast<double>();
                        kf_.ChangeX(state_point_);
                        pos_lidar_ += candidate.cast<double>();
                        r.patch.reset();
                        r.votes = 0;
                        r.landing += candidate.cast<double>();
                        jumped = true;
                        return true;
                    }
                }
            }
            r.disputed = true;
            r.seeded = false;
            r.votes = 0;
            r.patch.reset();
            return true;
        }
    }
    if (g.required) {
        if (!r.seeded) return true;
        // A run of matching scans can agree on a tilted ramp. Give turns
        // time to settle before using apparent gravity as a veto. It can
        // never supply a missing place vote or change the estimated pose.
        if (age < 2. + g.grace) return true;
        const double norm = g.sum.norm();
        // Require a coherent direction irrespective of the IMU acceleration
        // unit. A tiny resultant of cancelling samples is not gravity.
        const bool seen = g.frames >= 8 && g.count >= 100 && g.last - g.first >= 1.6 &&
                          std::isfinite(norm) && norm > 0. && norm * norm > .64 * g.count * g.energy &&
                          g.last > lidar_end_time_ - .35 && gravity_pose_.stamp >= 0. && g.home.squaredNorm() > .99;
        const double cosine = seen ? g.sum.dot(g.home) / norm : -1.;
        LOG(INFO) << "GapVertical " << std::setprecision(16) << lidar_end_time_ << " " << age << " "
                  << g.frames << " " << g.count << " " << cosine;
        if (!seen || !(cosine > std::cos(.14))) {
            if (age < 2.8 + g.grace) return true;
            r.disputed = true;
            r.seeded = false;
            r.votes = 0;
            r.patch.reset();
            return true;
        }
    }
    const bool verify = r.survey || g.required;
    const int needed = r.reference ? 5 : (verify ? 3 : 2);
    if (verify && r.votes >= needed && r.last == lidar_end_time_) {
        LOG(INFO) << "GapPlace " << std::setprecision(16) << lidar_end_time_ << " -2 " << r.fit << " " << fit << " "
                  << r.rival << " 1 " << r.cost << " 0 " << all_keyframes_.size();
    }
    if (r.votes >= needed && r.last == lidar_end_time_) {
        if (far && r.outage && r.since - r.good > 10.) {
            // A remote survey needs a second, spatially distinct historical
            // witness in the local odometry frame. Never extrapolate a
            // frozen tilt across a long, unobserved part of the route.
            const Vec3d& point = state_point_.pos_;
            const int best = GravityOdometry::Witness(r.anchors, point);
            if (best < 0) {
                r.disputed = true;
                r.seeded = false;
                r.votes = 0;
                r.patch.reset();
                return true;
            }
            const auto& nearest = r.anchors[best];
            r.pending_anchor = best;
            LOG(INFO) << "History level witness " << (point - nearest.raw).norm() << " "
                      << nearest.Project(point).transpose();
        }
        if (far && !r.branched) {
            auto options = ivox_options_;
            options.capacity_ = std::min<size_t>(options.capacity_, 65536);
            r.layer = std::make_unique<IVoxType>(options);
            r.branched = true;
            r.prefix = all_keyframes_.size();
            r.retained = recovered_map_.size();
            r.cells = ivox_->NumValidGrids();
            r.version = ivox_->Generation();
            r.landing_origin = state_point_.pos_;
            r.anchor = r.prefix;
            double closest = r.pending_anchor >= 0 ? 1.e-6 : 100.;
            const Vec3d &origin = r.pending_anchor >= 0 ? r.anchors[r.pending_anchor].raw : r.landing_origin;
            for (size_t i = 0; i < r.prefix; ++i) {
                const double d = (origin - all_keyframes_[i]->GetLIOPose().translation()).squaredNorm();
                if (d < closest) { r.anchor = i; closest = d; }
            }
            r.surveyed = r.reference != nullptr;
            // A short, straight, local outage can finish outside the previous
            // trajectory's radius. Do not select a more distant floor by
            // growing that radius. Check both approach and departure against
            // the missing chord and verify the frozen graph at export time.
            const double elapsed = lidar_end_time_ - r.good;
            if (!r.surveyed && r.pending_anchor < 0 && r.anchor == r.prefix && r.prefix >= 3 &&
                r.outage && r.good > 0. && elapsed > 0. && elapsed <= 10.) {
                const Vec3d chord = (r.landing_origin - r.reliable) / elapsed;
                const double speed = chord.norm();
                const auto& last = all_keyframes_[r.prefix - 1];
                if (speed > .5 && speed <= 2.5 && (chord - r.approach).norm() <= .35 * speed &&
                    (last->GetLIOPose().translation() - r.reliable).norm() <= 3.) {
                    r.anchor = r.prefix - 1;
                    r.bridge_velocity = chord;
                    r.bridge = true;
                    LOG(INFO) << "RecoveryLayer bridge " << elapsed << " " << speed;
                }
            }
            r.seal.Start(lidar_end_time_, r.surveyed);
            LOG(INFO) << "RecoveryLayer begin " << r.prefix << " " << r.cells << " " << r.version;
        }
        // The frozen witness has now voted on five *new* scans. Fuse
        // only recent slices supported on both partitions into the
        // disposable tracker first. Never back-fill the trajectory or graph.
        if (r.island.aligned && r.reference && r.patch) {
            PointVector inliers;
            int accepted = 0;
            for (const auto &slice : r.island.slices) {
                const auto &rays = slice.rays;
                if (rays.size() < 160) continue;
                const auto pose = r.island.world_from_local * slice.sensor;
                const Mat3f R = pose.so3().matrix().cast<float>();
                const Vec3f t = pose.translation().cast<float>();
                if (SupportScore(rays, t, R, 0, .16f, r.reference.get()) <= .36 * ((rays.size() + 1) / 2) ||
                    SupportScore(rays, t, R, 1, .16f, r.reference.get()) <= .36 * (rays.size() / 2)) continue;
                ++accepted;
                for (const auto &p : rays) {
                    PointType hit{};
                    hit.getVector3fMap() = R * p + t;
                    if (r.reference->CappedSquaredDistance(hit, .04f, nullptr) < .04f) inliers.push_back(hit);
                }
            }
            if (accepted >= 2) r.patch->AddPoints(inliers);
            LOG(INFO) << "RecoveryCheck merge " << r.island.tracked << " " << accepted << " "
                      << (accepted >= 2 ? inliers.size() : 0);
            if (far && accepted >= 2 && inliers.size() >= 96 && lidar_end_time_ - r.since <= 45. &&
                !r.export_quarantined && !r.scratch) {
                r.reintegration = std::move(inliers);
                r.followups = 0;
            }
        }
        r.island = {};
        witness_ = {};
        witness_.last_safe = lidar_end_time_;
        pending_scans_.clear();
        if (far) r.reentry = lidar_end_time_ + 1.25;
        // A legitimate later fix cannot reconstruct an unobserved route.
        // Keep tracking, but never commit this disconnected session as a
        // complete map. Use the hold time, not time between keyframes.
        if (lidar_end_time_ - r.since > 45.) {
            r.export_quarantined = true;
            LOG(WARNING) << "Quarantine disconnected route " << lidar_end_time_ - r.since;
        }
        r.gravity = {};
        r.hold = false;
        jumped = true;
        LOG(INFO) << "History resume after " << lidar_end_time_ - r.since;
    }
    return true;
}

}  // namespace lightning
