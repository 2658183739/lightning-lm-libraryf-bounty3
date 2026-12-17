#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace lightning::structure {

// The dense layer has already been voxelized. For localization keep near-ground
// geometry at full resolution and look for vertical persistence above it.
// Count occupied height bands, not hits: a single dense sweep is not a wall.
template<class Index, class Cloud, class Track, class Visit, class Write>
void CompactIndexed(Cloud& cloud, const Track& path, Visit& visit, bool dense, Write& write) {
    auto unchanged = [&]() { if (dense) write(cloud); };
    if (path.empty() || cloud.empty()) return unchanged();
    constexpr double radius = .25, voxel = 1.0;
    constexpr int bands = 9;
    const auto key = [](int x, int y) {
        return (static_cast<uint64_t>(static_cast<uint32_t>(x)) << 32) | static_cast<uint32_t>(y);
    };
    auto xy = [](double x) { return static_cast<int>(std::floor(x / radius)); };
    auto grid = [](double x) { return static_cast<int>(std::floor(x / voxel)); };
    const size_t end = cloud.size();
    std::vector<Index> next(end, static_cast<Index>(end));
    std::unordered_map<uint64_t, Index> columns;
    // Use a bounded table only for compact footprints. Sparse surveys and
    // widely separated components must never allocate their bounding box.
    int xmin = INT32_MAX, ymin = INT32_MAX, xmax = INT32_MIN, ymax = INT32_MIN;
    for (const auto& p : cloud) {
        if (!(std::abs(p.x) < 1.e7 && std::abs(p.y) < 1.e7 && std::abs(p.z) < 1.e7)) return unchanged();
        const int x = xy(p.x), y = xy(p.y);
        xmin = std::min(xmin, x); xmax = std::max(xmax, x);
        ymin = std::min(ymin, y); ymax = std::max(ymax, y);
    }
    const uint64_t width = xmax - xmin + 1, area = width * (ymax - ymin + 1);
    std::vector<Index> heads;
    if (area <= 4194304 && area <= 2 * end + 1024) heads.assign(area, static_cast<Index>(end));
    else columns.reserve(end / 3);
    auto offset = [&](int x, int y) { return (y - ymin) * width + (x - xmin); };
    auto headAt = [&](int x, int y) -> Index {
        if (!heads.empty()) {
            if (x < xmin || x > xmax || y < ymin || y > ymax) return static_cast<Index>(end);
            return heads[offset(x, y)];
        }
        const auto it = columns.find(key(x, y));
        return it == columns.end() ? static_cast<Index>(end) : it->second;
    };
    for (size_t i = 0; i < end; ++i) {
        const auto& p = cloud[i];
        const int x = xy(p.x), y = xy(p.y);
        auto& head = !heads.empty() ? heads[offset(x, y)]
                                    : columns.try_emplace(key(x, y), static_cast<Index>(end)).first->second;
        next[i] = head;
        head = static_cast<Index>(i);
    }
    // Cache the local reference height at the center of each coarse cell.
    // Sloped routes must not be clipped against a single global Z threshold.
    std::unordered_map<uint64_t, double> heights;
    struct Bin {
        int x, y, z;
        bool operator<(const Bin& b) const {
            return std::tie(x,y,z) < std::tie(b.x,b.y,b.z);
        }
        bool operator==(const Bin& b) const { return x == b.x && y == b.y && z == b.z; }
    };
    struct Hash {
        size_t operator()(const Bin& b) const {
            return (b.x * 73856093u) ^ (b.y * 19349663u) ^ (b.z * 83492791u);
        }
    };
    std::unordered_map<Bin, std::pair<int, size_t>, Hash> strongest;
    std::vector<unsigned char> keep(end, 0);
    std::vector<unsigned char> support(dense ? end : 0);
    for (size_t i = 0; i < end; ++i) {
        const auto& p = cloud[i];
        const int x = grid(p.x), y = grid(p.y);
        auto [it, inserted] = heights.try_emplace(key(x, y), 0.);
        if (inserted) {
            double best = std::numeric_limits<double>::infinity();
            for (const auto& q : path) {
                const double dx = q.x() - (x + .5) * voxel, dy = q.y() - (y + .5) * voxel;
                const double r2 = dx * dx + dy * dy;
                if (r2 < best) {
                    best = r2;
                    it->second = q.z();
                }
            }
        }
        if (p.z < it->second + 2.5) {
            keep[i] = 1;
            continue;
        }
        const int u = xy(p.x), v = xy(p.y);
        uint64_t seen = 0;
        int score = 0;
        for (int a = u - 1; a <= u + 1; ++a) {
            for (int b = v - 1; b <= v + 1; ++b) {
                for (size_t j = headAt(a, b); j < end; j = next[j]) {
                    const auto& q = cloud[j];
                    const double dx = double(q.x) - p.x, dy = double(q.y) - p.y;
                    if (dx * dx + dy * dy > radius * radius) continue;
                    const double dz = double(q.z) - p.z;
                    const int band = std::min(23, static_cast<int>(std::abs(dz)));
                    if (!band) continue;
                    const uint64_t bit = uint64_t{1} << (band + (dz > 0. ? 24 : 0));
                    if (!(seen & bit)) ++score;
                    seen |= bit;
                }
            }
        }
        if (dense) support[i] = static_cast<unsigned char>(score);
        if (score >= bands) keep[i] = 1;
        // Cover every occupied coarse cell with a real observed point. Stable
        // first-hit ties avoid generating centroids in free space.
        auto& best = strongest[{x, y, grid(p.z)}];
        if (score + 1 > best.first) best = {score + 1, i};
    }
    for (const auto& entry : strongest) keep[entry.second.second] = 1;
    // Freeze all support decisions on the original grid. Upper returns from
    // unused scans cannot create new coarse cells or vote for one another.
    std::vector<size_t> extra;
    Cloud accepted;
    if (dense) {
        auto fine = [](float a) { return static_cast<int>(std::floor(a * 20.f)); };
        // Base bins never change. Keep them contiguous and hash only new bins.
        std::vector<Bin> occupied;
        std::unordered_set<Bin, Hash> added;
        occupied.reserve(end);
        for (const auto& p : cloud) occupied.push_back({fine(p.x), fine(p.y), fine(p.z)});
        std::sort(occupied.begin(), occupied.end());
        visit([&](const auto& p) {
            if (!(std::abs(p.x) < 1.e7 && std::abs(p.y) < 1.e7 && std::abs(p.z) < 1.e7)) return;
            const int x = grid(p.x), y = grid(p.y);
            const auto height = heights.find(key(x, y));
            if (height == heights.end() || p.z < height->second + 2.5) return;
            if (!strongest.count({x, y, grid(p.z)})) return;
            const Bin bin{fine(p.x), fine(p.y), fine(p.z)};
            if (added.count(bin)) return;
            const int u = xy(p.x), v = xy(p.y);
            double best = .20 * .20;  // two base voxels, within one column radius
            size_t nearest = end;
            for (int a = u - 1; a <= u + 1; ++a) {
                for (int b = v - 1; b <= v + 1; ++b) {
                    for (size_t j = headAt(a, b); j < end; j = next[j]) {
                        const auto& q = cloud[j];
                        const double dx = double(q.x) - p.x, dy = double(q.y) - p.y, dz = double(q.z) - p.z;
                        const double d = dx * dx + dy * dy + dz * dz;
                        if (d < best || (d == best && j < nearest)) {
                            best = d;
                            nearest = j;
                        }
                    }
                }
            }
            if (nearest == end || support[nearest] < bands) return;
            if (std::binary_search(occupied.begin(), occupied.end(), bin)) return;
            added.insert(bin);
            // Require two additional occupied height bands for localization.
            if (support[nearest] >= bands + 2) extra.push_back(end + accepted.size());
            accepted.push_back(p);
        });
    }
    if (dense) {
        // Append once, serialize before compaction, then reuse the same storage
        // for localization. The selected indices stay in increasing order.
        decltype(columns){}.swap(columns);
        decltype(heads){}.swap(heads);
        decltype(heights){}.swap(heights);
        decltype(strongest){}.swap(strongest);
        decltype(next){}.swap(next);
        decltype(support){}.swap(support);
        cloud.reserve(end + accepted.size());
        for (const auto& p : accepted) cloud.push_back(p);
        { Cloud release; release.swap(accepted); }
        write(cloud);
    }
    size_t written = 0;
    for (size_t i = 0; i < end; ++i) {
        if (keep[i]) cloud[written++] = cloud[i];
    }
    for (const auto i : extra) cloud[written++] = cloud[i];
    cloud.resize(written);
}

// The past-the-end sentinel must fit as well as every valid point index.
template<class Cloud, class Track, class Visit, class Write>
void CompactStream(Cloud& cloud, const Track& path, Visit visit, bool dense, Write write) {
    if (cloud.size() <= std::numeric_limits<uint32_t>::max())
        CompactIndexed<uint32_t>(cloud, path, visit, dense, write);
    else
        CompactIndexed<size_t>(cloud, path, visit, dense, write);
}

template<class Cloud, class Track>
void Compact(Cloud& cloud, const Track& path, const Cloud* reserve = nullptr, Cloud* dense = nullptr) {
    CompactStream(cloud, path, [&](const auto& consume) {
        if (reserve) for (const auto& p : *reserve) consume(p);
    }, dense != nullptr, [&](const Cloud& full) { *dense = full; });
}
}  // namespace lightning::structure
