#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace lightning::structure {

// The dense layer has already been voxelized. For localization keep near-ground
// geometry at full resolution and look for vertical persistence above it.
// Count occupied height bands, not hits: a single dense sweep is not a wall.
template<class Cloud, class Track, class Visit, class Write>
void CompactStream(Cloud& cloud, const Track& path, Visit visit, bool dense, Write write) {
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
    std::vector<size_t> next(end, end);
    std::unordered_map<uint64_t, size_t> columns;
    columns.reserve(end / 3);
    for (size_t i = 0; i < end; ++i) {
        const auto& p = cloud[i];
        if (!(std::abs(p.x) < 1.e7 && std::abs(p.y) < 1.e7 && std::abs(p.z) < 1.e7)) return unchanged();
        auto& head = columns.emplace(key(xy(p.x), xy(p.y)), end).first->second;
        next[i] = head;
        head = i;
    }
    // Cache the local reference height at the center of each coarse cell.
    // Sloped routes must not be clipped against a single global Z threshold.
    std::unordered_map<uint64_t, double> heights;
    std::map<std::tuple<int, int, int>, std::pair<int, size_t>> strongest;
    std::vector<unsigned char> keep(end, 0);
    std::vector<unsigned char> support(dense ? end : 0);
    for (size_t i = 0; i < end; ++i) {
        const auto& p = cloud[i];
        const int x = grid(p.x), y = grid(p.y);
        auto [it, inserted] = heights.emplace(key(x, y), 0.);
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
                const auto cell = columns.find(key(a, b));
                if (cell == columns.end()) continue;
                for (size_t j = cell->second; j < end; j = next[j]) {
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
            if (added.count(bin) || std::binary_search(occupied.begin(), occupied.end(), bin)) return;
            const int u = xy(p.x), v = xy(p.y);
            double best = .20 * .20;  // two base voxels, within one column radius
            size_t nearest = end;
            for (int a = u - 1; a <= u + 1; ++a) {
                for (int b = v - 1; b <= v + 1; ++b) {
                    const auto cell = columns.find(key(a, b));
                    if (cell == columns.end()) continue;
                    for (size_t j = cell->second; j < end; j = next[j]) {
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
        decltype(heights){}.swap(heights);
        strongest.clear();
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

template<class Cloud, class Track>
void Compact(Cloud& cloud, const Track& path, const Cloud* reserve = nullptr, Cloud* dense = nullptr) {
    CompactStream(cloud, path, [&](const auto& consume) {
        if (reserve) for (const auto& p : *reserve) consume(p);
    }, dense != nullptr, [&](const Cloud& full) { *dense = full; });
}
}  // namespace lightning::structure
