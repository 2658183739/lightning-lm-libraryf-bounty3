// Standalone property checks for quarantined lidar returns. No bag needed.
#include "common/point_def.h"
#include "core/ivox3d/ivox3d.h"
#include <array>
#include <cassert>
#include <cmath>
#include <iostream>
#include <random>

using Grid = lightning::IVox<3, lightning::IVoxNodeType::XYZ, lightning::PointType>;
using Point = lightning::PointType;
using Points = Grid::PointVector;

static Point make(float x, float y, float z) {
    Point p;
    p.x = x; p.y = y; p.z = z; p.timestamp = 0; p.intensity = 0;
    return p;
}

static bool ordered_equal(const Points& a, const Points& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i)
        if (a[i].getVector3fMap() != b[i].getVector3fMap()) return false;
    return true;
}

// A worker retains per-point state between pose iterations. The batch itself
// is always fresh for each serial block; no pointer escapes that block.
struct Block {
    static constexpr size_t width = std::tuple_size<Grid::NeighborhoodBatch>::value;
    std::array<Grid::Neighborhood, width> cells;
    std::array<Points, width> last;
    std::vector<Grid::DistPoint> scratch;

    void check(size_t i, Grid& target, Grid* parent, Grid& oracle, Grid::NeighborhoodBatch& batch,
               const Point& q, int k = 5, double range = 1.) {
        Points expected;  // independent map, no neighborhood or candidate reuse
        const bool have = oracle.GetClosestPoint(q, expected, k, range);
        const bool same = have && ordered_equal(last[i], expected);
        bool unchanged = !same;
        const bool found = target.GetClosestPoint(q, last[i], k, range, scratch, &cells[i],
                                                   &unchanged, parent, &batch);
        assert(found == have && unchanged == same && ordered_equal(last[i], expected));
    }
};

static void check_boundaries() {
    Grid::Options config;
    config.resolution_ = .25f;
    Points cloud;
    for (int x = -1; x <= 1; ++x)
        for (int y = -1; y <= 1; ++y)
            for (int z = -1; z <= 1; ++z)
                cloud.push_back(make(.25f*x, .25f*y, .25f*z));
    using Type = Grid::NearbyType;
    for (const auto& mode : {std::make_pair(Type::CENTER, 1), std::make_pair(Type::NEARBY6, 7),
                             std::make_pair(Type::NEARBY18, 19), std::make_pair(Type::NEARBY26, 27)}) {
        config.nearby_type_ = mode.first;
        Grid target(config), oracle(config);
        target.AddPoints(cloud);
        oracle.AddPoints(cloud);
        Block block;
        Grid::NeighborhoodBatch batch{};
        size_t i = 0;
        block.check(i++, target, nullptr, oracle, batch, make(0,0,0));
        block.check(i++, target, nullptr, oracle, batch, make(.1f,.1f,0), 1, .001);
        assert(block.cells[0].count == mode.second && block.cells[1].count == mode.second);
        assert(!block.last[0].empty() && block.last[1].empty());
        for (float edge : {-.125f, .125f})
            for (float x : {std::nextafter(edge, 0.f), edge, std::nextafter(edge, 2*edge)})
                block.check(i++, target, nullptr, oracle, batch, make(x,0,0), 1);
    }
}

static void check_collision_and_eviction() {
    Grid::Options config;
    config.capacity_ = 3;
    Grid target(config), oracle(config);
    std::array<int, Block::width> owner;
    owner.fill(-1);
    // Find two distant voxels sharing a slot, independent of the hash function.
    int a = -1, b = 0;
    for (; b <= static_cast<int>(owner.size()); ++b) {
        auto& slot = owner[target.NeighborhoodHash(make(2.f*b,0,0)) % owner.size()];
        if (slot >= 0) { a = slot; break; }
        slot = b;
    }
    assert(a >= 0);
    const Point p = make(2.f*a,0,0), q = make(2.f*b,0,0);
    const size_t slot = target.NeighborhoodHash(p) % owner.size();
    Block block;
    auto probe = [&](bool occupied) {
        Grid::NeighborhoodBatch batch{};
        size_t i = 0;
        for (const Point& pt : {p, p, q, q, p}) {
            block.check(i, target, nullptr, oracle, batch, pt);
            assert(batch[slot] == &block.cells[i]);
            assert(block.cells[i].count == (occupied && i != 2 && i != 3 ? 1 : 0));
            ++i;
        }
    };
    probe(false);
    target.AddPoints(Points{p});
    oracle.AddPoints(Points{p});
    probe(true);  // stale empty neighborhood must be invalidated
    const Points far{make(-10,0,0), make(-20,0,0)};
    target.AddPoints(far);
    oracle.AddPoints(far);
    probe(false);  // stale node pointers and previous output must both be discarded
}

static void compare(Grid& frozen, Grid& layer, Grid& oracle, Grid::ScoreCache& cache, const Point& q) {
    const float expected = oracle.CappedSquaredDistance(q, 1.f);
    const float current = layer.CappedSquaredDistance(q, 1.f, &frozen);
    assert(expected == current && cache.Distance(q.getVector3fMap(), 1.f) == current);
    Points a, b;
    std::vector<Grid::DistPoint> candidates;
    const bool have = layer.GetClosestPoint(q, a, 5, 1., candidates, nullptr, nullptr, &frozen);
    assert(have == oracle.GetClosestPoint(q, b, 5, 1.) && a.size() == b.size());
    for (size_t j = 0; j < a.size(); ++j)
        assert(a[j].getVector3fMap() == b[j].getVector3fMap());
}

int main() {
    check_boundaries();
    check_collision_and_eviction();
    Grid::Options config;
    config.nearby_type_ = Grid::NearbyType::NEARBY26;
    Grid frozen(config), layer(config), oracle(config);
    Grid::ScoreCache cache(layer, &frozen);
    const Point origin = make(0, 0, 0);
    compare(frozen, layer, oracle, cache, origin);
    const Points initial{origin, make(0, .2f, 0)};
    frozen.AddPoints(initial);
    oracle.AddPoints(initial);
    compare(frozen, layer, oracle, cache, origin);  // parent changed, layer unchanged
    const Points replacement(9, make(.06f, .04f, .01f));
    layer.AddPoints(replacement, &frozen);
    oracle.AddPoints(replacement);
    assert(layer.CappedSquaredDistance(origin, 1.f, &frozen) > 0);
    assert(frozen.CappedSquaredDistance(origin, 1.f) == 0);
    compare(frozen, layer, oracle, cache, origin);
    // Interleave protected and verified observations; only the former
    // are absent from the frozen map. Reuse the score cache across writes.
    std::mt19937 gen(7919);
    std::uniform_real_distribution<float> u(-1.f, 1.f);
    auto sample = [&]() { float x=u(gen), y=u(gen), z=u(gen); return make(x,y,z); };
    for (int frame=0; frame < 60; ++frame) {
        Points scan;
        for (int j=0; j < 300; ++j) scan.push_back(sample());
        if (frame % 5) {
            auto n = layer.NumValidGrids();
            layer.FollowTrusted(scan);
            frozen.AddPoints(scan);
            assert(n == layer.NumValidGrids());
        } else {
            layer.AddPoints(scan, &frozen);
        }
        oracle.AddPoints(scan);
        for (size_t start = 0; start < 100; start += Block::width) {
            Block block;
            Points queries;
            for (size_t j = 0; j < Block::width && start+j < 100; ++j) {
                queries.push_back(sample());
                compare(frozen, layer, oracle, cache, queries.back());
            }
            // Fresh lookup, unchanged pose, then different keys at the same indices.
            for (int pass = 0; pass < 3; ++pass) {
                Grid::NeighborhoodBatch batch{};
                for (size_t j = 0; j < queries.size(); ++j)
                    block.check(j, layer, &frozen, oracle, batch, queries[(j + (pass == 2)) % queries.size()]);
            }
        }
    }
    std::cout << "Overlay, eviction, collision, boundaries, 6000 scalar and 18000 batch queries passed.\n";
}
