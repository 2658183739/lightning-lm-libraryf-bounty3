// Standalone determinism and tail probe. No ROS graph or map files.
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <ctime>
#include <iostream>
#include <list>
#include <vector>
#include "common/point_def.h"
#ifdef BASELINE
#include "baseline.h"
#else
#include "core/ivox3d/ivox3d.h"
#endif

using Grid = lightning::IVox<3, lightning::IVoxNodeType::XYZ, lightning::PointType>;
static Grid::KeyType key(int n) {
    return {n % 701 - 351, (n / 701) % 391 - 195, (n / (701 * 391)) * 17 - 7};
}
static int64_t cpu() {
    timespec t{};
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t)) std::abort();
    return t.tv_sec * 1000000000LL + t.tv_nsec;
}
int main() {
    constexpr int cap = 180000, frame = 64, total = 6400 * frame;
    Grid::Options opt;
    opt.resolution_ = .25f;
    opt.capacity_ = cap + 1;
    Grid g(opt);
    std::list<int> age;
    std::vector<std::list<int>::iterator> pos(total);
    std::vector<bool> present(total);
    std::vector<double> ms, wall;
    Grid::PointVector pts;
    for (int f = 0; f < total / frame; ++f) {
        pts.clear();
        for (int j = 0; j < frame; ++j) {
            int i = f * frame + j;
            if (f > 0 && j % 8 == 0) i = int((uint64_t(i) * 1000003) % (f * frame));
            auto k = key(i);
            pts.emplace_back();
            pts.back().getVector3fMap() = .25f * k.cast<float>();
            if (present[i]) age.erase(pos[i]);
            age.push_front(i);
            pos[i] = age.begin();
            present[i] = true;
            if (age.size() > cap) {
                present[age.back()] = false;
                age.pop_back();
            }
        }
        using Clock = std::chrono::steady_clock;
        const auto t = Clock::now();
        const auto c = cpu();
        g.AddPoints(pts);
        const auto dt = cpu() - c;
        wall.push_back(std::chrono::duration<double, std::milli>(Clock::now() - t).count());
        ms.push_back(dt * 1e-6);
        assert(g.NumValidGrids() == age.size());
    }
    uint64_t digest = 0;
    for (int i = 0; i < total; ++i) {
        auto* cell = g.FindCell(key(i));
        assert(bool(cell) == bool(present[i]));
        if (!cell) continue;
        assert(cell->Size() > 0);
        for (size_t j = 0; j < cell->Size(); ++j) {
            auto p = cell->GetPoint(j);
            assert((p.getVector3fMap() - .25f * key(i).cast<float>()).squaredNorm() < 1e-8);
        }
        digest = digest * 1099511628211ULL + i * 61ULL + cell->Size();
    }
    auto peak = std::max_element(ms.begin(), ms.end()) - ms.begin();
    std::sort(ms.begin(), ms.end());
    std::sort(wall.begin(), wall.end());
    std::cout << digest << ',' << peak << ',' << ms[ms.size() * 99 / 100] << ',' << ms.back()
              << ',' << wall.back() << '\n';
}
