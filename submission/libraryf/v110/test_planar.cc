#include "core/loop_closing/planar_revisits.h"

#include <cassert>
#include <limits>
#include <random>

int main() {
    using namespace lightning::revisit_xy;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    Points a, b;
    Link link{};
    assert(!Align(a, b, V::Zero(), link));
    std::mt19937 seed(419);
    std::uniform_real_distribution<double> xy(-10., 10.), z(.1, 5.);
    for (int i = 0; i < 600; ++i) {
        a.emplace_back(xy(seed), xy(seed), z(seed));
        b.push_back(a.back() + V(1.6, -.8, 0.));
    }
    for (int i = 0; i < 40; ++i) b.emplace_back(xy(seed), xy(seed), z(seed));
    assert(Align(a, b, V::Zero(), link));
    assert((link.delta - V(-1.6, .8, 0.)).norm() < .03);
    assert(link.gain > .65);
    a.emplace_back(nan, 0., 0.);
    a.emplace_back(24., -24., 0.);
    a.emplace_back(-23.99, 23.99, -.59);
    a.emplace_back(23.99, -23.99, 5.99);
    Grid grid(a);
    V hit;
    assert(grid.nearest(V(nan, 0., 0.), hit) == .36);
    assert(grid.nearest(V(50., 0., 0.), hit) == .36);
    assert(grid.nearest(a.back(), hit) == 0.);
    assert(grid.nearest(a[a.size()-2], hit) == 0.);
    Points p;
    for (int i = 0; i <= 120; ++i) p.emplace_back(double(i), 0., 0.);
    const Points correction = Solve(p, {{0, 120, V(.5, 0., 0.), .25}});
    assert(correction.size() == p.size());
    assert(correction.front().isZero() && correction[20].isZero());
    assert(correction.back().x() > .1 && correction.back().x() < .51);
    Stats stats;
    const auto empty = [](int, auto) {};
    const Points short_path(3, V::Zero());
    assert(Refine(short_path, {0., 1., 2.}, empty, stats).empty());
    assert(Refine(short_path, {0., 1., 0.}, empty, stats).empty());
    assert(Refine(short_path, {0., nan, 1.}, empty, stats).empty());
    assert(Refine(short_path, {}, empty, stats).empty());
}
