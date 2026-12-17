#include <cassert>
#include <iostream>
#include <limits>
#include "core/localization/continuity.h"
#include "core/lio/scan_budget.h"

int main() {
    using namespace lightning;
    const auto nan = std::numeric_limits<double>::quiet_NaN();
    sampling::OutageDetector five, ten, burst;
    for (int i = 0; i <= 60; ++i) {
        assert(!five.Update(.2 * i));
        assert(!ten.Update(.1 * i));
        assert(!burst.Update(.1 * i));
    }
    assert(!five.Update(14.0));
    assert(ten.Update(6.8));
    assert(!ten.Update(5.));
    assert(!ten.Update(6.));
    assert(!burst.Update(6.31));
    assert(burst.Update(6.62));
    assert(!burst.Update(nan));
    assert(!burst.Update(20.));
    loc::OutputContinuity guard;
    assert(!guard.Stale(21., -1.) && !guard.Stale(21., 20.));
    assert(guard.Stale(21.001, 20.) && !guard.Stale(21.1, 21.));
    SE3 start;
    assert(!guard.Apply(2., start));
    SE3 raw(SO3::exp(Vec3d(0., 0., 2.)), Vec3d(3., 4., 0.));
    SE3 out = raw;
    assert(guard.Apply(2.1, out));
    assert(std::abs(out.translation().norm() - .32) < 1e-9);
    assert(std::abs(out.so3().log().norm() - .35) < 1e-9);
    assert(!guard.Apply(2.1, raw) && !guard.Apply(1., raw) && !guard.Apply(nan, raw));
    SE3 invalid = raw;
    invalid.translation().x() = nan;
    assert(!guard.Apply(2.2, invalid) && guard.stamp == 2.1);
    out = raw;
    assert(guard.Apply(2.5, out));
    assert(std::abs(out.translation().norm() - 1.12) < 1e-9);
    for (int i = 1; i < 20; ++i) {
        out = raw;
        guard.Apply(2.5 + i * .1, out);
    }
    assert(out.matrix().isApprox(raw.matrix()));
    assert(!guard.Apply(8., start) && guard.last.matrix().isApprox(start.matrix()));
    // Exercise the transition at 10 Hz and saturation at 5 Hz. A long
    // sampling gap must never leave credit for later corrections.
    for (const auto dt : {0.005, 0.099, 0.1, 0.15, 0.2, 0.35, 0.5}) {
        loc::OutputContinuity bounded;
        SE3 zero;
        assert(!bounded.Apply(1., zero));
        SE3 candidate = raw;
        assert(bounded.Apply(1. + dt, candidate));
        const double step = candidate.translation().norm();
        assert(step <= .8 + 1e-9);
        if (dt <= .10) assert(std::abs(step - std::max(.025, 3.2 * dt)) < 1e-9);
        if (dt == .15) assert(std::abs(step - .56) < 1e-9);
        if (dt >= .20) assert(std::abs(step - .80) < 1e-9);
        assert(std::abs(candidate.so3().log().norm() - std::max(.025, 3.5 * dt)) < 1e-9);
        assert(!bounded.Apply(3., zero));
        candidate = raw;
        assert(bounded.Apply(3.05, candidate));
        assert(std::abs(candidate.translation().norm() - .16) < 1e-9);
    }
    loc::OutputContinuity tracking;
    SE3 origin;
    assert(!tracking.Apply(5., origin));
    for (int i = 1; i <= 6; ++i) {
        SE3 target(SO3(), Vec3d(4.5, 0., 0.));
        assert(tracking.Apply(5. + .2 * i, target) == (i < 6));
        assert(std::abs(target.translation().x() - std::min(.8 * i, 4.5)) < 1e-9);
    }
    std::cout << "PASS outages, timestamps, rotation, translation and reacquisition\n";
}
