// Standalone causal and geometric checks. Build with assertions enabled.
#include "core/lio/history162.h"
#include "core/lio/vertical_support164.h"
#include <cassert>
#include <iostream>
using namespace lightning;

static void plane(WallVertical& fit, double x, double y, double z, double r = 0.) {
    const double length = std::sqrt(x*x + y*y + z*z);
    fit.Add(x/length, y/length, z/length, r);
}

int main() {
    double u = 0., v = 0.;
    auto estimate = [&](const WallVertical& w) { return w.Estimate(0., 0., u, v); };
    WallVertical floor, passage, walls, split, invalid, low;
    for (int i = 0; i < 120; ++i) {
        const double s = (i & 4) ? -1. : 1.;
        plane(floor, .06*s, -.04*s, s);
        plane(passage, s, 0., -.03*s);
        auto add = [&](WallVertical& fit, double sign, double r) {
            if (i & 2) plane(fit, s, 0., -.03*s*sign, r);
            else plane(fit, 0., s, .02*s*sign, r);
        };
        add(walls, 1., .01);
        add(split, (i & 1) ? 1. : -1., .01);
        add(invalid, 1., .06);
        if (i < 79) add(low, 1., .01);
    }
    assert(!estimate(floor));
    assert(!estimate(walls));
    WallVertical opposite = walls, weak = walls;
    for (int i = 0; i < 100; ++i) {
        for (auto w : {&passage, &walls, &split, &invalid, &low}) plane(*w, .06, -.04, 1.);
        plane(opposite, -.06, .04, 1.);
        plane(weak, .01, 0., 1.);
    }
    assert(!estimate(passage) && !estimate(split));
    assert(!estimate(low) && !estimate(invalid));
    assert(!estimate(opposite));
    assert(estimate(weak) > 0. && estimate(weak) < 1.);
    assert(estimate(walls) == 1.);
    assert(std::abs(u - .03) < 1e-9 && std::abs(v + .02) < 1e-9);
    assert(!walls.Estimate(.03, -.02, u, v));
    // One-way ascent, stair steps and a turn with a genuine height change.
    TiltEvidence slope, stairs, turn;
    for (int i = 0; i <= 40; ++i) {
        slope.Observe(Vec3d(i, 0., .08*i), i == 40);
        stairs.Observe(Vec3d(0., i, (i/2)*.25), i == 40);
        turn.Observe(Vec3d(std::min(i, 20), std::max(0, i-20), .1*i), i == 40);
    }
    assert(!slope.allow && !stairs.allow && turn.allow);
    // A later turn does not reverse an already made decision.
    slope.Observe(Vec3d::Zero(), true);
    assert(!slope.allow);
    ExportHealth health;
    assert(health.CanSave(false) && !health.CanSave(true));
    health.Check(Vec3d(8.,0.,0.), Vec3d::Zero(), .1, false);
    assert(!health.CanSave(false));
    std::cout << "PASS wall support, vetoes, signed normals, grade, stairs, turn and export guard\n";
}
