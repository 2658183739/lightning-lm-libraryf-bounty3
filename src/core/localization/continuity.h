#pragma once
#include <algorithm>
#include <cmath>
#include "common/eigen_types.h"

namespace lightning::loc {

// Bound only continuous public output. Never feed a delayed correction back
// into registration, the graph, or its confidence tests. A long outage starts
// a new segment instead of interpolating across unobserved space.
struct OutputContinuity {
    // An IMU-only prediction is no longer a current lidar observation.
    static bool Stale(double stamp, double last_lio) {
        return last_lio >= 0. && stamp - last_lio > 1.;
    }

    double stamp = -1.;
    SE3 last;
    bool Apply(double now, SE3& pose) {
        if (!std::isfinite(now) || !pose.matrix().allFinite()) return false;
        const double dt = now - stamp;
        if (stamp >= 0. && dt <= 0.) return false;
        bool limited = false;
        if (stamp >= 0. && dt <= .5) {
            const Vec3d delta = pose.translation() - last.translation();
            const double distance = delta.norm();
            // Keep the short-interval IMU and 10 Hz budget. At a slower match
            // cadence use the spare distance up to 80 cm, without banking
            // unused steps across calls or changing the estimator's pose.
            const double catch_up = 1.6 * std::max(0., dt - .10);
            const double step = std::clamp(3.2 * dt + catch_up, .025, .80);
            if (distance > step) {
                pose.translation() = last.translation() + delta * (step / distance);
                limited = true;
            }
            const Vec3d angle = (last.so3().inverse() * pose.so3()).log();
            const double limit = std::max(.025, 3.5 * dt);
            if (angle.norm() > limit) {
                pose.so3() = last.so3() * SO3::exp(angle.normalized() * limit);
                limited = true;
            }
        }
        stamp = now;
        last = pose;
        return limited;
    }
};
}  // namespace lightning::loc
