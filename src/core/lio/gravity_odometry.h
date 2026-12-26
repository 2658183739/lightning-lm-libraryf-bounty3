#pragma once

#include <algorithm>
#include <cmath>
#include "common/eigen_types.h"

namespace lightning {

// Causal local odometry. Integrate each increment once in a slowly changing
// gravity basis. Rotating the entire trajectory at every update would turn a
// small tilt correction into a position jump far from the frame origin.
// This frame has its own origin. It is neither the map frame nor a static TF.
struct GravityOdometry {
    double stamp = -1.;
    Vec3d position = Vec3d::Zero();
    Vec3d up = Vec3d::UnitZ();
    SO3 orientation;
    bool refreshed = false;

    // A rejected scan is a lapse in gravity observation, not an accepted
    // pose. Age the tilt confidence without integrating its displacement
    // or exposing a new stamp to a pose reader.
    void Hold(double time) {
        if (!ready_ || !std::isfinite(time) || time <= basis_time_) return;
        refreshed = false;
        trust_ = std::max(0., trust_ - std::min(12., time - basis_time_));
        basis_time_ = time;
    }

    double BasisTime() const { return basis_time_; }

    bool Update(double time, const Vec3d& p, const SO3& r, const Vec3d& gravity,
                const Vec3d& bias, bool trusted) {
        if (!std::isfinite(time) || time < 0. || !p.allFinite() || !r.matrix().allFinite() ||
            (ready_ && time <= basis_time_))
            return false;
        // R(a - ba) + g = R a - (R ba - g). Keep the raw ESKF state intact.
        Vec3d observed = r * bias - gravity;
        const double magnitude = observed.norm();
        refreshed = trusted && magnitude > 8. && magnitude < 12. && bias.norm() <= .8;
        if (refreshed) {
            // Only slowly admit extra tilt compensation when the component
            // of accelerometer bias perpendicular to gravity is stable.
            // A bounded empirical gain, never a measurement of floor height.
            // During an outage the last accepted basis remains fixed.
            observed /= magnitude;
            if (ready_ && up.dot(observed) < std::cos(.10)) refreshed = false;
        }
        if (!ready_ && !refreshed) return false;
        const double dt = ready_ ? std::min(.25, time - basis_time_) : 0.;
        if (refreshed) {
            const Vec3d world = r * bias;
            const Vec3d lateral = world - observed * observed.dot(world);
            const bool stable = (bias - last_bias_).norm() < .012 && time - basis_time_ <= .5;
            trust_ = std::clamp(trust_ + dt * (stable ? 1. : -4.), 0., 12.);
            last_bias_ = bias;
            const double confidence = std::clamp((trust_ - 2.) / 10., 0., 1.);
            const double extra = std::min(.45, .065 / std::max(1.e-8, lateral.norm()));
            observed = (observed + (confidence * extra / magnitude) * lateral).normalized();
            const double gain = ready_ ? std::min(.2, (time - basis_time_) * .5) : 1.;
            up = ((1. - gain) * up + gain * observed).normalized();
        } else {
            trust_ = std::max(0., trust_ - std::min(12., time - basis_time_));
        }
        Vec3d axis = up.cross(Vec3d::UnitZ());
        const double sine = axis.norm();
        if (sine > 1e-10) axis *= std::atan2(sine, up.z()) / sine;
        else axis = Vec3d(up.z() >= 0. ? 0. : std::acos(-1.), 0., 0.);
        const SO3 level = SO3::exp(axis);
        if (ready_) position += level * (p - last_);
        orientation = level * r;
        last_ = p;
        stamp = time;
        basis_time_ = time;
        ready_ = true;
        return true;
    }
   private:
    double basis_time_ = -1.;
    bool ready_ = false;
    Vec3d last_ = Vec3d::Zero();
    Vec3d last_bias_ = Vec3d::Zero();
    double trust_ = 0.;
};
}  // namespace lightning
