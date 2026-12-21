#pragma once

#include <cmath>

namespace lightning {

// Estimate the vertical direction of the local map from intersecting walls.
// Normals are in the world frame and may have either sign. A floor, a ramp
// or a single family of corridor walls cannot constrain both tilt axes.
struct WallVertical {
    struct Fit {
        double xx = 0., xy = 0., yy = 0., xz = 0., yz = 0.;
        int count = 0;
        void Add(double x, double y, double z) {
            xx += x * x;
            xy += x * y;
            yy += y * y;
            xz += x * z;
            yz += y * z;
            ++count;
        }
        bool Solve(double& u, double& v) const {
            const double det = xx * yy - xy * xy;
            if (count < 40 || !(4. * det > .45 * (xx + yy) * (xx + yy))) return false;
            u = (xy * yz - yy * xz) / det;
            v = (xy * xz - xx * yz) / det;
            return u * u + v * v < .09 * .09;
        }
    } split[2];
    double flat_x = 0., flat_y = 0., flat_z = 0.;
    int flat_count = 0;

    void Add(double x, double y, double z, double residual) {
        if (!(std::abs(residual) <= .05)) return;
        if (std::abs(z) > .977) {
            flat_x += z > 0. ? x : -x;
            flat_y += z > 0. ? y : -y;
            flat_z += std::abs(z);
            ++flat_count;
        }
        if (!(std::abs(z) < .18)) return;
        split[(split[0].count + split[1].count) & 1].Add(x, y, z);
    }
    // Return zero on conflict, a weak vote for two consistent wall fits
    // and full support only for corroboration by horizontal surfaces.
    double Estimate(double home_x, double home_y, double& u, double& v) const {
        double a, b, c, d;
        if (!split[0].Solve(a, b) || !split[1].Solve(c, d) ||
            std::hypot(a - c, b - d) > .05) return 0.;
        u = .5 * (a + c);
        v = .5 * (b + d);
        // Horizontal surfaces can veto a wall-derived tilt. They never
        // supply a target height or set the direction of the correction.
        if (flat_count < 80) return 0.;
        const double x = u - home_x, y = v - home_y;
        const double p = flat_x / flat_z - home_x, q = flat_y / flat_z - home_y;
        const double ew = std::hypot(x, y), ef = std::hypot(p, q);
        const double dot = x * p + y * q;
        if (!(ew > .003 && dot > -.25 * ew * ef)) return 0.;
        return ew > .01 && ef > .025 && dot > .65 * ew * ef ? 1. : .4;
    }
};

}  // namespace lightning
