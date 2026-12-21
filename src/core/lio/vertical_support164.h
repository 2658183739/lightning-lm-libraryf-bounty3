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

    void Add(double x, double y, double z, double residual) {
        if (!(std::abs(residual) <= .05 && std::abs(z) < .18)) return;
        split[(split[0].count + split[1].count) & 1].Add(x, y, z);
    }
    bool Estimate(double& u, double& v) const {
        double a, b, c, d;
        if (!split[0].Solve(a, b) || !split[1].Solve(c, d) ||
            std::hypot(a - c, b - d) > .05) return false;
        u = .5 * (a + c);
        v = .5 * (b + d);
        return true;
    }
};

}  // namespace lightning
