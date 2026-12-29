#pragma once

#include <cmath>

namespace lightning {

// Only a continuous run of IMU samples may bridge a decimated scan.
// Feed *every* predicted frame, including ones with no LiDAR update.
// A later good packet does not heal an earlier hole in the same interval.
struct IslandCoverage {
    double begin = -1., last = -1.;

    void Observe(double time, bool valid) {
        if (!(valid && std::isfinite(time) && time >= 0.)) {
            begin = last = -1.;
            return;
        }
        if (time < last || time - last > .04 || begin < 0.) begin = time;
        last = time;
    }
    bool Covers(double start, double end) const {
        return std::isfinite(start) && std::isfinite(end) &&
               begin >= 0. && begin <= start + .02 && std::abs(end - last) <= .02 &&
               end > start && end - start <= .45;
    }
};

}  // namespace lightning
