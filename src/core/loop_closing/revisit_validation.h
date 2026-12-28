#pragma once

#include <algorithm>
#include <cmath>
#include <utility>
#include <set>

namespace lightning::revisit {
// Each occupied cell counts once, so one dense facade cannot dominate.
// Return the RMS width perpendicular to the principal horizontal axis.
inline double Width(const std::set<std::pair<int,int>>& cells) {
    if (cells.size() < 8) return 0.;
    double sx=0., sy=0., xx=0., yy=0., xy=0.;
    for (const auto& [i,j]:cells) {
        const double x=i*3., y=j*3.;
        sx+=x; sy+=y; xx+=x*x; yy+=y*y; xy+=x*y;
    }
    const double n=cells.size();
    xx=xx/n-(sx/n)*(sx/n); yy=yy/n-(sy/n)*(sy/n);
    xy=xy/n-(sx/n)*(sy/n);
    return std::sqrt(std::max(0.,.5*(xx+yy-std::hypot(xx-yy,2.*xy))));
}

// A local ICP refinement of the same mode is not a competing explanation.
// Compare only training scores. Never pick a winner on reserved scans.
inline bool Distinct(double translation_m, double angle_rad) {
    return translation_m > .8 || angle_rad > .07;
}
inline const char* Check(double train, double alternative, double prior,
                         double forward, double reverse, double width, double core, double bias = 0.) {
    if (!(std::isfinite(train) && std::isfinite(alternative) && std::isfinite(prior) &&
          std::isfinite(forward) && std::isfinite(reverse) && std::isfinite(width) &&
          std::isfinite(core) && std::isfinite(bias))) return "invalid";
    if (!(train>0.) || alternative >= .95*train) return "ambiguous";
    if (std::min(forward,reverse)<=.29) return "support";
    if (std::min(forward,reverse)<=prior+.14) return "gain";
    // Smaller than half the cell pitch is compatible with one quantized wall.
    if (width < 1.5) return "narrow";
    // Require a concentrated core at half radius in both directions.
    if (core < .38) return "diffuse";
    // A coherent offset can survive a wall match, e.g. translating along
    // vertical surfaces. Use all inliers, including ground, on held-out scans.
    if (bias > .032) return "biased";  // One tenth of the inlier radius.
    return nullptr;
}
}  // namespace lightning::revisit
