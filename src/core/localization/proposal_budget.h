#pragma once

#include <cstddef>

namespace lightning::loc {
// Provisional votes cannot initialize the tracker. Spend less on distant
// descriptor tails only after testing an independent rival. The deciding
// vote must always exercise the original, exhaustive ambiguity check.
inline bool CanShortlist(bool exhaustive, std::size_t tried, double top_descriptor,
                         double first_fit, double rival_fit, double next_descriptor) {
    return !exhaustive && tried >= 2 && top_descriptor >= .8 && first_fit >= 2.4 &&
           rival_fit < .85 * first_fit && next_descriptor < .95 * top_descriptor;
}

// A budget cut here is *only* a rejection of the current view. Never use
// an incomplete search to resolve a conflict in favor of either candidate.
inline bool AbstainOnProbe(bool exhaustive, std::size_t tried, bool viable, bool conflict,
                           double top_descriptor, double next_descriptor) {
    if (exhaustive || tried < 2) return false;
    return conflict || (!viable && tried >= 4 && next_descriptor < .95 * top_descriptor);
}
}  // namespace lightning::loc
