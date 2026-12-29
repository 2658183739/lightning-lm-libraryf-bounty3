// Standalone, compile with -UNDEBUG. No ROS graph, bags or robots required.
#include "core/lio/recovery_seal.h"
#include <cassert>
#include <initializer_list>
#include <limits>

int main() {
    using lightning::RecoverySeal;
    constexpr auto nan = std::numeric_limits<double>::quiet_NaN();
    RecoverySeal gate;
    assert(!gate.Ready() && !gate.Waiting() && !gate.Expired());
    gate.Observe(1., 1.);
    assert(gate.Count() == 0);
    for (const bool surveyed : {false, true}) {
        const double limit = surveyed ? .30 : .15;
        gate.Start(3., surveyed);
        assert(gate.Waiting() && !gate.Ready() && gate.Count() == 0);
        gate.Observe(3.59, 1.);
        assert(gate.Count() == 0);
        gate.Observe(3.61, limit);
        gate.Observe(3.61, 1.);
        gate.Observe(3.66, 1.);
        gate.Observe(3.42, 1.);
        assert(gate.Count() == 1);
        gate.Observe(3.81, limit);
        assert(gate.Count() == 2 && !gate.Ready());
        gate.Observe(4., limit - .001);
        assert(gate.Count() == 0);
        gate.Observe(4.20, limit);
        gate.Observe(4.40, limit);
        gate.Observe(4.60, limit);
        assert(gate.Ready() && !gate.Waiting() && !gate.Expired());
        gate.Observe(5., 0.);
        assert(gate.Ready());

        gate.Start(0., surveyed);
        gate.Observe(.60, limit);
        gate.Observe(1.08, limit);
        assert(gate.Count() == 1);
        gate.Observe(1.29, nan);
        assert(gate.Count() == 0);
        gate.Observe(1.39, 1.02);
        assert(gate.Count() == 0);
        gate.Observe(1.52, limit);
        gate.Observe(1.60, limit);
        gate.Observe(1.68, 1.);
        assert(surveyed ? gate.Expired() : gate.Ready());
        gate.Start(10., surveyed);
        assert(!gate.InWindow(9.99) && !gate.InWindow(nan));
        assert(gate.InWindow(11.64) && gate.InWindow(11.70) == !surveyed);
        gate.Observe(11.64, limit);
        gate.Observe(11.81, limit);
        gate.Observe(12.01, limit);
        assert(surveyed ? gate.Expired() : gate.Ready());
        gate.Start(0., surveyed);
        gate.Observe(.80, limit);
        gate.Observe(.91, limit);
        gate.Observe(2.51, limit);
        gate.Observe(2.72, limit);
        assert(!gate.Ready() && gate.Expired());
        gate.Start(1., surveyed);
        gate.Observe(nan, limit);
        assert(!gate.Ready() && gate.Expired());
        gate.Start(nan, surveyed);
        assert(!gate.Ready() && gate.Expired());
    }
}
