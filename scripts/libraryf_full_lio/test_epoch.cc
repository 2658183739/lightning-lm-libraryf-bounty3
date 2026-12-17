// Exercise the real pose graph. A rejected regression is intentional in this test.
#include "core/localization/pose_graph/pgo.h"
#include <iostream>
#include <stdexcept>

using lightning::loc::PGO;

static void seed(PGO& graph) {
    for (int i = 1; i <= 3; ++i) {
        lightning::NavState state;
        state.timestamp_ = i;
        graph.ProcessLidarOdom(state);
    }
}

static bool locate(PGO& graph, double t) {
    lightning::loc::LocalizationResult result;
    result.lidar_loc_valid_ = true;
    result.lidar_loc_odom_error_normal_ = true;
    result.confidence_ = 1.;
    result.timestamp_ = t;
    return graph.ProcessLidarLoc(result);
}

int main(int argc, char** argv) {
    google::InitGoogleLogging(argv[0]);
    PGO a, b;
    seed(a);
    seed(b);
    if (!locate(a, 2.)) throw std::runtime_error("initial localization rejected");
    if (!locate(b, 1.)) throw std::runtime_error("another instance changed the timestamp");
    if (locate(a, 1.)) throw std::runtime_error("in-session time regression accepted");
    if (!locate(a, 3.)) throw std::runtime_error("monotonic recovery rejected");
    a.Reset();
    seed(a);
    if (!locate(a, 1.)) throw std::runtime_error("previous epoch survived Reset");
    std::cout << "OK: independent pose graphs, one expected rollback rejection, recovery and Reset.\n";
}
