#include "core/system/map_integrity.h"
#include "core/system/map_transaction162.h"

#include <cassert>
#include <filesystem>
#include <fstream>
#include <limits>
#include <stdexcept>
#include <string>

using namespace lightning::deploy;
namespace fs = std::filesystem;
struct Node {
    int pose, estimate;
    int GetOptPose() const { return pose; }
    void SetOptPose(int p) { pose = p; }
    int Estimate() const { return estimate; }
    void SetEstimate(int p) { estimate = p; }
};

int main() {
    LevelAudit ramp;
    ramp.arc = 250.;
    for (int i = 0; i <= 100; ++i) {
        // Same stair motion in both estimates, with different origins.
        const double z = (i / 4) * .18;
        ramp.samples.push_back({double(i), (z + 8.) - z});
    }
    assert(!ramp.Reject());
    for (double sign : {-1., 1.}) {
        auto bowed = ramp, drifting = ramp;
        for (int i = 0; i <= 100; ++i) {
            if (i >= 20 && i < 35) bowed.samples[i].delta += sign * 2.2;
            drifting.samples[i].delta += sign * .031 * i;
        }
        assert(std::string(bowed.Reject()) == "interior-height");
        assert(std::string(drifting.Reject()) == "paired-height-drift");
        bowed.arc = drifting.arc = 500.;
        assert(!bowed.Reject() && !drifting.Reject());
    }
    auto lost = ramp;
    lost.samples.erase(lost.samples.begin() + 8, lost.samples.begin() + 24);
    assert(std::string(lost.Reject()) == "level-coverage");
    lost = ramp;
    lost.samples[14].time = lost.samples[13].time;
    assert(std::string(lost.Reject()) == "level-coverage");
    lost = ramp;
    lost.samples[14].delta = std::numeric_limits<double>::quiet_NaN();
    assert(std::string(lost.Reject()) == "level-invalid");
    lost = ramp;
    for (int i = 0; i < 5; ++i) lost.samples[i+5].delta += 6.;
    assert(!lost.Reject());
    lost.samples[10].delta += 6.;
    assert(std::string(lost.Reject()) == "interior-height");
    Node a{1, 2}, b{3, 4};
    std::vector<Node*> graph{&a, &b};
    std::size_t verified = 4;
    MapIntegrity check{400., 1., 1., 80., 300.};
    MapIntegrity runaway{68779.4, 398.69, 0., 118.192, 356.601};
    assert(std::string(runaway.Reject()) == "implausible-motion");
    MapIntegrity warped{400., 3.9, .2, 96., 350., -4., .035};
    assert(std::string(warped.Reject()) == "coupled-deformation");
    for (double missing : {0., 24., 70.}) {
        warped.missing_s = missing;
        assert(!warped.Reject());
    }
    for (double sign : {-1., 1.}) {
        MapIntegrity partial{400., 2.5, sign * 4., 96., 350., -sign * 2.3, .062};
        assert(std::string(partial.Reject()) == "unresolved-tilt");
        partial.verified_vertical_change_m = -sign * 4.;
        assert(!partial.Reject());
        partial.chord_error_m = 0.;
        partial.verified_vertical_change_m = sign * 5.;
        assert(!partial.Reject());
    }
    MapIntegrity conflicting{480., 4.82, 1.59, 114., 356., -2.85, .10};
    assert(std::string(conflicting.Reject()) == "tilt-and-deformation");
    conflicting.missing_s = 0.;
    assert(!conflicting.Reject());
    conflicting.missing_s = 114.;
    conflicting.chord_error_m = .25;
    assert(!conflicting.Reject());
    conflicting.chord_error_m = 4.82;
    conflicting.tilt_change = .03;
    assert(!conflicting.Reject());
    conflicting.tilt_change = std::numeric_limits<double>::infinity();
    assert(conflicting.Reject());
    MapIntegrity edge{105., 0., 0., 0., 10.};
    assert(!edge.Reject());
    edge.arc_m += .001;
    assert(edge.Reject());
    assert(!check.Reject());
    check.gravity_error_m = -6.;
    assert(check.Reject());
    check.verified_vertical_change_m = 1.5;
    assert(check.Reject());
    check.verified_vertical_change_m = 5.;
    assert(!check.Reject());
    check.chord_error_m = 5.;
    assert(check.Reject());
    check.chord_error_m = 1.;
    check.gravity_error_m = -11.;
    check.verified_vertical_change_m = 10.;
    assert(check.Reject());
    check.gravity_error_m = check.verified_vertical_change_m = 0.;
    check.chord_error_m = 8.;
    assert(check.Reject());
    check.missing_s = 0.;
    assert(!check.Reject());
    check.chord_error_m = 11.;
    assert(check.Reject());
    check.chord_error_m = std::numeric_limits<double>::quiet_NaN();
    assert(check.Reject());

    auto pattern = (fs::temp_directory_path()/"lightning-test-XXXXXX").string();
    if (!::mkdtemp(pattern.data())) return 2;
    const fs::path root(pattern);
    const auto target = root/"map";
    fs::path stage;
    try {
        MapTransaction tx(target);
        stage = tx.Directory();
        PoseTransaction<decltype(graph), int> poses(graph);
        VertexTransaction<decltype(graph), int> vertices(&graph, &verified);
        a.pose = b.estimate = 44;
        verified = 10;
        std::ofstream(stage/"new") << "bad";
        // Another writer won the publish race. Preserve that writer's map.
        fs::create_directory(target);
        std::ofstream(target/"valid") << "old";
        tx.Commit();
        return 3;
    } catch (const std::exception&) {
        assert(a.pose == 1 && b.estimate == 4 && verified == 4);
        assert(!fs::exists(stage) && !fs::exists(target/"new"));
        std::string data;
        std::ifstream(target/"valid") >> data;
        assert(data == "old");
    }
    {
        MapTransaction tx(root/"good");
        PoseTransaction<decltype(graph), int> poses(graph);
        VertexTransaction<decltype(graph), int> vertices(&graph, &verified);
        b.pose = a.estimate = 5;
        verified = 6;
        std::ofstream(tx.Directory()/"new") << "ok";
        tx.Commit();
        vertices.Accept();
        poses.Accept();
    }
    assert(verified == 6 && b.pose == 5 && a.estimate == 5);
    assert(fs::exists(root/"good"/"new"));
    fs::remove_all(root);
}
