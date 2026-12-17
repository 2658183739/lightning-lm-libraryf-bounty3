#pragma once

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <rclcpp/rclcpp.hpp>

namespace lightning {

// The replay harness launches one process per run, with a fresh working
// directory. Each subscription owns a separate buffered trace, closed on
// teardown. Do not log per-message timestamps on the robot.
inline auto ReplayTrace(const char* path) {
    std::shared_ptr<std::ofstream> file;
    if (std::getenv("LF_EXPERIMENT_REPLAY_MATCH")) {
        file = std::make_shared<std::ofstream>(path);
        if (!*file) throw std::runtime_error("Cannot create replay timestamp trace");
    }
    return [file](const auto& stamp) {
        if (file) *file << (1000000000LL * stamp.sec + stamp.nanosec) << '\n';
    };
}

// A separate observer can see the graph before a best-effort reader is
// matched. Check both readers inside the application while playback is paused.
// Only the isolated workstation harness opts in. Keep the timer alive in Spin.
template <class Cloud, class Imu>
rclcpp::TimerBase::SharedPtr ReplayMatchTimer(const rclcpp::Node::SharedPtr& node,
                                             const Cloud& cloud, const Imu& imu) {
    if (!std::getenv("LF_EXPERIMENT_REPLAY_MATCH") || !cloud || !imu) return {};
    auto timer = std::make_shared<std::weak_ptr<rclcpp::TimerBase>>();
    // Refresh only while the player is paused. A single positive check can
    // go stale during discovery or while the player service is busy.
    struct Match {
        unsigned count = 0;
        long long epoch = 0;
    };
    auto state = std::make_shared<Match>();
    auto active = node->create_wall_timer(std::chrono::milliseconds(100), [cloud, imu, timer, state]() {
        auto& count = state->count;
        auto& epoch = state->epoch;
        if (std::ifstream("ready.json")) {
            if (auto self = timer->lock()) self->cancel();
            return;
        }
        if (cloud->get_publisher_count() != 1 || imu->get_publisher_count() != 1) {
            if (count == 10) std::remove("readers.ready");
            count = 0;
            return;
        }
        using namespace std::chrono;
        const auto now = duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
        if (count < 10) {
            if (++count < 10) return;
            epoch = now;
        }
        std::ofstream file("readers.tmp");
        file << epoch << ' ' << now << '\n';
        file.close();
        if (file) std::rename("readers.tmp", "readers.ready");
    });
    *timer = active;
    return active;
}

}  // namespace lightning
