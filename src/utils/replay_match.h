#pragma once

#include <chrono>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <rclcpp/rclcpp.hpp>

namespace lightning {

// A separate observer can see the graph before a best-effort reader is
// matched. Check both readers inside the application while playback is paused.
// Only the isolated workstation harness opts in. Keep the timer alive in Spin.
template <class Cloud, class Imu>
rclcpp::TimerBase::SharedPtr ReplayMatchTimer(const rclcpp::Node::SharedPtr& node,
                                             const Cloud& cloud, const Imu& imu) {
    if (!std::getenv("LF_EXPERIMENT_REPLAY_MATCH") || !cloud || !imu) return {};
    auto timer = std::make_shared<std::weak_ptr<rclcpp::TimerBase>>();
    auto count = std::make_shared<unsigned>(0);
    auto active = node->create_wall_timer(std::chrono::milliseconds(100), [cloud, imu, timer, count]() {
        if (cloud->get_publisher_count() != 1 || imu->get_publisher_count() != 1) {
            *count = 0;
            return;
        }
        if (++*count == 10) {
            std::ofstream("readers.ready") << "matched\n";
            if (auto self = timer->lock()) self->cancel();
        }
    });
    *timer = active;
    return active;
}

}  // namespace lightning
