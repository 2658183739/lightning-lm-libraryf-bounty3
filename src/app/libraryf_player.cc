// Offline workstation helper. Same ROS 2 transport and sensor QoS as the
// CLI. Keep both original writers alive briefly after the last publication.
#include <chrono>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rosbag2_transport/player.hpp>

int main(int argc, char** argv) {
    if (argc != 3 || (std::string(argv[2]) != "1" && std::string(argv[2]) != "2")) {
        std::cerr << "Usage: libraryf_player BAG_DIRECTORY 1|2\n";
        return 2;
    }
    rclcpp::init(argc, argv);
    int result = 0;
    try {
        rosbag2_storage::StorageOptions storage{};
        storage.uri = argv[1];
        rosbag2_transport::PlayOptions options{};
        options.start_paused = true;
        options.disable_keyboard_controls = true;
        options.read_ahead_queue_size = 2500;
        options.rate = std::stof(argv[2]);
        options.topics_to_filter = {"/LIDAR/POINTS", "/IMU"};
        options.topic_qos_profile_overrides.emplace("/LIDAR/POINTS", rclcpp::QoS(16).best_effort());
        options.topic_qos_profile_overrides.emplace("/IMU", rclcpp::QoS(1000).best_effort());
        auto player = std::make_shared<rosbag2_transport::Player>(storage, options);
        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(player);
        std::thread services([&] { executor.spin(); });
        try {
            player->play();
            // Unacknowledged traffic has no completion barrier. This grace
            // period changes no timestamps, publishes no duplicates and
            // never substitutes for the subsequent raw receive audit.
            std::this_thread::sleep_for(std::chrono::seconds(1));
            std::cout << "Best-effort writer grace period completed (1000 ms)\n";
        } catch (...) {
            rclcpp::shutdown();
            services.join();
            throw;
        }
        executor.cancel();
        services.join();
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        result = 1;
    }
    if (rclcpp::ok()) rclcpp::shutdown();
    return result;
}
