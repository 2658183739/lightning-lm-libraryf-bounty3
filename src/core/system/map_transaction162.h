#pragma once

#include <cerrno>
#include <cstdlib>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

namespace lightning::deploy {

// One map is a set of interdependent files. Publish the set with one rename,
// even on a retry. Never delete an old destination to make room for the new one.
class MapTransaction {
    using Path = std::filesystem::path;
    Path destination_;
    Path staging_;

    void CheckDestination() const {
        namespace fs = std::filesystem;
        const auto status = fs::symlink_status(destination_);
        if (status.type() != fs::file_type::not_found &&
            (!fs::is_directory(status) || !fs::is_empty(destination_))) {
            throw std::runtime_error("Map destination must be absent or an empty directory: " + destination_.string());
        }
    }

   public:
    explicit MapTransaction(Path destination) : destination_(std::move(destination)) {
        while (!destination_.empty() && destination_.filename().empty() && destination_ != destination_.root_path())
            destination_ = destination_.parent_path();
        const auto leaf = destination_.filename();
        if (leaf.empty() || leaf == "." || leaf == "..") throw std::invalid_argument("Invalid map destination");
        CheckDestination();
        const auto parent = destination_.parent_path();
        if (!parent.empty()) std::filesystem::create_directories(parent);
        auto name = (parent / ".lightning-pending-XXXXXX").string();
        if (!::mkdtemp(name.data())) throw std::system_error(errno, std::generic_category(), "Map staging");
        staging_ = name;
    }
    MapTransaction(const MapTransaction&) = delete;
    MapTransaction& operator=(const MapTransaction&) = delete;

    ~MapTransaction() {
        if (staging_.empty()) return;
        std::error_code ec;
        std::filesystem::remove_all(staging_, ec);
    }

    const Path& Directory() const { return staging_; }
    void Commit() {
        if (staging_.empty()) throw std::logic_error("Map already published");
        CheckDestination();
        std::filesystem::rename(staging_, destination_);
        staging_.clear();
    }
};

}  // namespace lightning::deploy
