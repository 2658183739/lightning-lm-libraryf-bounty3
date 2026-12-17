//
// Created by xiang on 23-2-7.
//

#include "tiled_map_chunk.h"

#include <pcl/io/pcd_io.h>
#include <filesystem>
#include <stdexcept>

namespace lightning {

void MapChunk::AddPoint(const PointType& pt) {
    if (cloud_ == nullptr) {
        cloud_.reset(new PointCloudType);
        cloud_->reserve(50000);
    }
    cloud_->points.emplace_back(pt);
    loaded_ = true;
}

void MapChunk::LoadCloud(bool optional) {
    CloudPtr cloud(new PointCloudType);
    // Dynamic layers need not exist. Required tiles and corrupt existing files
    // still fail explicitly instead of being marked successfully loaded.
    if (!(optional && !std::filesystem::exists(filename_)) &&
        pcl::io::loadPCDFile(filename_, *cloud) < 0) {
        throw std::runtime_error("Cannot load map tile: " + filename_);
    }
    cloud_ = cloud;
    loaded_ = true;
}

void MapChunk::PackXYZ() {
    if (!cloud_) return;
    std::vector<Eigen::Vector3f> packed;
    packed.reserve(cloud_->size());
    for (const auto& p : *cloud_) packed.emplace_back(p.getVector3fMap());
    xyz_.swap(packed);
    cloud_.reset();
}

CloudPtr MapChunk::Geometry() const {
    if (cloud_ || !loaded_) return cloud_;
    CloudPtr result(new PointCloudType);
    result->resize(xyz_.size());
    for (size_t i = 0; i < xyz_.size(); ++i) result->at(i).getVector3fMap() = xyz_[i];
    return result;
}

CloudPtr MapChunk::Original() const {
    if (cloud_ || !loaded_) return cloud_;
    MapChunk copy;
    copy.filename_ = filename_;
    copy.LoadCloud();
    return copy.cloud_;
}

void MapChunk::Unload() {
    std::vector<Eigen::Vector3f>().swap(xyz_);
    cloud_ = nullptr;
    loaded_ = false;
}

}  // namespace lightning
