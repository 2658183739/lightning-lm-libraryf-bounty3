#pragma once

#include <flann/flann.hpp>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>
#include "common/point_def.h"

namespace lightning::loc {

// The fine fit reads XYZ only. Keep exactly one packed array for both
// nearest-neighbour queries and residuals. Its order matches the tile walk.
// FLANN must be destroyed first since its rows borrow this immutable storage.
class TrackingIndex {
    using Tree = flann::Index<flann::L2_Simple<float>>;
    std::vector<float> xyz_;
    std::unique_ptr<Tree> tree_;

   public:
    explicit TrackingIndex(const std::vector<CloudPtr>& tiles) {
        size_t count = 0;
        for (const auto& tile : tiles) if (tile) count += tile->size();
        xyz_.reserve(3 * count);
        for (const auto& tile : tiles) {
            if (!tile) continue;
            for (const auto& p : *tile) {
                if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
                xyz_.push_back(p.x);
                xyz_.push_back(p.y);
                xyz_.push_back(p.z);
            }
        }
        Build();
    }
    explicit TrackingIndex(std::vector<float> xyz) : xyz_(std::move(xyz)) {
        if (xyz_.size() % 3) throw std::invalid_argument("TrackingIndex needs complete XYZ triples");
        Build();
    }

   private:
    void Build() {
        if (xyz_.empty()) return;
        flann::Matrix<float> rows(xyz_.data(), xyz_.size() / 3, 3);
        // Same leaf size and exact distance as PCL. No second reordered copy.
        tree_ = std::make_unique<Tree>(rows, flann::KDTreeSingleIndexParams(15, false));
        tree_->buildIndex();
    }

   public:
    bool empty() const { return !tree_; }
    const float* point(size_t i) const { return xyz_.data() + 3 * i; }
    bool nearest(const PointType& p, size_t& index, float& distance) const {
        if (!tree_ || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return false;
        float q[] = {p.x, p.y, p.z};
        flann::Matrix<float> query(q, 1, 3), distances(&distance, 1, 1);
        flann::Matrix<size_t> indices(&index, 1, 1);
        return tree_->knnSearch(query, indices, distances, 1, flann::SearchParams(-1)) == 1;
    }
};
}  // namespace lightning::loc
