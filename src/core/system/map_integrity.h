#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

namespace lightning::deploy {

// Finalization may change the graph, including on a failed save. Keep only
// poses, never copy scans. Roll back before the caller can inspect or retry.
template <typename Frames, typename Pose>
class PoseTransaction {
    const Frames& graph_;
    std::vector<Pose> original_;
public:
    explicit PoseTransaction(const Frames& graph) : graph_(graph) {
        original_.reserve(graph.size());
        for (const auto& f : graph) original_.push_back(f->GetOptPose());
    }
    PoseTransaction(const PoseTransaction&) = delete;
    PoseTransaction& operator=(const PoseTransaction&) = delete;
    void Accept() { original_.clear(); }
    ~PoseTransaction() {
        for (std::size_t i = 0; i < original_.size(); ++i) graph_[i]->SetOptPose(original_[i]);
    }
};

// The optimizer keeps its own estimates and an "already verified" generation.
// Reverting keyframes alone would leak a rejected correction into a retry.
template <typename Vertices, typename Pose>
class VertexTransaction {
    const Vertices* vertices_;
    std::size_t* generation_;
    std::size_t before_;
    std::vector<Pose> estimates_;
public:
    VertexTransaction(const Vertices* vertices, std::size_t* generation)
        : vertices_(vertices), generation_(generation), before_(generation ? *generation : 0) {
        if (!vertices) return;
        estimates_.reserve(vertices->size());
        for (const auto& v : *vertices) estimates_.push_back(v->Estimate());
    }
    VertexTransaction(const VertexTransaction&) = delete;
    VertexTransaction& operator=(const VertexTransaction&) = delete;
    void Accept() { generation_ = nullptr; }
    ~VertexTransaction() {
        if (!generation_) return;
        *generation_ = before_;
        for (std::size_t i = 0; i < estimates_.size(); ++i) (*vertices_)[i]->SetEstimate(estimates_[i]);
    }
};

// No flat-floor or known endpoint assumption. A rigid yaw / translation
// cannot change horizontal chord lengths. A real climb appears in both
// the fixed and the causally levelled increments. These consistency limits
// are local engineering safeguards, not accuracy guarantees.
struct MapIntegrity {
    double arc_m = 0., chord_error_m = 0., gravity_error_m = 0.;
    double missing_s = 0., elapsed_s = 0.;
    const char* Reject() const {
        if (!std::isfinite(arc_m) || !std::isfinite(chord_error_m) ||
            !std::isfinite(gravity_error_m) || !std::isfinite(missing_s) ||
            !std::isfinite(elapsed_s) || elapsed_s < 0.) return "invalid";
        if (chord_error_m > 2. + .02 * arc_m) return "horizontal-deformation";
        if (missing_s > std::max(3., .08 * elapsed_s) &&
            std::abs(gravity_error_m) > std::max(3., 1. + .01 * arc_m))
            return "gravity-disagreement";
        return nullptr;
    }
};

}  // namespace lightning::deploy
