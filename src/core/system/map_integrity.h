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
    double verified_vertical_change_m = 0.;
    double tilt_change = 0.;
    const char* Reject() const {
        if (!std::isfinite(arc_m) || !std::isfinite(chord_error_m) ||
            !std::isfinite(gravity_error_m) || !std::isfinite(missing_s) ||
            !std::isfinite(elapsed_s) || !std::isfinite(verified_vertical_change_m) ||
            !std::isfinite(tilt_change) || tilt_change < 0. ||
            elapsed_s < 0. || arc_m < 0. || chord_error_m < 0. || missing_s < 0.) return "invalid";
        // Reject a runaway estimate before using path length as an error
        // budget. This must also work without the deployment environment.
        // Generous M20 envelope with 5 m of startup / measurement slack.
        if (arc_m > 5. + 10. * elapsed_s) return "implausible-motion";
        const bool degraded = missing_s > std::max(3., .08 * elapsed_s);
        if (chord_error_m > 2. + (degraded ? .01 : .02) * arc_m) return "horizontal-deformation";
        // A biased gravity estimate can cancel the endpoint height error
        // even though the in-flight vertical and map geometry disagree.
        if (degraded && tilt_change > .075 && chord_error_m > std::max(2., .0075 * arc_m))
            return "tilt-and-deformation";
        // Under sustained loss a revisit can close the endpoint despite
        // deformation in the interior. Require independent horizontal and
        // vertical evidence. A climb or a large correction alone is valid.
        if (missing_s > std::max(3., .20 * elapsed_s)) {
            const double lift = std::abs(verified_vertical_change_m);
            if (chord_error_m > std::max(3., .009 * arc_m) && lift > std::max(3., .008 * arc_m))
                return "coupled-deformation";
            if (tilt_change > .05 && chord_error_m > std::max(2., .005 * arc_m) &&
                std::abs(gravity_error_m) > std::max(3., .0075 * arc_m) &&
                lift > std::max(2., .005 * arc_m) &&
                gravity_error_m * verified_vertical_change_m < 0. && lift < std::abs(gravity_error_m))
                return "unresolved-tilt";
        }
        const double limit = std::max(3., 1. + .01 * arc_m);
        if (degraded && std::abs(gravity_error_m) > limit) {
            // A separately verified revisit may explain a moderate conflict.
            // Never use an arbitrary absolute endpoint height as evidence.
            const double corrected = std::abs(gravity_error_m + verified_vertical_change_m);
            if (std::abs(gravity_error_m) > 2. * limit || chord_error_m > .01 * arc_m ||
                corrected > limit || corrected > .67 * std::abs(gravity_error_m))
                return "gravity-disagreement";
        }
        return nullptr;
    }
};

// Compare the actual export (including projected intermediate scans) with
// level odometry at exactly the same timestamps. No constant-floor prior.
// This is a consistency test. Common-mode drift cannot be detected here.
struct LevelAudit {
    struct Sample { double time, delta; };
    std::vector<Sample> samples;
    double arc = 0., p95 = 0., drift = 0., peak = 0.;
    const char* Reject() {
        if (samples.size() < 12) return "level-coverage";
        const auto first = samples.front(), last = samples.back();
        const double duration = last.time - first.time;
        drift = last.delta - first.delta;
        if (!(duration > 0.) || !std::isfinite(duration) || !std::isfinite(drift) ||
            !std::isfinite(arc) || arc < 0. || arc > 5. + 10. * duration) return "level-invalid";
        std::vector<double> errors;
        errors.reserve(samples.size());
        double previous = first.time;
        for (const auto& s : samples) {
            const double e = std::abs(s.delta - first.delta - drift * ((s.time - first.time) / duration));
            if (!std::isfinite(e)) return "level-invalid";
            if (!errors.empty() && (s.time <= previous || s.time - previous > duration / 8.))
                return "level-coverage";
            previous = s.time;
            peak = std::max(peak, std::abs(s.delta - first.delta));
            errors.push_back(e);
        }
        const auto nth = errors.begin() + (errors.size() - 1 - errors.size() / 20);
        std::nth_element(errors.begin(), nth, errors.end());
        p95 = *nth;
        if (p95 > std::max(2., .005 * arc)) return "interior-height";
        if (std::abs(drift) > std::max(3., .0075 * arc)) return "paired-height-drift";
        return nullptr;
    }
};

// The level stream rotates each *increment* into its current gravity
// basis. Project the corresponding exported displacement onto that same
// direction expressed in map coordinates. Never rotate absolute positions.
struct LevelTravel {
    LevelAudit audit;
    double residual = 0., last_height = 0.;
    unsigned segment = 0, transfers = 0;
    bool Add(double time, double height, unsigned epoch, double distance, double step, double up_norm2) {
        if (!std::isfinite(time) || !std::isfinite(height) || !std::isfinite(distance) ||
            !std::isfinite(step) || !std::isfinite(up_norm2) || std::abs(up_norm2 - 1.) > 1.e-5 ||
            distance < 0. || std::abs(step) > distance + 1.e-5) return false;
        if (!audit.samples.empty()) {
            if (epoch < segment || time <= audit.samples.back().time) return false;
            if (epoch != segment) ++transfers;
            else {
                residual += step - (height - last_height);
                audit.arc += distance;
            }
        }
        segment = epoch;
        last_height = height;
        audit.samples.push_back({time, residual});
        return true;
    }
};

}  // namespace lightning::deploy
