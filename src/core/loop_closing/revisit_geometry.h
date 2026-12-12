#ifndef LIGHTNING_REVISIT_GEOMETRY_H
#define LIGHTNING_REVISIT_GEOMETRY_H

#include <algorithm>
#include <cmath>
#include <vector>

#include <Eigen/Eigenvalues>
#include <pcl/kdtree/kdtree_flann.h>

#include "common/eigen_types.h"
#include "common/point_def.h"

namespace lightning::revisit {

// Inputs are spatially voxelized, expressed in the two anchor IMU frames.
class Surfaces {
   public:
    explicit Surfaces(const CloudPtr& cloud) : cloud_(cloud), normals_(cloud->size(), Vec3d::Zero()) {
        if (cloud_->empty()) return;
        tree_.setInputCloud(cloud_);
        std::vector<int> indices(8);
        std::vector<float> distances(8);
        for (size_t i = 0; i < cloud_->size(); ++i) {
            if (tree_.nearestKSearch((*cloud_)[i], 8, indices, distances) != 8 || distances.back() > 1.0f) continue;
            Eigen::Matrix<double, 3, 8> neighbors;
            for (int j = 0; j < 8; ++j) neighbors.col(j) = Position((*cloud_)[indices[j]]);
            neighbors.colwise() -= neighbors.rowwise().mean().eval();
            Eigen::SelfAdjointEigenSolver<Mat3d> shape(neighbors * neighbors.transpose());
            if (shape.info() != Eigen::Success || shape.eigenvalues()[1] < 0.018 ||
                shape.eigenvalues()[0] > 0.18 * shape.eigenvalues()[1]) continue;
            normals_[i] = shape.eigenvectors().col(0);
        }
    }

    size_t Size() const { return cloud_->size(); }
    const PointType& Point(size_t i) const { return (*cloud_)[i]; }
    const Vec3d& Normal(size_t i) const { return normals_[i]; }

    int ClosestPlane(const Vec3d& query, const Vec3d& normal, const PointType& template_point,
                     std::vector<int>& indices, std::vector<float>& distances) const {
        if (cloud_->empty()) return -1;
        auto point = template_point;
        point.x = query.x();
        point.y = query.y();
        point.z = query.z();
        const int found = tree_.nearestKSearch(point, 3, indices, distances);
        for (int i = 0; i < found && distances[i] < 0.49f; ++i) {
            if (std::abs(normal.dot(normals_[indices[i]])) >= 0.80) return indices[i];
        }
        return -1;
    }

    static Vec3d Position(const PointType& point) { return point.getVector3fMap().cast<double>(); }

   private:
    CloudPtr cloud_;
    std::vector<Vec3d, Eigen::aligned_allocator<Vec3d>> normals_;
    pcl::KdTreeFLANN<PointType> tree_;
};

struct Residuals {
    Mat6d hessian = Mat6d::Zero();
    Vec6d gradient = Vec6d::Zero();
    double cost = 0.0;
    size_t queries = 0;
    size_t inliers = 0;

    bool Supported() const { return inliers >= 40 && inliers >= 0.10 * queries; }
    double MeanCost() const { return cost / std::max<size_t>(queries, 1); }
};

// The perturbation is expressed in the history frame, about the query origin.
// Reverse correspondences use the moving normal's derivative as well.
inline Residuals Measure(const Surfaces& history, const Surfaces& query, const SE3& pose, bool reverse) {
    const Surfaces& moving = reverse ? history : query;
    const Surfaces& matching = reverse ? query : history;
    const SE3 transform = reverse ? pose.inverse() : pose;
    std::vector<int> indices(3);
    std::vector<float> distances(3);
    Residuals stats;
    const size_t stride = std::max<size_t>(1, (moving.Size() + 1799) / 1800);
    const double huber = 0.08;
    const double cap = 0.32;
    for (size_t i = 0; i < moving.Size(); i += stride) {
        const Vec3d& normal = moving.Normal(i);
        if (normal.squaredNorm() < 0.5) continue;
        ++stats.queries;
        const Vec3d transformed = transform * Surfaces::Position(moving.Point(i));
        const int match = matching.ClosestPlane(transformed, transform.so3() * normal, moving.Point(i), indices, distances);
        if (match < 0) {
            stats.cost += huber * (cap - 0.5 * huber);
            continue;
        }

        const Vec3d matched = Surfaces::Position(matching.Point(match));
        const Vec3d plane_normal = reverse ? pose.so3() * matching.Normal(match) : matching.Normal(match);
        const Vec3d lever = (reverse ? Surfaces::Position(moving.Point(i)) : transformed) - pose.translation();
        const double residual = matching.Normal(match).dot(transformed - matched);
        const double abs_residual = std::abs(residual);
        const double clipped = std::min(cap, abs_residual);
        stats.cost += clipped <= huber ? 0.5 * clipped * clipped : huber * (clipped - 0.5 * huber);
        if (abs_residual >= cap) continue;
        ++stats.inliers;
        Vec6d jacobian;
        jacobian << plane_normal, lever.cross(plane_normal);
        if (reverse) jacobian = -jacobian;
        const double weight = huber / std::max(huber, abs_residual);
        stats.hessian.noalias() += weight * jacobian * jacobian.transpose();
        stats.gradient.noalias() += (weight * residual) * jacobian;
    }
    return stats;
}

inline bool PreservesSupport(const Residuals& before, const Residuals& after) {
    return after.Supported() && after.inliers >= 0.95 * before.inliers &&
           after.MeanCost() <= 1.015 * before.MeanCost() + 1e-5;
}

inline bool Refine(const Surfaces& history, const Surfaces& query, const Surfaces* held_history,
                   const Surfaces* held_query, const Mat6d& nominal_info, SE3& measurement,
                   Mat6d* information, const Vec3d* vertical = nullptr) {
    const bool symmetric = held_history && held_query;
    const SE3 seed = measurement;
    SE3 pose = seed;
    const auto initial_forward = Measure(history, query, seed, false);
    const auto initial_reverse = symmetric ? Measure(history, query, seed, true) : Residuals{};
    if (!initial_forward.Supported() || (symmetric && !initial_reverse.Supported())) return false;

    // Scale rotational increments by a characteristic lever arm before testing observability.
    Mat6d scale = Mat6d::Identity();
    scale.bottomRightCorner<3, 3>() *= 1.0 / 8.0;
    Mat6d normalized_hessian = Mat6d::Zero();
    for (int i = 0; i < 7; ++i) {
        const auto forward = i == 0 ? initial_forward : Measure(history, query, pose, false);
        const auto reverse = !symmetric ? Residuals{} : (i == 0 ? initial_reverse : Measure(history, query, pose, true));
        if (!forward.Supported() || (symmetric && !reverse.Supported())) return false;
        const double weight_forward = 1.0 / forward.queries;
        const double weight_reverse = symmetric ? 1.0 / reverse.queries : 0.0;
        normalized_hessian = scale * (weight_forward * forward.hessian + weight_reverse * reverse.hessian) * scale;
        const Vec6d gradient = scale * (weight_forward * forward.gradient + weight_reverse * reverse.gradient);
        Vec6d step = Vec6d::Zero();
        if (vertical) {
            const double curvature = vertical->dot(normalized_hessian.topLeftCorner<3, 3>() * *vertical);
            if (curvature < 0.02) return false;
            step.head<3>() = (-vertical->dot(gradient.head<3>()) / (curvature + 0.02)) * *vertical;
        } else {
            Eigen::SelfAdjointEigenSolver<Mat6d> observability(normalized_hessian);
            if (observability.info() != Eigen::Success || observability.eigenvalues().maxCoeff() < 1e-6) return false;

            // Leave weak modes near the coarse solution, which has a larger capture basin.
            const double damping = 0.03 * observability.eigenvalues().maxCoeff();
            const Vec6d inverse = (observability.eigenvalues().array().max(0.0) + damping).inverse();
            step = -scale * observability.eigenvectors() * inverse.asDiagonal() *
                   observability.eigenvectors().transpose() * gradient;
        }
        const double step_scale = std::max({1.0, step.head<3>().norm() / 0.14, step.tail<3>().norm() / 0.018});
        step /= step_scale;
        pose = SE3(SO3::exp(step.tail<3>()) * pose.so3(), pose.translation() + step.head<3>());
        if ((pose.translation() - seed.translation()).norm() > 0.45 ||
            (seed.so3().inverse() * pose.so3()).log().norm() > 0.055) return false;
        if (step.norm() < 0.001) break;
    }

    if (!PreservesSupport(initial_forward, Measure(history, query, pose, false))) return false;
    if (symmetric) {
        if (!PreservesSupport(initial_reverse, Measure(history, query, pose, true))) return false;
        const auto held_forward = Measure(*held_history, *held_query, seed, false);
        const auto held_reverse = Measure(*held_history, *held_query, seed, true);
        const auto refined_forward = Measure(*held_history, *held_query, pose, false);
        const auto refined_reverse = Measure(*held_history, *held_query, pose, true);
        if (!held_forward.Supported() || !held_reverse.Supported() ||
            !PreservesSupport(held_forward, refined_forward) || !PreservesSupport(held_reverse, refined_reverse) ||
            (refined_forward.MeanCost() + refined_reverse.MeanCost()) >
                0.99 * (held_forward.MeanCost() + held_reverse.MeanCost())) return false;
    }

    if (!information) {
        measurement = pose;
        return true;
    }

    // EdgeSE3 measures error in the query anchor frame. Transport the geometric
    // information to that frame before applying the normal pose-graph units.
    Mat6d rotation = Mat6d::Zero();
    rotation.topLeftCorner<3, 3>() = pose.rotationMatrix();
    rotation.bottomRightCorner<3, 3>() = pose.rotationMatrix();
    Eigen::SelfAdjointEigenSolver<Mat6d> spectrum(rotation.transpose() * normalized_hessian * rotation);
    if (spectrum.info() != Eigen::Success || spectrum.eigenvalues().maxCoeff() <= 0.0) return false;
    const Vec6d confidence = (spectrum.eigenvalues().array() / (0.22 * spectrum.eigenvalues().maxCoeff())).max(0.05).min(2.0);
    const Vec6d units = nominal_info.diagonal().cwiseSqrt();
    *information = units.asDiagonal() * spectrum.eigenvectors() * confidence.asDiagonal() *
                   spectrum.eigenvectors().transpose() * units.asDiagonal();
    measurement = pose;
    return true;
}

}  // namespace lightning::revisit

#endif  // LIGHTNING_REVISIT_GEOMETRY_H
