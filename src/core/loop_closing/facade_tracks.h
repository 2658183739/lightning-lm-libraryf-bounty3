#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <tuple>
#include <vector>
#include <Eigen/Eigenvalues>
#include "core/loop_closing/loop_closing.h"

namespace lightning::facade {

struct Observation {
    size_t id;
    double yaw, tilt, distance, uncertainty;
    Vec3d center;
};

inline double Quantile(std::vector<double>& x, double fraction) {
    std::sort(x.begin(), x.end());
    const double index = fraction * (x.size() - 1);
    const size_t j = static_cast<size_t>(index);
    return x[j] + (index - j) * (x[std::min(j + 1, x.size() - 1)] - x[j]);
}

// Work in sensor-centred, gravity-aligned coordinates. The two horizontal
// columns are permuted so the first one is the approximate plane normal.
inline void Detect(const std::vector<Vec3d>& points, size_t id, int axis, double heading,
                   const Mat3d& basis, const Vec3d& position, std::vector<Observation>& out) {
    constexpr double degree = M_PI / 180.;
    std::vector<std::tuple<int, int, double>> peaks;
    for (int angle = -6; angle <= 7; ++angle) {
        std::array<int, 800> votes{};
        for (const Vec3d& p : points) {
            const int bin = static_cast<int>(std::floor(4. * (p.x() + angle * degree * p.y()))) + 400;
            if (bin >= 0 && bin < 800) ++votes[bin];
        }
        for (int i = 1; i < 798; ++i) {
            const int n = votes[i] + votes[i + 1];
            if (n >= 72 && votes[i + 1] > votes[i - 1] && votes[i] >= votes[i + 2])
                peaks.emplace_back(n, angle, .25 * (i + 1 - 400));
        }
    }
    std::sort(peaks.rbegin(), peaks.rend());
    std::vector<double> used;
    for (const auto& peak : peaks) {
        if (used.size() >= 8) break;
        double d = std::get<2>(peak);
        if (std::any_of(used.begin(), used.end(), [d](double a) { return std::abs(a - d) < 1.15; })) continue;
        used.push_back(d);
        Vec3d n(1., std::get<1>(peak) * degree, 0.), c;
        std::vector<double> along, height;
        double sum = 0., square = 0.;
        bool ok = true;
        for (const double scale : {.45, .30, .24, .20, .16, .12, .10, .10}) {
            Vec3d first = Vec3d::Zero();
            Mat3d second = Mat3d::Zero();
            double weight = 0.;
            sum = square = 0.;
            along.clear();
            height.clear();
            for (const Vec3d& p : points) {
                const double e = n.dot(p) - d;
                if (std::abs(e) >= 3. * scale) continue;
                const double w = 1. / (1. + e * e / (scale * scale));
                weight += w;
                first += w * p;
                second.noalias() += (w * p) * p.transpose();
                along.push_back(p.y());
                height.push_back(p.z());
                sum += e;
                square += e * e;
            }
            if (along.size() < 60) { ok = false; break; }
            c = first / weight;
            Eigen::SelfAdjointEigenSolver<Mat3d> fit(second / weight - c * c.transpose());
            if (fit.info() != Eigen::Success || std::abs(fit.eigenvectors()(0, 0)) < .95 ||
                fit.eigenvalues()[1] < .15) { ok = false; break; }
            n = fit.eigenvectors().col(0) / fit.eigenvectors()(0, 0);
            d = c.dot(n);
        }
        const double count = along.size();
        if (!ok || count < 150 || std::abs(n.z()) > .15) continue;
        const double yaw = std::atan(n.y()) * (1 - 2 * axis);
        const double tilt = std::atan2(n.z(), std::hypot(1., n.y())) * (1 - 2 * axis);
        const double rms = std::sqrt(std::max(0., (square - sum * sum / count) / count));
        if (std::abs(yaw - heading) >= 5.5 * degree || rms >= .14) continue;
        const double width = Quantile(along, .95) - Quantile(along, .05);
        const double rise = Quantile(height, .95) - Quantile(height, .05);
        if (width < 7. || rise <= 3.) continue;
        if (axis) std::swap(c.x(), c.y());
        out.push_back({id, yaw, tilt, d / n.norm(), rms / std::sqrt(count), basis.transpose() * (position + c)});
    }
}

// Recover a continuous field of small corrections. Each measured direction
// has its own support. Leave translation along the plane and height free.
inline void Smooth(std::vector<Vec6d>& rhs, std::vector<Vec6d>& weights) {
    constexpr double lambda = 2., prior = .04;
    for (size_t axis = 0; axis < 6; ++axis) {
        rhs[0][axis] = 0.;
        for (size_t i = 1; i < rhs.size(); ++i) {
            double& diag = weights[i][axis];
            diag += prior + 2. * lambda;
            if (i > 1) {
                const double factor = lambda / weights[i - 1][axis];
                diag -= lambda * factor;
                rhs[i][axis] += factor * rhs[i - 1][axis];
            }
        }
        for (size_t i = rhs.size() - 1; i > 0; --i) {
            if (i + 1 < rhs.size()) rhs[i][axis] += lambda * rhs[i + 1][axis];
            rhs[i][axis] /= weights[i][axis];
        }
    }
}

template<class Frames, class Nodes>
bool Refine(const Frames& frames, const Nodes& nodes, double heading) {
    if (!std::isfinite(heading) || nodes.size() < 16 || frames.size() != nodes.size()) return false;
    const Mat3d basis = SO3::exp(Vec3d(0., 0., heading)).matrix();
    std::vector<Vec6d> rhs(nodes.size(), Vec6d::Zero()), weights(rhs);
    size_t tracks = 0, views = 0;
    for (int axis : {0, 1}) {
        std::vector<Observation> obs;
        for (size_t i = 0; i < nodes.size(); ++i) {
            const auto cloud = frames[i]->GetCloud();
            if (!cloud) continue;
            const auto state = frames[i]->GetState();
            const auto& pose = nodes[i]->Estimate();
            const SE3 ext(state.offset_R_lidar_, state.offset_t_lidar_);
            std::vector<Vec3d> xyz;
            xyz.reserve(cloud->size());
            for (const auto& point : *cloud) {
                Vec3d p = pose.so3() * (ext * Vec3d(point.x, point.y, point.z));
                if (axis) std::swap(p.x(), p.y());
                if (std::abs(p.x()) > 2. && std::abs(p.x()) < 65. && std::abs(p.y()) < 65. &&
                    p.z() > .3 && p.allFinite()) xyz.push_back(p);
            }
            Detect(xyz, i, axis, heading, basis, pose.translation(), obs);
        }
        std::stable_sort(obs.begin(), obs.end(), [](const auto& a, const auto& b) {
            return a.uncertainty < b.uncertainty;
        });
        std::vector<bool> assigned(obs.size());
        for (size_t i = 0; i < obs.size(); ++i) {
            if (assigned[i]) continue;
            std::vector<size_t> neighbors;
            std::map<size_t, size_t> best;
            for (size_t j = 0; j < obs.size(); ++j) {
                if (assigned[j]) continue;
                const Vec3d delta = obs[j].center - obs[i].center;
                if (std::abs(delta[axis]) < 1.25 && std::abs(delta[1-axis]) < 50.) {
                    neighbors.push_back(j);
                    best.emplace(obs[j].id, j);
                }
            }
            if (best.size() < 16) continue;
            Vec3d lo = nodes[best.begin()->first]->Estimate().translation(), hi = lo;
            std::vector<double> offsets, inclinations;
            const auto offset = [&](const Observation& o) {
                return o.distance + basis.col(axis).dot(nodes[o.id]->Estimate().translation());
            };
            for (const auto& [id, index] : best) {
                const Vec3d p = nodes[id]->Estimate().translation();
                lo = lo.cwiseMin(p);
                hi = hi.cwiseMax(p);
                offsets.push_back(offset(obs[index]));
                inclinations.push_back(std::abs(obs[index].tilt));
            }
            if ((hi - lo).norm() < 20.) continue;
            // A pitched roof or leaning wall cannot establish a vertical reference.
            if (Quantile(inclinations, .5) > 1.5 * M_PI / 180.) continue;
            const double center = Quantile(offsets, .5);
            for (const auto j : neighbors) assigned[j] = true;
            for (const auto& [id, index] : best) {
                const auto& o = obs[index];
                const double delta = center - offset(o);
                if (std::abs(delta) > 1.5) continue;
                const double bound = 5. * M_PI / 180.;
                rhs[id][2] += std::clamp(heading - o.yaw, -bound, bound);
                rhs[id][1-axis] += o.tilt;
                rhs[id][3+axis] += delta;
                for (int k : {2, 1-axis, 3+axis}) weights[id][k] += 1.;
                ++views;
            }
            ++tracks;
        }
    }
    if (!tracks) return false;
    Smooth(rhs, weights);
    for (size_t i = 1; i < nodes.size(); ++i) {
        const auto& pose = nodes[i]->Estimate();
        nodes[i]->SetEstimate(SE3(SO3::exp(rhs[i].head<3>()) * pose.so3(),
                                  pose.translation() + basis * rhs[i].tail<3>()));
    }
    LOG(INFO) << "facade tracks=" << tracks << " observations=" << views;
    return true;
}
}  // namespace lightning::facade
