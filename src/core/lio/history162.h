#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
#include "common/eigen_types.h"

namespace lightning {

// A nearly one-way path cannot separate a small reference tilt from grade.
// Make a single causal decision per uninterrupted interval using earlier
// positions only. Ignore sub-metre jitter. Never turn the aid on mid-run
// merely because a long corridor eventually ends.
struct TiltEvidence {
    bool started = false, evaluated = false, allow = false;
    Vec3d first = Vec3d::Zero(), last = Vec3d::Zero();
    double distance = 0.;
    void Observe(const Vec3d &p, bool mature) {
        if (evaluated) return;
        if (!p.allFinite()) { evaluated = true; return; }
        if (!started) { first = last = p; started = true; }
        const double step = (p-last).head<2>().norm();
        if (step >= 1.) { last = p; distance += step; }
        if (!mature) return;
        evaluated = true;
        allow = distance >= 30. && (last-first).head<2>().norm() <= .75 * distance;
    }
};

// A rejected scan can be recovered. A non-finite state or a grossly
// implausible uncommanded jump invalidates the whole mapping segment.
// Do not publish it even if subsequent scans match its own rolling map.
struct ExportHealth {
    bool valid = true;
    void Check(const Vec3d &p, const Vec3d &last, double dt, bool relocalized) {
        if (!p.allFinite() || !last.allFinite() || !std::isfinite(dt) ||
            (!relocalized && dt > 0. && (p-last).norm() > 1. + 10.*dt))
            valid = false;
    }
    bool CanSave(bool pending) const { return valid && !pending; }
};

// Recover only against keyframes older than the interrupt. Seed translation
// and heading in a bounded gravity-aligned window. Height, roll and pitch
// are retained from propagation and checked by the full 3D witness.
struct HistoryMatch {
    static constexpr int side = 184, depth = 24, range = 14;
    static constexpr float cell = .22f;
    static constexpr int plane = side * side;
    std::vector<uint8_t> grid;
    explicit HistoryMatch() : grid(plane * depth, 0) {}
    static int Index(const Vec3f &v, int margin) {
        if (!v.allFinite() || v.cwiseAbs().maxCoeff() >= 20.f) return -1;
        const int x = int(v.x() / cell + side / 2);
        const int y = int(v.y() / cell + side / 2);
        const int z = int(v.z() / .40f + 6);
        if (x < margin || y < margin || z < 1 || x >= side-margin ||
            y >= side-margin || z >= depth-1) return -1;
        return x + side*y + plane*z;
    }
    void Add(const Vec3f &v) {
        const int i = Index(v, 2);
        if (i < 0) return;
        for (int z=-1; z<=1; ++z)
            for (int y=-2; y<=2; ++y)
                for (int x=-2; x<=2; ++x) {
                    uint8_t &p = grid[i + plane*z + y*side + x];
                    p = std::max<int>(p, std::max(0, 10 - 2*(x*x+y*y) - 5*z*z));
                }
    }
    // Search and refinement use even rays exclusively. Compare scores on
    // both halves again in a separate point-based 3D map before voting.
    template<class Score>
    SE3 Search(const std::vector<Vec3f> &rays, const SE3 &pose, double radius, Score score, int yaw_bins = 1) const {
        constexpr int width=range*2+1;
        const Mat3f R = pose.so3().matrix().cast<float>();
        std::vector<Vec3f> basis;
        for (size_t i=0; i<rays.size(); i+=2) {
            Vec3f v = R * rays[i];
            if (v.z() > -.35f && v.squaredNorm() < 15.f*15.f) basis.push_back(v);
        }
        if (basis.size() < 45) return pose;
        int best=0, bx=0, by=0, az=0;
        const int maxbin=std::min(range, int(std::ceil(radius/cell)));
        for (int h=-yaw_bins; h<=yaw_bins; ++h) {
            const Mat3f yaw = Eigen::AngleAxisf(.045f*h,Vec3f::UnitZ()).toRotationMatrix();
            int table[width*width]{};
            for (const Vec3f &v : basis) {
                const int j = Index(yaw * v, range);
                if (j < 0) continue;
                for (int y=-maxbin; y<=maxbin; ++y) {
                    int *row=table+(y+range)*width+range;
                    const uint8_t *p=grid.data()+j+side*y;
                    for (int x=-maxbin; x<=maxbin; ++x) row[x]+=p[x];
                }
            }
            for (int y=-maxbin; y<=maxbin; ++y)
                for (int x=-maxbin; x<=maxbin; ++x) {
                    if (cell*cell*(x*x+y*y)>radius*radius) continue;
                    int cost=table[(y+range)*width+range+x];
                    if (cost>best) { best=cost; bx=x; by=y; az=h; }
                }
        }
        if (best < int(basis.size())) return pose;
        SE3 fit(SO3::exp(Vec3d(0.,0.,.045*az))*pose.so3(),
                pose.translation() + Vec3d(bx*cell, by*cell, 0.));
        double merit = score(fit,0);
        for (double step : {.16,.08,.04}) {
            const SE3 pivot=fit;
            for (int h=-1; h<=1; ++h)
                for (int y=-1; y<=1; ++y)
                    for (int x=-1; x<=1; ++x) {
                        if (!x && !y && !h) continue;
                        SE3 candidate(SO3::exp(Vec3d(0.,0.,step*.15*h))*pivot.so3(),
                                      pivot.translation()+Vec3d(x*step,y*step,0.));
                        const double merit2=score(candidate,0);
                        if (merit2>merit) { fit=candidate; merit=merit2; }
                    }
        }
        return fit;
    }
};

// The two-frame hysteresis is deliberate. An unresolved match must not be
// promoted to an anchor merely because a timeout expired.
struct MapWitness {
    double imu_gap = -1., since = -1., search_after = -1., last_safe = -1.;
    int wins = 0, good = 0, weak = 0;
    bool probation = false;
    // A nearly empty match can recover high local support at the wrong place.
    // Only two fresh matches against pre-loss geometry may reopen writes.
    bool requires_history = false;
    int candidate = -1, anchor = -1;
    double release_after = -1., last_check = -1.;
    double candidate_time = -1., candidate_score = 0.;

    // Similar places, stale observations and replayed timestamps cannot vote.
    // Require two supported scans, one with a particularly clear winner.
    bool ConfirmView(int view, double stamp, double fit, double rival, double max_dt = .25) {
        if (!Active() || probation || view < 0 || !(fit > .42 && fit-rival > .10)) {
            candidate = -1;
            return false;
        }
        const double dt = stamp-candidate_time;
        if (candidate == view && dt > 0. && dt <= max_dt && std::max(fit, candidate_score) > .50) {
            anchor = view;
            candidate = -1;
            Quarantine(stamp);
            return true;
        }
        candidate = view;
        candidate_time = stamp;
        candidate_score = fit;
        return false;
    }
    SE3 correction;

    // A displaced solution must survive two later scans against the frozen
    // history. Neither the proposal nor unverified local updates can vote.
    void Quarantine(double stamp) {
        if (!Active()) since = stamp;
        probation = true;
        last_check = stamp;
        search_after = stamp + .8;
        good = wins = 0;
    }
    // A single local optimum in repetitive geometry is not enough. A hypothesis
    // must win separately on the seed and held-out points, then twice more
    // on new scans, with one unchanged world-frame correction.
    bool Vote(const SE3 &pose, const SE3 &other, bool enough, double floor, double gain) {
        const double distance = (other.translation() - pose.translation()).norm();
        const double angle = (other.so3() * pose.so3().inverse()).log().norm();
        const bool accept = enough && distance > .40 && distance <= 2.6 && angle <= .04 &&
                            floor > .28 && gain > (wins == 0 ? .085 : .04);
        if (accept && !wins) correction = other * pose.inverse();
        wins = accept ? wins + 1 : 0;
        if (wins < 3) return false;
        wins = good = 0;
        return true;
    }
    bool Active() const {return since >= 0.;}
    bool Begin(double stamp, double dt, double support, double prior, bool dislocated = false) {
        weak = support < .43 ? std::min(3,weak+1) : 0;
        if (!Active() && (dislocated || support < .30 || weak >= 2 ||
            (dt >= .6 && support < std::max(.76,prior-.14)))) {
            candidate=anchor=-1;
            requires_history=false;
            since=stamp;
            // Let the IMU refill after coasting. A transient strong local
            // match must not immediately dismiss a possible place change.
            release_after=dislocated ? stamp+.24 : stamp;
            last_check=-1.;
            good=wins=0;
            search_after=stamp;
        }
        if (Active() && support < .18) requires_history=true;
        if (Active() && dt >= .6 && stamp > since) {
            good=wins=0;
            search_after=stamp;
        }
        return Active();
    }
    bool Ready(double stamp, double support, bool permitted, bool independent = false) {
        if (!(stamp > last_check)) return false;
        last_check = stamp;
        const bool pending = candidate >= 0 && stamp-candidate_time <= .25;
        good = permitted && (!requires_history || independent) && !pending && stamp>=release_after && support >= .53 ? good+1 : 0;
        if (good < 2) return false;
        candidate=anchor=-1;
        probation=requires_history=false;
        since=-1.;
        last_safe=stamp;
        good=weak=wins=0;
        return true;
    }
};
}  // namespace lightning
