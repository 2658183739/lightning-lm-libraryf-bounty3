#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

namespace lightning::place165 {

using V = Eigen::Vector3f;
using R = Eigen::Matrix3f;
using Points = std::vector<V>;
constexpr float bin = 6.28318530718f / 64.f;

// Scan-centred polar slices. Collapse repeated returns (including dense
// floors) to one bit per range/height/angle cell. No world position, yaw
// hint, route information or map from another run is used in retrieval.
struct Slices {
    std::array<uint32_t, 64> bits{};
    int size = 0;
    void Add(const V &p) {
        const float radius = p.head<2>().norm();
        if (!(radius > 1.5f && radius < 21.f && p.z() > -3.f && p.z() < 6.f)) return;
        const int ring = std::min(7, int((radius - 1.5f) * .5f));
        const int band = int(p.z() > -.35f) + int(p.z() > .65f) + int(p.z() > 2.f);
        const int sector = int(std::floor(std::atan2(p.y(), p.x()) / bin)) & 63;
        const uint32_t mask = uint32_t(1) << (4 * ring + band);
        size += !(bits[sector] & mask);
        bits[sector] |= mask;
    }
    float Overlap(const Slices &target, int shift) const {
        if (std::min(size, target.size) < 40) return 0;
        int hits = 0;
        for (int i = 0; i < 64; ++i)
            hits += __builtin_popcount(bits[i] & target.bits[(i + shift) & 63]);
        return 2.f * hits / (size + target.size);
    }
};

struct Peak {
    int id = -1;
    float yaw = 0, rank = 0;
    V offset = V::Zero();
    float support = 0;
    V tilt = V::Zero();
    R Rotation() const {
        return (Eigen::AngleAxisf(tilt.x(), V::UnitX()) * Eigen::AngleAxisf(tilt.y(), V::UnitY()) *
                Eigen::AngleAxisf(yaw, V::UnitZ())).toRotationMatrix();
    }
};

// A small, transient likelihood field. All coordinates are relative to
// the retrieval centre. The border is wider than the splat, so no writes
// can wrap across rows. Bounds also reject NaNs before integer conversion.
class Field {
    static constexpr int nx = 192, ny = 192, nz = 64;
    static constexpr float scale = 5.f;
    std::vector<uint8_t> grid_;
    static int Index(const V &p) {
        if (!(std::abs(p.x()) < 18.5f && std::abs(p.y()) < 18.5f && std::abs(p.z()) < 5.7f)) return -1;
        return (int(nz / 2 + scale*p.z())*ny + int(ny / 2 + scale*p.y()))*nx + int(nx / 2 + scale*p.x());
    }
  public:
    Field() : grid_(nx*ny*nz) {}
    void Build(const Points &scan) {
        std::fill(grid_.begin(), grid_.end(), 0);
        for (const auto &p : scan) {
            const auto i = Index(p);
            if (i < 0) continue;
            for (int z = -2; z <= 2; ++z)
                for (int y = -2; y <= 2; ++y)
                    for (int x = -2; x <= 2; ++x) {
                        const int d = x*x + y*y + z*z;
                        if (d > 5) continue;
                        auto &v = grid_[i + (z*ny + y)*nx + x];
                        v = std::max(v, uint8_t(12 - d*2 - (d != 0 ? 2 : 0)));
                    }
        }
    }
    float Score(const Points &rays, const Peak &peak) const {
        if (rays.empty()) return 0.f;
        const R rot = peak.Rotation();
        int sum = 0;
        for (const V &p : rays) {
            int i = Index(rot*p + peak.offset);
            if (i >= 0) sum += grid_[i];
        }
        return float(sum) / (12.f * rays.size());
    }
    // Angular overlap can collapse when the scanner moves past the edge
    // of a corner. For one weak view jointly search yaw and translation.
    // Pre-rotate a sparse training split once per heading.
    Peak Sweep(const Points &rays, int id) const {
        Peak best;
        int score = 0;
        for (int j=0; j<64; ++j) {
            const R rot = Eigen::AngleAxisf(j*bin, V::UnitZ()).toRotationMatrix();
            std::array<V,192> rotated;
            const int n = std::min<int>(rotated.size(), rays.size());
            for (int k=0; k<n; ++k) rotated[k] = rot * rays[k*rays.size()/n];
            for (int x=-6; x<=6; ++x)
                for (int y=-6; y<=6; ++y) {
                    const V off = .4f*V(x,y,0);
                    int sum = 0;
                    for (int k=0; k<n; ++k) {
                        const int i = Index(rotated[k]+off);
                        if (i>=0) sum += grid_[i];
                    }
                    if (sum>score) {
                        score=sum;
                        best.id=id;
                        best.yaw=j*bin;
                        best.offset=off;
                    }
                }
        }
        return best;
    }
    void Align(const Points &rays, Peak &peak) const {
        float score = Score(rays, peak);
        auto try_pose = [&](Peak trial) {
            const float s = Score(rays, trial);
            if (s > score) { peak = trial; score = s; }
        };
        // Cross separate basins near a retrieved keyframe before climbing
        // a local peak. Never centre this grid on the lost pose.
        if (score < .35f && peak.offset.isZero()) {
            const auto origin = peak;
            for (int x=-4; x<=4; ++x)
                for (int y=-4; y<=4; ++y) {
                    auto trial = origin;
                    trial.offset = .5f * V(x,y,0);
                    try_pose(trial);
                }
        }
        for (float step : {.4f, .2f, .1f, .05f}) {
            for (int k = 0; k < 2; ++k) {
                float before = score;
                auto origin = peak;
                for (int j : {-1, 1}) {
                    auto alt = origin;
                    alt.yaw += .125f * step * j;
                    try_pose(alt);
                    for (int axis : {0,1}) {
                        alt = origin;
                        alt.tilt[axis] += .10f * step * j;
                        if (std::abs(alt.tilt[axis]) <= .12f) try_pose(alt);
                    }
                }
                origin = peak;
                for (int x = -1; x <= 1; ++x)
                    for (int y = -1; y <= 1; ++y)
                        for (int z = -1; z <= 1; ++z) {
                            if (!(x || y || z)) continue;
                            auto alt = origin;
                            alt.offset += step * V(x,y,z);
                            try_pose(alt);
                        }
                if (score == before) break;
            }
        }
    }
};

inline void Split(const Points &query, Points &train, Points &check) {
    const size_t n = std::min<size_t>(query.size(), 640);
    for (size_t i=0; i<n; ++i) {
        const auto &p = query[i*query.size()/n];
        if (p.squaredNorm() > 4.f && p.squaredNorm() < 324.f)
            (i%2 ? check : train).push_back(p);
    }
}

// Fetch supplies levelled, body-centred samples. Only a bounded number of
// existing clouds are touched. Keep alternate headings of the same view
// so a rotationally symmetric corridor can veto its own best match.
template<class Fetch>
std::vector<Peak> Search(const Points &query, int count, Fetch fetch, const Peak *recent=nullptr) {
    if (query.size() < 240 || count < 1) return {};
    Points train, check, cloud;
    Slices q;
    Split(query,train,check);
    for (const auto &p : train) q.Add(p);
    if (q.size < 40 || std::min(train.size(), check.size()) < 64) return {};
    std::vector<Peak> peaks;
    Peak newest;
    const int skip = std::max(1, (count+111)/112);
    std::array<int,124> seen;
    size_t used = 0;
    auto visit = [&](int id) {
        if (id < 0 || id >= count || used >= seen.size() ||
            std::find(seen.begin(),seen.begin()+used,id) != seen.begin()+used) return;
        seen[used++] = id;
        cloud.clear();
        fetch(id, 1024, cloud);
        Slices target;
        for (const auto &p : cloud) target.Add(p);
        if (target.size < 40) return;
        std::array<float, 64> cost{};
        for (int j=0; j<64; ++j) cost[j] = q.Overlap(target, j);
        const int top = int(std::max_element(cost.begin(),cost.end())-cost.begin());
        if (cost[top] < .16f) return;
        peaks.push_back({id, top * bin, cost[top]});
        if (id == count-1) newest = peaks.back();
        for (int j=-3; j<=3; ++j) cost[(top+j)&63] = 0;
        const int alt = int(std::max_element(cost.begin(),cost.end())-cost.begin());
        if (cost[alt] > .75f * peaks.back().rank) peaks.push_back({id, alt * bin, cost[alt]});
    };
    for (int id = count-1; id >= 0; id -= id >= count-12 ? 1 : skip) visit(id);
    auto by_rank = [](const Peak &a, const Peak &b){return a.rank > b.rank;};
    std::stable_sort(peaks.begin(), peaks.end(), by_rank);
    // Fill the unused part of the descriptor budget around good coarse
    // matches. A stride jump must not leave every other view unreachable.
    if (!recent && skip > 1 && used < seen.size() && !peaks.empty()) {
        const auto coarse = peaks;
        for (int step=1; step<=std::min(3,skip/2) && used<seen.size(); ++step) {
            for (const auto &p : coarse) {
                if (used==seen.size()) break;
                visit(p.id-step);
                visit(p.id+step);
            }
        }
        std::stable_sort(peaks.begin(), peaks.end(), by_rank);
    }
    if (peaks.size() > 7) peaks.resize(7);
    if (newest.id >= 0 && std::none_of(peaks.begin(), peaks.end(),
        [&](const Peak &p){return p.id == newest.id;})) peaks.back() = newest;
    if (recent) peaks.push_back(*recent);
    if (peaks.empty()) return peaks;
    Field field;
    for (auto &peak : peaks) {
        cloud.clear();
        fetch(peak.id, 6144, cloud);
        field.Build(cloud);
        field.Align(train, peak);
        peak.support = field.Score(check, peak);
    }
    std::stable_sort(peaks.begin(), peaks.end(), [](const Peak &a, const Peak &b){return a.support > b.support;});
    return peaks;
}

// At most one proposal per weak, unseeded search. Neighbours fill holes in
// the training field only. Their points must not vote for this proposal on
// the withheld rays. Keep the original peak as a possible rival.
template<class Fetch, class Centre>
void RefineNeighbourhood(const Points &query, int archived, Fetch fetch, Centre centre,
                         std::vector<Peak> &peaks) {
    if (peaks.empty() || peaks.front().support >= .40f) return;
    auto probe = *std::max_element(peaks.begin(), peaks.end(),
        [](const Peak &a, const Peak &b) { return a.rank < b.rank; });
    if (probe.id < 0 || probe.id + 1 >= archived) return;
    const V base = centre(probe.id);
    Points target;
    fetch(probe.id, 6144, target);
    if (target.empty()) return;
    auto cloud = target;
    for (int id : {probe.id - 1, probe.id + 1}) {
        if (id < 0) continue;
        const V shift = centre(id) - base;
        if (!shift.allFinite() || shift.squaredNorm() > 36.f) continue;
        Points adjacent;
        fetch(id, 4096, adjacent);
        for (const V &p : adjacent) cloud.push_back(p + shift);
    }
    if (cloud.size() == target.size()) return;
    Points train, verify, coarse;
    Split(query, train, verify);
    if (std::min(train.size(), verify.size()) < 64) return;
    for (size_t i = 0; i < train.size(); i += 2) coarse.push_back(train[i]);
    Field field;
    field.Build(cloud);
    float best = field.Score(coarse, probe);
    auto trial = probe;
    trial.tilt.setZero();
    const float yaw = probe.yaw;
    for (int r = -4; r <= 4; ++r) {
        trial.yaw = yaw + .05f * r;
        for (int i = -5; i <= 5; ++i) for (int j = -5; j <= 5; ++j) {
            trial.offset = .4f * V(i, j, 0);
            const float score = field.Score(coarse, trial);
            if (score > best) { best = score; probe = trial; }
        }
    }
    field.Align(train, probe);
    field.Build(target);
    probe.support = field.Score(verify, probe);
    if (probe.support < .20f) return;
    peaks.insert(std::upper_bound(peaks.begin(), peaks.end(), probe,
        [](const Peak &a, const Peak &b) { return a.support > b.support; }), probe);
}

// A single sweep can see too little of an old place, particularly after
// a turn. Build a small temporary target around at most three distinct
// archived centres. Do not look up or score by the current world position.
// A multi-frame proposal must still match a real, individual keyframe.
template<class Fetch, class Centre>
void SearchSubmaps(const Points &query, int archived, Fetch fetch, Centre centre,
                   std::vector<Peak> &peaks) {
    if (archived < 4 || peaks.empty() || peaks.front().support >= .30f) return;
    Points train, check;
    Split(query, train, check);
    if (std::min(train.size(), check.size()) < 64) return;
    std::vector<int> anchors;
    auto add = [&](int id) {
        if (id < 0 || id >= archived || anchors.size() == 3) return;
        const V base = centre(id);
        if (!base.allFinite()) return;
        for (int x : anchors) if ((centre(x)-base).squaredNorm() < 9.f) return;
        anchors.push_back(id);
    };
    // Include the oldest retained view so decimation cannot remove a
    // loop across the history boundary. Other centres follow retrieval.
    add(0);
    for (const auto &p : peaks) add(p.id);
    Field field;
    for (const int id : anchors) {
        const V base = centre(id);
        Points target;
        std::vector<std::pair<int,Points>> members;
        for (int delta : {0,-1,1,-2,2,-3,3}) {
            const int j=id+delta;
            if (j<0 || j>=archived) continue;
            const V shift = centre(j)-base;
            if (!shift.allFinite() || shift.squaredNorm()>16.f) continue;
            Points cloud;
            fetch(j,4096,cloud);
            if (cloud.size()<240) continue;
            for (const auto &x : cloud) target.push_back(x+shift);
            members.emplace_back(j,std::move(cloud));
        }
        if (members.size()<2) continue;
        field.Build(target);
        Peak proposal=field.Sweep(train,id);
        if (proposal.id < 0) continue;
        field.Align(train,proposal);
        if (field.Score(train,proposal)<.28f) continue;
        float best=0.f;
        Peak chosen;
        for (auto &item : members) {
            field.Build(item.second);
            Peak trial=proposal;
            trial.id=item.first;
            trial.offset+=base-centre(trial.id);
            const float score=field.Score(train,trial);
            if (score>best) { best=score; chosen=trial; }
        }
        if (best<.18f) continue;
        Points cloud;
        fetch(chosen.id,6144,cloud);
        field.Build(cloud);
        chosen.support=field.Score(check,chosen);
        if (chosen.support < .20f) continue;
        peaks.insert(std::upper_bound(peaks.begin(),peaks.end(),chosen,
            [](const Peak &a,const Peak &b){return a.support>b.support;}),chosen);
    }
}

}  // namespace lightning::place165
