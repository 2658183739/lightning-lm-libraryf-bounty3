#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <vector>

namespace lightning::trust166 {

using V = Eigen::Vector3f;
using M = Eigen::Matrix3f;
using Points = std::vector<V>;
struct Pose {
    V t;
    M r;
};
struct Fit {
    Pose pose;
    float train = 0, held = 0;
};

// A short-lived metric reference in the frame of the last tracked position.
// Only archived raw returns enter this grid. Neither the current scan nor
// iVox's acceptance decisions can add or move a surface in it.
class Surface {
    static constexpr int n = 80, h = 36;
    static constexpr float inv = 1.8f;
    struct Cell {
        V c = V::Zero(), normal = V::Zero();
        M scatter = M::Zero();
        int count = 0;
        unsigned sources = 0;
    };
    std::vector<int> grid_;
    std::vector<Cell> cells_;
    static int Index(const V &v, float offset) {
        if (!(std::abs(v.x()) < 21 && std::abs(v.y()) < 21 && std::abs(v.z()) < 9)) return -1;
        return (int(inv*v.z()+h/2-offset)*n + int(inv*v.y()+n/2-offset))*n + int(inv*v.x()+n/2-offset);
    }
    const Cell *Near(const V &v) const {
        int i = Index(v,.5f);
        if (i < 0) return nullptr;
        const Cell *best = nullptr;
        float closest = .31f;
        for (int j : {0,1,n,n+1,n*n,n*n+1,n*n+n,n*n+n+1}) {
            const int k = grid_[i+j];
            if (k < 0) continue;
            const Cell &a = cells_[k];
            const float d = (a.c-v).squaredNorm();
            if (d < closest) { best = &a; closest = d; }
        }
        return best;
    }
  public:
    Surface() : grid_(n*n*h,-1) { cells_.reserve(10000); }
    void Add(const V &v, unsigned view) {
        const int i = Index(v,0);
        if (i < 0 || view >= 32) return;
        if (grid_[i] < 0) {
            grid_[i] = int(cells_.size());
            cells_.emplace_back();
        }
        Cell &a = cells_[grid_[i]];
        const V e = v-a.c;
        a.c += e / float(++a.count);
        a.scatter.noalias() += e * (v-a.c).transpose();
        a.sources |= 1u<<view;
    }
    int Seal() {
        int planes = 0;
        for (auto &k : grid_) {
            if (k < 0) continue;
            Cell &a = cells_[k];
            if (a.count < 5) { k = -1; continue; }
            V axis = V::Zero();
            for (int j=0;j<3;++j) {
                const V v = a.scatter.col(j).cross(a.scatter.col((j+1)%3));
                if (v.squaredNorm() > axis.squaredNorm()) axis = v;
            }
            if (axis.norm() < .000025f*a.count*a.count) { k = -1; continue; }
            a.normal = axis.normalized();
            if (a.normal.dot(a.scatter*a.normal) > .0025f*a.count) { k = -1; continue; }
            ++planes;
        }
        return planes;
    }
    float Score(const Points &rays, const Pose &p, size_t split, bool shared_only=false) const {
        float sum=0;
        for (size_t i=split;i<rays.size();i+=2) {
            const V x = p.r*rays[i]+p.t;
            const Cell *a = Near(x);
            if (!a) continue;
            const V e = x-a->c;
            const float d = a->normal.dot(e);
            const float w = (a->sources & (a->sources-1)) ? 1.f : .5f;
            if (shared_only && w<1.f) continue;
            sum += w*std::max(0.f,1.f-6.f*std::abs(d)-1.6f*e.squaredNorm());
        }
        return sum / std::max<size_t>(1,(rays.size()+1-split)/2);
    }
    // Solve in metres and radians about the sensor. Damping preserves
    // unconstrained components in a corridor. Validation rays never enter H.
    Fit Refine(const Points &rays, Pose p) const {
        using Row = Eigen::Matrix<float,6,1>;
        using Hessian = Eigen::Matrix<float,6,6>;
        for (int iter=0;iter<9;++iter) {
            Hessian H = Hessian::Zero();
            Row b = Row::Zero();
            const float scale = iter < 3 ? .22f : .10f;
            for (size_t i=0;i<rays.size();i+=2) {
                const V arm = p.r*rays[i], x=arm+p.t;
                const Cell *a = Near(x);
                if (!a) continue;
                const V e = x-a->c;
                const float d = a->normal.dot(e);
                if (std::abs(d) > 2.f*scale) continue;
                const float w = 1.f / (1.f+d*d/(scale*scale)+3.f*e.squaredNorm());
                Row j;
                j << a->normal, arm.cross(a->normal);
                H.noalias() += (w*j)*j.transpose();
                b.noalias() -= (w*d)*j;
            }
            H.diagonal().array() += 1.5f;
            H.diagonal().tail<3>().array() += 15.f;
            const Row step = H.ldlt().solve(b);
            if (!step.allFinite() || step.head<3>().norm() > .5f) break;
            const float angle = step.tail<3>().norm();
            if (angle > .10f) break;
            if (angle > 1e-6f) p.r = Eigen::AngleAxisf(angle,step.tail<3>()/angle)*p.r;
            p.t += step.head<3>();
            if (angle < .0004f && step.head<3>().norm() < .003f) break;
        }
        return {p,Score(rays,p,0),Score(rays,p,1)};
    }
};
} // namespace lightning::trust166
