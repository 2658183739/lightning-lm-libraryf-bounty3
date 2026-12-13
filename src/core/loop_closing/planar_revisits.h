#pragma once
#include <Eigen/Core>
#include <Eigen/SparseCholesky>
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

// A long revisit can lie outside the capture range of the local surface graph.
// Find the horizontal transform from non-ground returns, but never update Z,
// roll or pitch here. Use the middle scans only to validate the solved graph.
namespace lightning::revisit_xy {
using V = Eigen::Vector3d;
using Points = std::vector<V>;
constexpr double degree = 0.017453292519943295;

struct Transform {
    double c, s;
    V d;
    Transform(double yaw, V shift) : c(std::cos(yaw)), s(std::sin(yaw)), d(shift) {}
    V operator()(const V& q) const {
        return V(c*q.x() - s*q.y(), s*q.x() + c*q.y(), q.z()) + d;
    }
};

struct Link {
    int a, b;
    V delta;  // desired relative correction at b's center, XY in m, yaw in rad
    double gain;
};

struct Occupancy {
    struct Cell { int x, y; };
    std::array<std::vector<Cell>, 3> layers;
    int size = 0;
    Occupancy(const Points& cloud, double yaw) {
        std::array<unsigned char, 120 * 120> seen{};
        const Transform turn(yaw, V::Zero());
        for (const auto& point : cloud) {
            const V q = turn(point);
            const int x = int(std::floor(q.x()*2.5)), y = int(std::floor(q.y()*2.5));
            const int band = int(q.z() > 1.) + int(q.z() > 2.7);
            if (std::abs(x) >= 60 || std::abs(y) >= 60) continue;
            auto& mask = seen[(x+60)*120+y+60];
            if (mask & (1 << band)) continue;
            mask |= 1 << band;
            layers[band].push_back({x, y});
            ++size;
        }
    }
};

// Linked cells avoid a tree allocation per point. Radius and cell width are equal.
class Grid {
    static constexpr int w = 84, h = 14;
    const Points& points;
    std::vector<int> head, next;
    static int bin(double x) { return int(std::floor(x/.6)); }
    static int index(const V& p) {
        return ((bin(p.x())+42)*w + bin(p.y())+42)*h + bin(p.z())+2;
    }
public:
    explicit Grid(const Points& p) : points(p), head(w*w*h, -1), next(p.size()) {
        for (int i=0; i<int(p.size()); ++i) {
            if (!p[i].allFinite() || std::abs(p[i].x())>=24. || std::abs(p[i].y())>=24. ||
                p[i].z()<=-.6 || p[i].z()>=6.) continue;
            const int k = index(p[i]);
            next[i] = head[k];
            head[k] = i;
        }
    }
    double nearest(const V& p, V& target) const {
        if (!p.allFinite() || std::abs(p.x()) >= 24. || std::abs(p.y()) >= 24. || p.z() <= -.6 || p.z() >= 6.) return .36;
        double best = .36;
        const int k = index(p);
        for (int a=-1; a<=1; ++a) for (int b=-1; b<=1; ++b) for (int c=-1; c<=1; ++c) {
            for (int i=head[k+(a*w+b)*h+c]; i>=0; i=next[i]) {
                const double d = (p - points[i]).squaredNorm();
                if (d < best) { best = d; target = points[i]; }
            }
        }
        return best;
    }
    double support(const Points& source, const Transform& f) const {
        int n = 0;
        V unused;
        for (const auto& q : source) n += nearest(f(q), unused) < .0625;
        return double(n) / std::max<size_t>(1, source.size());
    }
};

inline bool Align(const Points& a, const Points& b, const V& lever, Link& out) {
    if (std::min(a.size(), b.size()) < 150) return false;
    const Occupancy target(a, 0.);
    V shift = V::Zero();
    double yaw = 0., score = 0.;
    for (int rot=-12; rot<=12; rot+=2) {
        const Occupancy source(b, rot*degree);
        std::array<int, 37*37> votes{};
        for (int k=0; k<3; ++k) for (auto u : target.layers[k]) for (auto v : source.layers[k]) {
            const int x = u.x-v.x+18, y = u.y-v.y+18;
            if (unsigned(x)<37 && unsigned(y)<37) ++votes[37*x+y];
        }
        const auto it = std::max_element(votes.begin(), votes.end());
        const double ratio = *it / std::sqrt(std::max(1., double(target.size)*source.size));
        if (ratio > score) {
            const int id = int(it-votes.begin());
            shift = V(.4*(id/37-18), .4*(id%37-18), 0.);
            yaw = rot*degree;
            score = ratio;
        }
    }
    if (score < .115) return false;
    const Grid grid(a);
    for (int step=0; step<12; ++step) {
        const Transform f(yaw, shift);
        V qbar = V::Zero(), tbar = V::Zero();
        double sum = 0., dot = 0., cross = 0.;
        for (const V& p : b) {
            const V q = f(p);
            V t;
            const double d = grid.nearest(q, t);
            if (d >= .36) continue;
            const double w = 1. / (1. + d / (step < 6 ? .09 : .0225));
            sum += w;
            qbar += w*q;
            tbar += w*t;
            dot += w*(q.x()*t.x()+q.y()*t.y());
            cross += w*(q.x()*t.y()-q.y()*t.x());
        }
        if (sum < 30.) return false;
        qbar /= sum;
        tbar /= sum;
        dot -= sum*(qbar.x()*tbar.x()+qbar.y()*tbar.y());
        cross -= sum*(qbar.x()*tbar.y()-qbar.y()*tbar.x());
        if (dot < 2.*sum) return false;
        const double angle = std::atan2(cross, dot);
        shift = Transform(angle, tbar)(shift-qbar);
        shift.z() = 0.;
        yaw += angle;
    }
    const Transform f(yaw, shift);
    const double after = grid.support(b,f);
    out.gain = after - grid.support(b,Transform(0.,V::Zero()));
    out.delta = f(lever)-lever;
    out.delta.z() = yaw;
    return after > .31 && out.gain > -.015 && std::abs(yaw) < 8.*degree && shift.norm() < 7.;
}

inline Points Solve(const Points& p, const std::vector<Link>& links) {
    const int n = int(p.size());
    using Sparse = Eigen::SparseMatrix<double>;
    std::vector<Eigen::Triplet<double>> terms;
    Eigen::VectorXd rhs = Eigen::VectorXd::Zero(3*n);
    const auto add = [&](int a, int b, const V& target, double weight) {
        const V step = p[b]-p[a];
        // Linearized relative pose about a. Penalize yaw in metres at 10 m.
        const auto row = [&](int axis, double arm, double value) {
            const int indices[] = {3*b+axis, 3*a+axis, 3*a+2};
            const double c[] = {1.,-1.,arm};
            for (int i=0; i<3; ++i) {
                rhs[indices[i]] += weight*c[i]*value;
                for (int j=0; j<3; ++j) terms.emplace_back(indices[i],indices[j],weight*c[i]*c[j]);
            }
        };
        row(0, step.y()/10., target.x());
        row(1, -step.x()/10., target.y());
        row(2, 0., 10.*target.z());
    };
    // Treat the earlier visit as an anchor. Allow a smooth transition on both
    // sides of the new visit, without moving remote sections of the route.
    std::vector<double> distance(n, 1.e9);
    for (const auto& l : links) distance[l.b] = 0.;
    for (int i=1; i<n; ++i) distance[i] = std::min(distance[i],distance[i-1]+(p[i]-p[i-1]).norm());
    for (int i=n-2; i>=0; --i) distance[i] = std::min(distance[i],distance[i+1]+(p[i+1]-p[i]).norm());
    for (int i=0; i<n; ++i) {
        const double ramp = std::clamp((distance[i]-55.)/45.,0.,1.);
        const double weight = (i==0 || distance[i]>=100.) ? 1.e8 : .0002 + .06*ramp*ramp;
        for (int k=0; k<3; ++k) terms.emplace_back(3*i+k,3*i+k,weight);
    }
    for (int i=1; i<n; ++i) add(i-1,i,V::Zero(),2.);
    for (const auto& link : links) add(link.a,link.b,link.delta,link.gain > .15 ? 1.5 : 1.);
    Sparse normal(3*n,3*n);
    normal.setFromTriplets(terms.begin(),terms.end());
    Eigen::SimplicialLDLT<Sparse> solver(normal);
    if (solver.info()!=Eigen::Success) return {};
    const Eigen::VectorXd result = solver.solve(rhs);
    if (solver.info()!=Eigen::Success || !result.allFinite()) return {};
    Points correction(n,V::Zero());
    for (int i=1; i<n; ++i) {
        if (distance[i]>=100.) continue;
        correction[i] = result.segment<3>(3*i);
        correction[i].z() *= .1;
        if (correction[i].head<2>().norm()>8. || std::abs(correction[i].z())>10.*degree) return {};
    }
    return correction;
}

struct Stats {
    int proposed = 0, supported = 0, checked = 0;
    double before = 0., after = 0.;
};

template<class Read>
Points Refine(const Points& p, const std::vector<double>& travel, Read read, Stats& stats) {
    const int n = int(p.size());
    stats = {};
    if (n<3 || p.size()!=travel.size()) return {};
    for (int i=0; i<n; ++i) {
        if (!p[i].allFinite() || !std::isfinite(travel[i]) || (i && travel[i]<travel[i-1])) return {};
    }
    const auto patch = [&](int id, const V& origin, bool check) {
        Points points;
        for (int h=std::max(0,id-1); h<=std::min(n-1,id+1); ++h) {
            if ((h==id) != check) continue;
            read(h,[&](const V& point) {
                const V q = point-origin;
                if (q.z()>-.35 && q.z()<6. && q.head<2>().squaredNorm()<529.) points.push_back(q);
            });
        }
        return points;
    };
    std::vector<Link> proposals, links;
    for (int b=2; b+1<n; b+=2) {
        int a = -1;
        double best = 81.;
        for (int i=0; i<b && travel[b]-travel[i]>=65.; ++i) {
            const V delta = p[b]-p[i];
            if (delta.squaredNorm()<best && std::abs(delta.z())<2.) {
                a=i;
                best=delta.squaredNorm();
            }
        }
        if (a<0) continue;
        Link link{a,b,V::Zero(),0.};
        if (Align(patch(a,p[a],false), patch(b,p[a],false),p[b]-p[a],link)) proposals.push_back(link);
    }
    stats.proposed = int(proposals.size());
    int strong = 0;
    for (const auto& l : proposals) {
        int votes = 0;
        for (const auto& m : proposals) {
            const double span = std::abs(travel[m.b]-travel[l.b]);
            if (span<.5 || span>16. || std::abs(travel[m.a]-travel[l.a])>20.) continue;
            const V diff = m.delta-l.delta;
            if (diff.head<2>().norm()<.25+.13*span && std::abs(diff.z())<3.*degree) ++votes;
        }
        if (!votes) continue;
        links.push_back(l);
        if (l.gain>.12) ++strong;
    }
    stats.supported = int(links.size());
    if (strong<4) return {};
    Points u = Solve(p,links);
    if (u.empty()) return {};
    int losses = 0;
    for (const auto& link : links) {
        const int a=link.a, b=link.b;
        const Points left=patch(a,p[a],true), right=patch(b,p[a],true);
        if (std::min(left.size(),right.size())<80) continue;
        const V lever=p[b]-p[a];
        V diff=u[b]-u[a];
        diff.z()=0.;
        const Transform inv(-u[a].z(),V::Zero()), turn(u[b].z()-u[a].z(),V::Zero());
        const Transform adjusted(u[b].z()-u[a].z(),inv(lever+diff)-turn(lever));
        const Grid target(left);
        const double before=target.support(right,Transform(0.,V::Zero()));
        const double after=target.support(right,adjusted);
        stats.before+=before;
        stats.after+=after;
        ++stats.checked;
        losses += after+.04<before;
    }
    if (stats.checked<6) return {};
    stats.before /= stats.checked;
    stats.after /= stats.checked;
    if (stats.after<stats.before+.035 || losses*10>stats.checked) return {};
    return u;
}
}  // namespace lightning::revisit_xy
