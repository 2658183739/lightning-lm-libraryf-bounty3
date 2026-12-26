#include "laser_mapping.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <vector>

namespace lightning {
namespace {

// A temporary search field built exclusively from pre-interruption returns.
// Keep z in the likelihood. A good projection on a different storey is not a fix.
using Cell = Eigen::Vector3i;
using Clock = std::chrono::steady_clock;
struct Peak {
    Cell cell = Cell::Zero();
    float fit = 0.f;
    float rank = 0.f;
};

struct SearchField {
    static constexpr int n = 256, depth = 80;
    static constexpr float scale = 4.f;
    std::vector<uint8_t> density;

    static int index(const Cell &d) { return (d.z()*n + d.y())*n + d.x(); }
    static Cell cell(const Vec3f &p) { return (p.array()*scale + .5f).floor().cast<int>(); }

    explicit SearchField(const std::vector<Vec3f> &points) : density(n*n*depth) {
        for (const auto &p : points) {
            if (!p.allFinite() || p.cwiseAbs().maxCoeff() > 32.f) continue;
            const auto d = cell(p);
            if (std::abs(d.x()) >= n/2-2 || std::abs(d.y()) >= n/2-2 || std::abs(d.z()) >= depth/2-2) continue;
            uint8_t *v = density.data() + density.size()/2 + n*n/2 + n/2 + index(d);
            if (*v == 4) continue;
            for (int z=-2; z<=2; ++z) for (int y=-2; y<=2; ++y) for (int x=-2; x<=2; ++x) {
                const int shell = std::max({std::abs(x), std::abs(y), std::abs(z)});
                auto &w = v[(z*n+y)*n+x];
                w = std::max(w, uint8_t(4 >> shell));
            }
        }
    }

    // Explicit margins make all translations in the search volume safe.
    static std::vector<int> raster(const std::vector<Vec3f> &rays, int xy, int z) {
        std::vector<int> offsets;
        offsets.reserve(rays.size());
        for (const Vec3f &p : rays) {
            if (!p.allFinite() || p.squaredNorm() < 4.f || p.squaredNorm() > 625.f) continue;
            const auto q = cell(p);
            if (std::abs(q.x()) >= n/2-xy || std::abs(q.y()) >= n/2-xy || std::abs(q.z()) >= depth/2-z) continue;
            offsets.push_back(index(q) + (depth/2*n + n/2)*n + n/2);
        }
        return offsets;
    }

    Peak evaluate(const std::vector<int> &offsets, int limit, const Cell &d) const {
        const int count = int(offsets.size());
        const int step = (count + limit - 1) / limit;
        const auto *data = density.data();
        const int shift = index(d);
        int score = 0;
        for (int j=0; j<count; j+=step) score += data[offsets[j]+shift];
        const float fit = .25f * score / ((count+step-1)/step);
        // Weak, bounded preference for physically plausible motion among repeated bays.
        return {d, fit, fit - .0024f * std::min(36.f, d.squaredNorm()/(scale*scale))};
    }

    Peak translate(const std::vector<Vec3f> &rays, float &margin) const {
        auto offsets = raster(rays, 26, 8);
        if (offsets.size() < 180) return {};
        std::vector<Peak> coarse;
        coarse.reserve(23*23*7);
        for (int z=-6; z<=6; z+=2) for (int y=-22; y<=22; y+=2) for (int x=-22; x<=22; x+=2)
            coarse.push_back(evaluate(offsets, 350, {x,y,z}));
        std::partial_sort(coarse.begin(), coarse.begin()+250, coarse.end(),
                          [](const Peak &a, const Peak &b) { return a.fit > b.fit; });
        std::vector<Cell> selected;
        std::vector<Peak> refined;
        Peak best;
        for (size_t i=0; i<250 && selected.size()<12; ++i) {
            const auto &d = coarse[i].cell;
            if (std::any_of(selected.begin(), selected.end(), [&](const Cell &p) {
                return (p-d).squaredNorm() < 15;
            })) continue;
            selected.push_back(d);
            for (int z=-2; z<=2; ++z) for (int y=-2; y<=2; ++y) for (int x=-2; x<=2; ++x) {
                const auto q = evaluate(offsets, 800, d + Cell(x,y,z));
                if (q.rank > best.rank) best = q;
                refined.push_back(q);
            }
        }
        margin = best.rank;
        for (const auto &q : refined) if ((q.cell-best.cell).squaredNorm()>16)
            margin = std::min(margin, best.rank-q.rank);
        return best;
    }
};


// A position-free search over retained geometry. Rotation about gravity is
// unknown. Never substitute the filter pose for a geometric observation.
struct View {
    Cell cell = Cell::Zero();
    float yaw = 0.f, fit = 0.f;
};
using Cloud = std::vector<Vec3f>;

float medianAxis(const Cloud &points, int axis, size_t count) {
    std::vector<float> v;
    for (size_t i=0; i<std::min(points.size(),count); ++i)
        if (points[i].allFinite()) v.push_back(points[i][axis]);
    if (v.empty()) return 0.f;
    std::nth_element(v.begin(), v.begin()+v.size()/2, v.end());
    return v[v.size()/2];
}

struct Match {
    Vec3f position = Vec3f::Zero();
    float yaw = 0.f, fit = 0.f, rival = 0.f;
};

bool sameView(const View &a, const View &b, float radius, float angle) {
    return (a.cell-b.cell).squaredNorm() <= radius*radius &&
           std::fabs(std::remainder(a.yaw-b.yaw,360.f)) <= angle;
}

Vec3f spin(const Vec3f &p, float c, float s) {
    return {c*p.x()-s*p.y(), s*p.x()+c*p.y(), p.z()};
}

constexpr float rad = .01745329252f;
struct Survey {
    static constexpr int n = 96, depth = 32, dx = 18, dz = 5;
    std::vector<uint8_t> field;
    static int idx(int x, int y, int z) { return (z*n+y)*n+x; }

    explicit Survey(const Cloud &points) : field(n*n*depth) {
        for (const Vec3f &p : points) {
            if (!p.allFinite() || p.cwiseAbs().maxCoeff() > 48.f) continue;
            const auto d = (p.array()+.5f).floor().cast<int>().eval();
            if (std::abs(d.x())>=n/2-1 || std::abs(d.y())>=n/2-1 || std::abs(d.z())>=depth/2-1) continue;
            auto *v = field.data()+idx(n/2+d.x(),n/2+d.y(),depth/2+d.z());
            if (*v == 4) continue;
            for (int z=-1; z<=1; ++z) for (int y=-1; y<=1; ++y) for (int x=-1; x<=1; ++x) {
                auto &w = v[idx(x,y,z)];
                w = std::max(w, uint8_t(4-std::min(3,x*x+y*y+z*z+1)));
            }
            *v = 4;
        }
    }

    void sweep(const Cloud &rays, float yaw, std::vector<View> &out) const {
        const float c = std::cos(rad*yaw), s = std::sin(rad*yaw);
        std::vector<int> pix;
        for (size_t j=0; j<rays.size(); j+=std::max<size_t>(1,rays.size()/105)) {
            const auto q = (spin(rays[j],c,s).array()+.5f).floor().cast<int>().eval();
            if (std::abs(q.z()) < depth/2-dz)
                pix.push_back(idx(n/2+q.x(),n/2+q.y(),depth/2+q.z()));
        }
        if (pix.size()<60) return;
        constexpr int width = 2*dx+1;
        for (int z=-dz; z<=dz; ++z) for (int y=-dx; y<=dx; ++y) {
            uint16_t row[width] = {};
            const auto *base = field.data();
            const int shift = idx(-dx,y,z);
            for (int p : pix) {
                const auto *v = base+(p+shift);
                for (int x=0; x<width; ++x) row[x] += v[x];
            }
            // Suppress adjacent samples along x before ranking.
            for (int x=0; x<width; ++x) {
                if ((x && row[x-1]>=row[x]) || (x+1<width && row[x+1]>row[x])) continue;
                const float fit = .25f * row[x] / pix.size();
                if (fit>.125f) out.push_back({Cell(x-dx,y,z)*4, yaw, fit});
            }
        }
    }
};

// Keep spatially different explanations, including repeated corridors.
std::vector<View> distinct(std::vector<View> &peaks, int count, float radius, float angle) {
    const size_t n = std::min(peaks.size(),size_t(count*60));
    std::partial_sort(peaks.begin(),peaks.begin()+n,peaks.end(),
                      [](const View &a, const View &b) { return a.fit>b.fit; });
    std::vector<View> out;
    for (size_t i=0; i<n && int(out.size())<count; ++i) {
        const auto &p = peaks[i];
        if (std::none_of(out.begin(),out.end(),[&](const View &q) { return sameView(q,p,radius,angle); }))
            out.push_back(p);
    }
    return out;
}

View refine(const View &v, const SearchField &field, const Cloud &rays, bool fine) {
    View best;
    const int step = fine ? 1 : 2, extent = step*2;
    const size_t stride = std::max<size_t>(1,rays.size()/(fine ? 550 : 150));
    const float spacing = fine ? .75f : 2.f;
    std::vector<int> offsets;
    const size_t total = (rays.size()+stride-1)/stride;
    offsets.reserve(total);
    for (int k=-2; k<=2; ++k) {
        const float yaw = v.yaw+k*spacing;
        const float c = std::cos(rad*yaw), s = std::sin(rad*yaw);
        offsets.clear();
        for (size_t j=0; j<rays.size(); j+=stride) {
            const Cell p = SearchField::cell(spin(rays[j],c,s))+v.cell;
            if (std::abs(p.x())>=SearchField::n/2-extent || std::abs(p.y())>=SearchField::n/2-extent ||
                std::abs(p.z())>=SearchField::depth/2-extent) continue;
            offsets.push_back(SearchField::index(p)+int(field.density.size()/2)+
                              (SearchField::n+1)*SearchField::n/2);
        }
        if (offsets.size()<total/3) continue;
        for (int z=-extent; z<=extent; z+=step) for (int y=-extent; y<=extent; y+=step)
            for (int x=-extent; x<=extent; x+=step) {
                const int shift = SearchField::index({x,y,z});
                int sum = 0;
                for (const int offset : offsets) sum += field.density[offset+shift];
                const float fit = .25f*sum/total;
                if (fit > best.fit) best = {v.cell+Cell(x,y,z),yaw,fit};
            }
    }
    return best;
}

struct Bounds {
    Vec3f last = Vec3f::Zero();
    float age = 1.e6f;
    float turn = 0.f;
    bool possible(const View &v, const Vec3f &center, float slack = 0.f) const {
        if (age<=0.f || age>12.f) return true;
        const float d = (v.cell.cast<float>()/SearchField::scale+center-last).norm();
        const float angle = std::abs(std::remainder(v.yaw*rad-turn,360.f*rad));
        return d <= .59f + 3.7f*age + slack && angle < .15f + 2.2f*age + .12f*slack;
    }
};

Match locate(Cloud &points, const Cloud &scan, const Bounds &limits) {
    Cloud rays;
    for (const auto &p : scan)
        if (p.allFinite() && p.squaredNorm()>=4.f && p.squaredNorm()<625.f) rays.push_back(p);
    if (points.size()<900 || rays.size()<240) return {};
    Vec3f center;
    for (int k=0; k<3; ++k) center[k]=medianAxis(points,k,1200);
    center.z() -= medianAxis(rays,2,rays.size());
    for (auto &p : points) p-=center;
    std::vector<View> peaks;
    Survey grid(points);
    for (int k=-180; k<180; k+=6) grid.sweep(rays,k,peaks);
    // Prune unreachable peaks *before* truncation so that strong but
    // distant repetitions cannot remove the correct bay from the shortlist.
    auto prune = [&](std::vector<View> &v, float slack) {
        v.erase(std::remove_if(v.begin(),v.end(),[&](const View &p) {
            return !limits.possible(p,center,slack);
        }),v.end());
    };
    prune(peaks,1.5f);
    auto selected = distinct(peaks,80,6.f,9.f);
    SearchField field(points);
    for (auto &p : selected) p = refine(p,field,rays,false);
    prune(selected,.56f);
    selected = distinct(selected,20,4.f,7.f);
    for (auto &p : selected) p = refine(p,field,rays,true);
    prune(selected,0.f);
    selected = distinct(selected,2,4.f,7.f);
    if (selected.empty()) return {};
    const auto &v = selected[0];
    return {center+v.cell.cast<float>()/SearchField::scale, rad*v.yaw,v.fit, selected.size()<2 ? 0.f : selected[1].fit};
}

}  // namespace
struct LaserMapping::RelockState {
    bool hold = false, seeded = false, survey = false;
    double since = 0., last = 0., output = 0., good = 0., attempt = 0.;
    double fit = 0., rival = 0., cost = 0.;
    int votes = 0;
    Vec3d position = Vec3d::Zero(), reliable = Vec3d::Zero();
    SO3 orientation, reliable_attitude;
};

bool LaserMapping::RelockPending() const { return relock_ && relock_->hold; }

void LaserMapping::RememberFix(double support) {
    if (!relock_) relock_ = std::make_shared<RelockState>();
    auto &r = *relock_;
    r.output = state_point_.timestamp_;
    r.position = state_point_.pos_;
    r.orientation = state_point_.rot_;
    if ((!r.hold && !witness_.Active() && !recovery_.samples && support>.4) ||
        (r.hold && r.seeded && r.votes && support>.4)) {
        r.good = r.output;
        r.reliable = r.position;
        r.reliable_attitude = r.orientation;
    }
}

bool LaserMapping::ProbeRelock(const NavState &previous, double span, double coverage) {
    if (!relock_) relock_ = std::make_shared<RelockState>();
    auto &r = *relock_;
    const bool discontinuity = r.output>0. && std::abs(r.output-previous.timestamp_)<.001 &&
        ((r.position-previous.pos_).norm()>.4 || (r.orientation.inverse()*previous.rot_).log().norm()>.12);
    const bool retry = r.hold && lidar_end_time_-r.attempt>(r.seeded ? 1.8 : .75);
    if (span<3.5 && !discontinuity && !retry) return false;
    if (!r.hold || discontinuity) {
        r.since = lidar_end_time_;
        witness_ = {};
        witness_.since = r.since;
        witness_.requires_history = true;
        LOG(WARNING) << "History hold " << std::setprecision(16) << r.since
                     << " gap " << span << " coverage " << coverage;
    }
    r.hold = true;
    r.seeded = false;
    r.survey = discontinuity || retry || span>10. || measures_.imu_.size()<span*40.;
    r.attempt = lidar_end_time_;
    r.votes = 0;
    recovery_ = {};
    const auto tic = Clock::now();
    if (scan_down_body_->size() < 300) return false;
    auto prior = kf_.GetX();
    std::vector<Vec3f> rays;
    rays.reserve(scan_down_body_->size());
    const Mat3f R = (prior.rot_*prior.offset_R_lidar_).matrix().cast<float>();
    const Vec3f t = (prior.rot_*prior.offset_t_lidar_).cast<float>();
    for (const auto &pt : *scan_down_body_) rays.push_back(R*pt.getVector3fMap()+t);
    std::vector<Vec3f> recent;
    if (r.survey) {
        ivox_->RecentSamples(Vec3f::Zero(),recent);
        Bounds limits;
        limits.last = r.reliable.cast<float>();
        limits.age = lidar_end_time_-r.good;
        limits.turn = (r.reliable_attitude*prior.rot_.inverse()).log().z();
        const auto m = locate(recent,rays,limits);
        r.fit = m.fit;
        r.rival = m.rival;
        r.cost = std::chrono::duration<double,std::milli>(Clock::now()-tic).count();
        r.seeded = m.fit>.285f && m.fit-m.rival>.013f;
        if (r.seeded) {
            const auto spin = SO3::exp(Vec3d(0.,0.,m.yaw));
            prior.pos_ = m.position.cast<double>();
            prior.rot_ = spin * prior.rot_;
            prior.vel_ = spin * prior.vel_;
            if (prior.vel_.norm()>4.5) prior.vel_.setZero();
            kf_.ChangeX(prior);
        }
        LOG(INFO) << "GapSurvey " << std::setprecision(16) << lidar_end_time_
                  << " " << r.fit << " " << r.rival << " " << r.seeded << " "
                  << m.position.transpose() << " " << m.yaw << " " << r.cost;
        if (!r.seeded)
            LOG(INFO) << "GapPlace " << std::setprecision(16) << lidar_end_time_ << " -2 "
                      << r.fit << " 0 " << r.rival << " 0 " << r.cost << " 0 " << all_keyframes_.size();
        return r.seeded;
    }
    // Retain the angular solution, remove the quadratic position component
    // consistent with a nearly constant acceleration error over the gap.
    const Vec3d advected = prior.rot_ * (previous.rot_.inverse()*previous.vel_);
    const Vec3d seed = prior.pos_ - .5*span*(prior.vel_-advected);
    if (!seed.allFinite() || (seed-previous.pos_).norm() > 4.*span+1.) return false;
    ivox_->RecentSamples(seed.cast<float>(),recent);
    if (recent.size()<900) return false;
    float margin = 0.f;
    const auto best = SearchField(recent).translate(rays, margin);
    const Vec3d fix = seed + best.cell.cast<double>()/SearchField::scale;
    const Vec3d dv = (2./span) * (fix-prior.pos_);
    r.seeded = best.fit > .245f && margin > .012f && (fix-previous.pos_).norm() <= 3.5*span+.8 &&
               (prior.vel_+dv).norm()<4.5;
    if (r.seeded) {
        prior.pos_ = fix;
        prior.vel_ += dv;
        kf_.ChangeX(prior);
    }
    LOG(INFO) << "GapBridge " << std::setprecision(16) << lidar_end_time_ << " " << span << " " <<
        best.fit << " " << margin << " " << r.seeded << " " << fix.transpose() << " " <<
        std::chrono::duration<double,std::milli>(Clock::now()-tic).count();
    return r.seeded;
}

// The search scan never counts as a confirmation. Both partitions of
// subsequent observations must agree with the still-frozen local map.
bool LaserMapping::GuardRelock(double span, double support, bool &jumped) {
    auto &r = *relock_;
    recovery_ = {};
    {
        std::lock_guard<std::mutex> lock(mtx_buffer_);
        while (!delayed_scans_.empty() && delayed_scans_.front().end <= lidar_end_time_)
            delayed_scans_.pop_front();
    }
    std::vector<Vec3f> rays;
    const size_t step = (scan_down_body_->size()+799)/800;
    for (size_t j=0; j<scan_down_body_->size(); j+=step) {
        const Vec3f p = (*scan_down_body_)[j].getVector3fMap();
        if (p.squaredNorm()>4.f && p.squaredNorm()<625.f) rays.push_back(p);
    }
    const SE3 sensor = state_point_.GetPose()*SE3(state_point_.offset_R_lidar_,state_point_.offset_t_lidar_);
    double fit = 0.;
    if (rays.size()>=160) {
        fit = 1.;
        for (size_t k=0; k<2; ++k) {
            const double part = SupportScore(rays,sensor.translation().cast<float>(),
                sensor.so3().matrix().cast<float>(),k,.16f) / ((rays.size()+1-k)/2);
            fit = std::min(fit,part);
        }
    }
    const double age = lidar_end_time_-r.attempt;
    if (r.survey && r.seeded && age==0.) jumped=true;
    const bool consistent = r.seeded && age>.045 && span<.46 && support>.27 && fit>.24 &&
        (state_point_.pos_-r.position).norm()<3.8*span+.20 &&
        (state_point_.rot_.inverse()*r.orientation).log().norm()<3.5*span+.10;
    if (!consistent || lidar_end_time_-r.last > .46) r.votes = 0;
    if (consistent && lidar_end_time_-r.last>.045) {
        ++r.votes;
        r.last = lidar_end_time_;
    }
    LOG(INFO) << "GapGuard " << std::setprecision(16) << lidar_end_time_ << " " << support
              << " " << fit << " " << r.votes << " " << age;
    if (r.survey && r.votes==3 && r.last==lidar_end_time_) {
        LOG(INFO) << "GapPlace " << std::setprecision(16) << lidar_end_time_ << " -2 "
                  << r.fit << " " << fit << " " << r.rival << " 1 " << r.cost << " 0 " << all_keyframes_.size();
    }
    if (r.votes>=(r.survey ? 3 : 2)) {
        witness_ = {};
        witness_.last_safe = lidar_end_time_;
        pending_scans_.clear();
        r.hold = false;
        jumped = true;
        LOG(INFO) << "History resume after " << lidar_end_time_-r.since;
    }
    return true;
}

}  // namespace lightning
