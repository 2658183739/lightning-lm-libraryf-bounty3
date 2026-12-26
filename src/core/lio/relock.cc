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
    float yaw = 0.f, fit = 0.f, sight = 0.f;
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
    float yaw = 0.f, fit = 0.f, rival = 0.f, sight = 0.f;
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
    Vec3f velocity = Vec3f::Zero();
    bool coast = false, validate = false, retry = false, fallback = false;
    float heading_uncertainty = 0.f;
    float cost(const View &v,const Vec3f &center) const {
        if (!coast || age<=.01f || age>25.f) return 0.f;
        const Vec3f delta = v.cell.cast<float>()/SearchField::scale+center-last;
        const float heading = std::abs(std::remainder(v.yaw*rad-turn,360.f*rad));
        if (age<6.6f && heading_uncertainty==0.f) { const float drift=(delta-velocity*age).norm()/(.48f+age*.43f);const float error=heading/(.12f+.15f*age); return .059f*std::log1p(.65f*drift*drift)+(.006f+.022f*std::min(1.f,velocity.head<2>().norm()))*std::log1p(error*error);}
        const float denom = .48f + age*(velocity.head<2>().norm()>.6f ? .30f : .65f);
        const float drift = (delta-velocity*age).norm()/denom;
        if (heading_uncertainty>0.f) {
            const float correction=std::abs(std::remainder(v.yaw*rad,360.f*rad));
            return .14f*std::log1p(.55f*drift*drift) +
                .08f*std::log1p(std::pow(correction/heading_uncertainty,2.f));
        }
        const float a=std::remainder(v.yaw*rad-turn,360.f*rad);
        const float speed=velocity.head<2>().norm();
        if(speed<.45f) return .046f*std::log1p(.48f*drift*drift)+.015f*std::log1p(heading*heading);
        const float u = heading<.05f ? 1.f : std::sin(a)/a;
        const float w = heading<.05f ? .5f*a : (1.f-std::cos(a))/a;
        const float x = delta.head<2>().dot(velocity.head<2>())/speed;
        const float y = (-delta.x()*velocity.y()+delta.y()*velocity.x())/speed;
        const float along = .68f+age*.39f;
        const float across = .70f+age*(.15f+.145f*heading);
        const float h = .64f+age*.17f;
        const float dx=(x-age*speed*u)/along,dy=(y-age*speed*w)/across;
        return (.107f*std::log1p(.72f*(dx*dx+dy*dy)) + .016f*heading +
               .046f*std::log1p(delta.z()*delta.z()/(h*h)));
    }
    bool possible(const View &v, const Vec3f &center, float slack = 0.f) const {
        if (age<=0.f || age>25.f) return true;
        const float d = (v.cell.cast<float>()/SearchField::scale+center-last).norm();
        const float angle = std::abs(std::remainder(v.yaw*rad-turn,360.f*rad));
        return d <= .59f + 3.7f*age + slack && angle < .15f + 2.2f*age + .12f*slack;
    }
};


// A laser hit behind many mapped surfaces is evidence *against* the pose.
// A shorter live ray is not: it could have hit a newly arrived object.
// Index directions on a small cube map. Reuse it for all candidate poses.
class Sight {
    static constexpr int n = 112;
    struct Hit { Vec3f dir; float distance; };
    std::vector<int> slots;
    std::vector<Hit> samples;

    static int slot(const Vec3f &q) {
        const auto abs = q.cwiseAbs();
        const int k = abs.x()>abs.y() ? (abs.x()>abs.z() ? 0 : 2) : (abs.y()>abs.z() ? 1 : 2);
        const int face = 2*k+(q[k]<0.f);
        const float scale = (.5f*n-2.01f)/abs[k];
        const int i = int(.5f*n+q[(k+1)%3]*scale);
        const int j = int(.5f*n+q[(k+2)%3]*scale);
        return (face*n+j)*n+i;
    }
  public:
    explicit Sight(const Cloud &rays) : slots(6*n*n,-1) {
        samples.reserve(rays.size());
        for (const auto &p : rays) {
            if (!p.allFinite() || p.squaredNorm()<4.f || p.squaredNorm()>45.f*45.f) continue;
            const float d=p.norm();
            int &index=slots[slot(p)];
            if (index>=0 && samples[index].distance<=d) continue;
            index=int(samples.size());
            samples.push_back({p/d,d});
        }
    }
    float score(const Cloud &history,const Vec3f &from,float yaw, bool rough=false) const {
        const float c=std::cos(yaw),s=-std::sin(yaw);
        int agree=0,blocked=0;
        for (const auto &h : history) {
            const Vec3f q=spin(h-from,c,s);
            if (!q.allFinite() || q.squaredNorm()<1.f || q.squaredNorm()>1225.f) continue;
            const float d=q.norm();
            const Vec3f dir=q/d;
            const int center=slot(q);
            float dot=1.f-.5f*.025f*.025f;
            float hit=0.f;
            for (int y=-n; y<=n; y+=n) for (int x=-1; x<=1; ++x) {
                const int j=slots[center+y+x];
                if (j<0) continue;
                const auto &v=samples[j];
                const float cosine=dir.dot(v.dir);
                if (cosine>dot) { hit=v.distance; dot=cosine; }
            }
            agree+=hit>0.f && std::abs(hit-d)<(rough ? .85f : .50f);
            blocked+=hit-d>(rough ? 1.45f : 1.15f);
        }
        return agree/float(agree+blocked+(rough ? 4 : 35));
    }
};

Match locate(Cloud &points, const Cloud &scan, const Bounds &limits) {
    Cloud rays;
    for (const auto &p : scan)
        if (p.allFinite() && p.squaredNorm()>=4.f && p.squaredNorm()<625.f) rays.push_back(p);
    if (points.size()<900 || rays.size()<240) return {};
    Vec3f center;
    for (int k=0; k<3; ++k) center[k]=medianAxis(points,k,1200);
    if(limits.coast && limits.age>6.f && limits.age<25.f) center.head<2>()=(limits.last+limits.velocity*std::min(10.f,.55f*limits.age)).head<2>();
    center.z() -= medianAxis(rays,2,rays.size());
    if (limits.fallback) center.z()=limits.last.z();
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
        if (limits.coast) for (auto &p : v) p.fit-=limits.cost(p,center);
    };
    prune(peaks,1.5f);
    auto selected = distinct(peaks,limits.fallback ? 1152 : (limits.validate ? 176 : 80),6.f,9.f);
    std::unique_ptr<Sight> survey;
    Cloud mini;
    auto rank = [&](float weight) {
        for (auto &p : selected)
            p.fit+=weight*survey->score(mini,p.cell.cast<float>()/4.f,rad*p.yaw,true);
    };
    if (limits.fallback) {
        survey=std::make_unique<Sight>(scan);
        for (size_t j=0;j<points.size();j+=std::max<size_t>(1,points.size()/1200)) mini.push_back(points[j]);
        rank(2.6f);
        selected=distinct(selected,160,6.f,9.f);
    }
    SearchField field(points);
    for (auto &p : selected) p = refine(p,field,rays,false);
    prune(selected,.56f);
    if (limits.fallback) rank(1.1f);
    selected = distinct(selected,limits.fallback ? 80 : (limits.validate ? 52 : 20),4.f,7.f);
    for (auto &p : selected) p = refine(p,field,rays,true);
    prune(selected,0.f);
    if (limits.validate) {
        selected=distinct(selected,limits.fallback ? 80 : 48,4.f,7.f);
        const Sight sight(scan);
        const float weight=limits.fallback ? 1.f : .46f;
        for (auto &p : selected) {
            const auto from=p.cell.cast<float>()/SearchField::scale;
            p.sight=sight.score(points,from,rad*p.yaw);
            p.fit+=weight*p.sight;
            if (limits.fallback && p.sight<.46f) p.fit=-1.f;
        }
        selected=distinct(selected,2,4.f,7.f);
        if (selected.empty()) return {};
        const auto &v=selected[0];
        const float overlap=v.fit+limits.cost(v,center)-weight*v.sight;
        const float margin=selected.size()>1 ? v.fit-selected[1].fit : 1.f;
        const float need=limits.retry ? .51f : (limits.fallback ? .46f :
            (limits.age<10.f ? .32f : (limits.cost(v,center)<.02f ? .35f : .434f)));
        return {center+v.cell.cast<float>()/SearchField::scale,rad*v.yaw,
                v.sight>=need ? overlap : 0.f,overlap-margin,v.sight};
    }
    selected = distinct(selected,2,4.f,7.f);
    if (selected.empty()) return {};
    const auto &v = selected[0];
    return {center+v.cell.cast<float>()/SearchField::scale, rad*v.yaw,v.fit+limits.cost(v,center), selected.size()<2 ? 0.f : selected[1].fit+limits.cost(v,center)};
}

// Estimate a local support plane for *search only*. Requiring spread in
// both horizontal directions rules out a single step edge or narrow rail.
// Never constrain the filter's altitude or assume a level robot.
bool supportPlane(const Cloud &points, const Vec3f &origin, Eigen::Matrix3f &basis) {
    Cloud local;
    local.reserve(1600);
    const size_t stride = std::max<size_t>(1,points.size()/6400);
    for (size_t j=0; j<points.size(); j+=stride) {
        const Vec3f q = points[j]-origin;
        if (q.z()<.45f && q.z()>-2.5f && q.squaredNorm()>1.44f && q.squaredNorm()<121.f)
            local.push_back(q);
    }
    if (local.size()<100) return false;
    // Deterministic triplets, followed by truncated least squares.
    unsigned random = 981719u;
    auto take = [&]() -> const Vec3f & {
        random = 1664525u*random + 1013904223u;
        return local[random%local.size()];
    };
    Vec3f best = Vec3f::Zero();
    int hits = 0;
    for (int j=0; j<900; ++j) {
        const auto &p = take();
        const auto &q = take();
        const auto &r = take();
        Vec3f u = (p-q).cross(p-r);
        if (std::abs(u.z())<.5f) continue;
        u /= u.z();
        if (u.head<2>().squaredNorm()>.045f) continue;
        const float h = -u.dot(p);
        if (h<.1f || h>1.6f) continue;
        int count = 0;
        for (const auto &v : local) count += std::abs(u.dot(v)+h)<.06f;
        if (count>hits) {
            hits = count;
            best = Vec3f(u.x(),u.y(),h);
        }
    }
    if (hits<80 || hits*6<int(local.size())) return false;
    for (int pass=0; pass<3; ++pass) {
        Eigen::Matrix3f A = Eigen::Matrix3f::Zero();
        Vec3f b = Vec3f::Zero();
        for (const Vec3f &p : local) {
            const Vec3f xy1(p.x(),p.y(),1.f);
            if (std::abs(best.dot(xy1)+p.z())>.06f) continue;
            A.noalias() += xy1*xy1.transpose();
            b -= p.z()*xy1;
        }
        if (A(2,2)<80.f || A.determinant() < .16f*A(2,2)*A(2,2)*A(2,2)) return false;
        best = A.inverse()*b;
        if (!best.allFinite() || best.head<2>().squaredNorm()>.0225f) return false;
    }
    // Shortest rotation of the observed plane normal to z.
    const Vec3f n = Vec3f(best.x(),best.y(),1.f).normalized();
    const Vec3f v = n.cross(Vec3f::UnitZ());
    Eigen::Matrix3f K;
    K << 0.f, -v.z(), v.y(), v.z(), 0.f, -v.x(), -v.y(), v.x(), 0.f;
    basis = Eigen::Matrix3f::Identity()+K+K*K/(1.f+n.z());
    return true;
}

}  // namespace
struct LaserMapping::RelockState {
    bool missing_motion = false, outage = false;
    bool hold = false, seeded = false, survey = false;
    double since = 0., last = 0., output = 0., good = 0., attempt = 0.;
    double fit = 0., rival = 0., cost = 0.;
    int votes = 0;
    double reentry = 0.;
    std::shared_ptr<IVoxType> patch;
    ESKF::CovType healthy = ESKF::CovType::Identity();
    Vec3d velocity = Vec3d::Zero();
    Vec3d travel = Vec3d::Zero();
    Vec3d position = Vec3d::Zero(), reliable = Vec3d::Zero();
    SO3 orientation, reliable_attitude;
};

bool LaserMapping::RelockPending() const { return relock_ && relock_->hold; }

LaserMapping::IVoxType *LaserMapping::TrackingTarget() const {
    if (relock_ && relock_->patch && (relock_->hold || lidar_end_time_<relock_->reentry-.65))
        return relock_->patch.get();
    return ivox_.get();
}

void LaserMapping::RememberFix(double support) {
    if (!relock_) relock_ = std::make_shared<RelockState>();
    auto &r = *relock_;
    if (r.patch && !r.hold && lidar_end_time_>=r.reentry-.65) r.patch.reset();
    r.output = state_point_.timestamp_;
    r.position = state_point_.pos_;
    r.orientation = state_point_.rot_;
    r.velocity = state_point_.vel_;
    if (!r.hold && !witness_.Active() && !recovery_.samples && support>.4) {
        r.good = r.output;
        r.healthy = kf_.GetP();
        r.reliable = r.position;
        r.travel = r.velocity;
        r.reliable_attitude = r.orientation;
    }
}

bool LaserMapping::ProbeRelock(const NavState &previous, double span, double coverage) {
    if (!relock_) relock_ = std::make_shared<RelockState>();
    auto &r = *relock_;
    const bool outlier = span>.04 && span<.46 && r.output>0. &&
        ((kf_.GetX().pos_-r.position).norm()>.48+4.8*span ||
         (kf_.GetX().rot_.inverse()*r.orientation).log().norm()>.24+3.4*span);
    const bool discontinuity = outlier || (r.output>0. && std::abs(r.output-previous.timestamp_)<.001 &&
        ((r.position-previous.pos_).norm()>.4 || (r.orientation.inverse()*previous.rot_).log().norm()>.12));
    const bool retry = r.hold && lidar_end_time_-r.attempt>(r.seeded ? 1.8 : std::min(3.5,.75+.32*(r.attempt-r.since)));
    // The bounded, IMU-aware chord recovery below already handles gaps
    // up to five seconds. Do not seed two conflicting poses for one scan.
    if (r.hold ? !retry : (span<=5. && !discontinuity)) return false;
    if (!r.hold) {
        r.outage = span>5.;
        r.missing_motion = !discontinuity && (measures_.imu_.size()<span*40. || (span>10. && r.travel.head<2>().norm()<.45));
        r.since = lidar_end_time_;
        witness_ = {};
        witness_.since = r.since;
        witness_.requires_history = true;
        LOG(WARNING) << "History hold " << std::setprecision(16) << r.since
                     << " gap " << span << " coverage " << coverage;
    }
    r.hold = true;
    r.seeded = false;
    r.patch.reset();
    r.survey = discontinuity || retry || span>7.5 || measures_.imu_.size()<span*40.;
    r.attempt = lidar_end_time_;
    r.votes = 0;
    recovery_ = {};
    const auto tic = Clock::now();
    if (scan_down_body_->size() < 300) return false;
    auto prior = kf_.GetX();
    const bool steep = r.missing_motion && lidar_end_time_-r.good>6.6 && prior.rot_.matrix()(2,2)<std::cos(.119);
    if (steep) {
        const auto axis=prior.rot_.matrix().col(0).eval();
        prior.rot_=SO3::exp(Vec3d(0.,0.,std::atan2(axis.y(),axis.x())));
    }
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
        limits.velocity = r.travel.cast<float>();
        limits.coast = r.outage;
        limits.retry = retry;
        limits.validate = r.missing_motion && limits.age>=6.6f;
        Vec3d body = r.reliable_attitude.inverse()*r.travel;
        if (r.outage && !r.missing_motion && span>6.6 && span<24. && r.good>0.) {
            auto rotation = r.reliable_attitude;
            Vec3d path=Vec3d::Zero();
            double stamp=r.good, observed=0.;
            if (std::abs(body.x())>.6 && body.tail<2>().norm()<.45) body.tail<2>().setZero();
            for (const auto &imu : measures_.imu_) {
                const double dt=std::min(lidar_end_time_, imu->timestamp)-stamp;
                if (dt<=0. || !imu->angular_velocity.allFinite()) continue;
                path+=dt*(rotation*body);
                const double part=std::min(.012,dt);
                rotation*=SO3::exp(part*(imu->angular_velocity-previous.bg_));
                stamp+=dt;observed+=part;
            }
            path+=(lidar_end_time_-stamp)*(rotation*body);
            if (observed>.55*limits.age) {
                limits.velocity=(path/limits.age).cast<float>();
                limits.heading_uncertainty=.10f+.225f*std::max(0.,limits.age-observed);
            }
        }
        // Long simultaneous outages can change roll and pitch as well as
        // heading. Compare the two neighbourhoods in their own tangent
        // frames and transform the winning full 3D hypothesis back.
        Mat3f local, map;
        const bool paired = !steep && r.missing_motion && limits.age < 11.f &&
            supportPlane(rays,Vec3f::Zero(),local) && supportPlane(recent,limits.last,map);
        if (paired) {
            for (auto &p : rays) p=local*p;
            for (auto &p : recent) p=limits.last + map*(p-limits.last);
            limits.velocity=map*limits.velocity;
        }
        auto m = locate(recent,rays,limits);
        if (limits.validate && limits.age>=11. && !retry && m.fit<=.174f) {
            const auto axis=prior.rot_.matrix().col(0).eval();
            const auto level=SO3::exp(Vec3d(0.,0.,std::atan2(axis.y(),axis.x())));
            const Mat3f tilt=(level*prior.rot_.inverse()).matrix().cast<float>();
            for (auto &p : rays) p=tilt*p;
            prior.rot_=level;
            recent.clear();
            ivox_->RecentSamples(Vec3f::Zero(),recent);
            limits.fallback=true;
            m=locate(recent,rays,limits);
        }
        if (paired) m.position=limits.last+map.transpose()*(m.position-limits.last);
        r.fit = m.fit;
        r.rival = m.rival;
        r.cost = std::chrono::duration<double,std::milli>(Clock::now()-tic).count();
        const bool far = r.outage && limits.age>6.6f;
        const bool clear_view=limits.fallback && m.sight>.58f && m.fit-m.rival>.05f;
        r.seeded = m.fit>(far ? (clear_view ? .14f : .174f) : .285f) && m.fit-m.rival>(far ? .002f : .013f);
        if (r.seeded) {
            auto spin = SO3::exp(Vec3d(0.,0.,m.yaw));
            if (paired) spin = SO3(Eigen::Quaterniond(map.cast<double>()).normalized()).inverse()*spin*
                               SO3(Eigen::Quaterniond(local.cast<double>()).normalized());
            prior.pos_ = m.position.cast<double>();
            prior.rot_ = spin * prior.rot_;
            if (r.outage) prior.vel_=prior.rot_*body; else prior.vel_=spin*prior.vel_;
            if (prior.vel_.norm()>4.5) prior.vel_.setZero();
            if (far) {
                // The world pose now comes from the survey. Do not let its
                // innovation update velocity or biases through stale cross-terms
                // accumulated along a discarded prediction.
                auto P=r.good>0. ? r.healthy : kf_.GetP();
                for (int i : {0,1,2,3,4,5,12,13,14}) {
                    P.row(i).setZero();
                    P.col(i).setZero();
                    P(i,i)=i<3 ? .025 : (i<6 ? .0007 : .04);
                }
                kf_.ChangeP(P);
            }
            kf_.ChangeX(prior);
        }
        LOG(INFO) << "GapSurvey " << std::setprecision(16) << lidar_end_time_
                  << " " << r.fit << " " << r.rival << " " << r.seeded << " "
                  << m.position.transpose() << " " << m.yaw << " " << r.cost << " " << paired << " " << m.sight;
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
bool LaserMapping::GuardRelock(double span, double support, bool &jumped, bool &continuation) {
    if (!relock_) return false;
    auto &r = *relock_;
    const bool fresh = r.output>0. && !jumped && !recovery_.samples && span>=.045 && span<.48 &&
                       (!r.hold || (r.seeded && lidar_end_time_>r.attempt+.045));
    // Check the committed transform against the last inlier planes.
    // A large match count says nothing about a later, inconsistent pose.
    bool stale = false, invalidated = false;
    if (fresh && effect_feat_num_>=120 && support>.22) {
        const SE3 sensor = state_point_.GetPose()*SE3(state_point_.offset_R_lidar_,state_point_.offset_t_lidar_);
        const Mat3f R = sensor.so3().matrix().cast<float>();
        const Vec3f t = sensor.translation().cast<float>();
        double old = 0., final = 0., change = 0.;
        int n = 0;
        for (int i=0; i<effect_feat_num_; i+=1+effect_feat_num_/256) {
            const auto &p = corr_pts_[i], &plane = corr_norm_[i];
            const Vec3f world = R * p.head<3>() + t;
            const float e = plane.head<3>().dot(world) + plane[3];
            old += std::min(.24f,std::abs(p[3]));
            final += std::min(.24f,std::abs(e));
            change += std::min(.24f,std::abs(e-p[3]));
            ++n;
        }
        stale = change>.017*n && final > 1.11*old+.006*n;
        invalidated = stale && (r.hold || change>.060*n);
        if (stale)
            LOG(INFO) << "GapSurface " << std::setprecision(16) << lidar_end_time_ << " "
                      << old/n << " " << final/n << " " << change/n;
    }
    if (fresh) {
        // A good IEKF inlier count can belong to a stale linearisation.
        // Use one held map and the same rays to challenge the final solution.
        const double correction = (state_point_.pos_-predicted_tilt_.pos_).norm();
        const double turn = (state_point_.rot_.inverse()*predicted_tilt_.rot_).log().norm();
        auto error = [&](const NavState &s) {
            return (s.pos_-r.position-.5*span*(r.velocity+s.vel_)).norm();
        };
        const double residual = error(state_point_);
        const bool abrupt = (state_point_.pos_-r.position).norm()>.32+4.*span ||
                            residual>.28+.6*span || turn>.21 || (turn>.10 && residual>.1);
        const bool suspect = stale || abrupt || (residual>.048+.055*span && (turn>.016 || correction>.062)) ||
                             turn>.062;
        if (suspect) {
            const SE3 extrinsic(state_point_.offset_R_lidar_,state_point_.offset_t_lidar_);
            auto fit = [&](const NavState &s) {
                const SE3 pose = s.GetPose()*extrinsic;
                const Mat3f rot = pose.so3().matrix().cast<float>();
                const Vec3f pos = pose.translation().cast<float>();
                const size_t stride = (scan_down_body_->size()+511)/512;
                double score = 0.;
                int n = 0;
                for (size_t i=0; i<scan_down_body_->size(); i+=stride) {
                    const Vec3f ray = (*scan_down_body_)[i].getVector3fMap();
                    if (!(ray.squaredNorm()>4.f && ray.squaredNorm()<625.f)) continue;
                    PointType test{};
                    test.getVector3fMap() = rot*ray+pos;
                    const double d2 = ivox_->CappedSquaredDistance(test,.09f);
                    score += (1.-d2/.09)/(1.+d2/.02);
                    ++n;
                }
                return n<80 ? 0. : score/n;
            };
            const double before = fit(predicted_tilt_), after = fit(state_point_);
            const bool contradicted = stale && (after<before || (residual>.06 && turn>.015 && after<before+.06) || after<.27);
            const bool rejected = invalidated || contradicted || abrupt || (before>.12 && after<before-.021);
            if (rejected) {
                // Coast for one scan only if propagation itself agrees with
                // both geometry and recent speed. Never insert this scan.
                const bool coast = before>.185 && (stale || before>after+.035) &&
                    error(predicted_tilt_)<.065+.18*span &&
                    (predicted_tilt_.rot_.inverse()*r.orientation).log().norm()<.1+3.5*span;
                if (!r.hold) {
                    r.outage = false; r.missing_motion = false;
                    r.since = lidar_end_time_;
                    witness_ = {};
                    witness_.since = r.since;
                    witness_.requires_history = true;
                }
                r.hold = true;
                r.survey = !coast;
                r.seeded = coast;
                r.votes = 0;
                r.attempt = lidar_end_time_-(coast ? 0. : 1.);
                if (coast) {
                    state_point_ = predicted_tilt_;
                    state_point_.timestamp_ = lidar_end_time_;
                    kf_.ChangeX(state_point_);
                    euler_cur_ = state_point_.rot_;
                    pos_lidar_ = state_point_.pos_+state_point_.rot_*state_point_.offset_t_lidar_;
                }
                LOG(WARNING) << "GapConflict " << std::setprecision(16) << lidar_end_time_ << " "
                    << support << " " << correction << " " << turn << " " << residual
                    << " " << before << " " << after << " " << coast;
            }
        }
    }
    const bool emerging = !r.hold && fresh && !stale && !witness_.Active() &&
        lidar_end_time_<=r.reentry && span<.35 && support>.19 &&
        (state_point_.pos_-predicted_tilt_.pos_).norm()<.22 &&
        (state_point_.rot_.inverse()*predicted_tilt_.rot_).log().norm()<.055;
    if (!r.hold && !emerging) return false;
    if (r.hold) {
    recovery_ = {};
    {
        std::lock_guard<std::mutex> lock(mtx_buffer_);
        while (!delayed_scans_.empty() && delayed_scans_.front().end <= lidar_end_time_)
            delayed_scans_.pop_front();
    }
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
    if (emerging) {
        continuation = fit>.14;
        if (!continuation) r.reentry = 0.;
        return false;
    }
    const double age = lidar_end_time_-r.attempt;
    if (r.survey && r.seeded && age==0.) jumped=true;
    const bool far = r.outage && lidar_end_time_-r.good>6.6;
    const bool consistent = r.seeded && age>.045 && span<.46 && support>(far ? .165 : .27) && fit>(far ? .115 : .24) &&
        (state_point_.pos_-r.position).norm()<3.8*span+.20 &&
        (state_point_.rot_.inverse()*r.orientation).log().norm()<3.5*span+.10;
    // Temporary frame-to-frame constraints are NEVER queried by SupportScore:
    // the held global map is the sole witness for re-entry.
    if (far && r.seeded && age>=0. && age<1.8) {
        if (!r.patch) {
            auto bounded=ivox_options_;
            bounded.capacity_=12288;
            r.patch=std::make_shared<IVoxType>(bounded);
        }
        PointVector points;
        points.reserve(scan_down_body_->size());
        const auto R=sensor.so3().matrix().cast<float>().eval();
        const auto t=sensor.translation().cast<float>().eval();
        for (auto pt : *scan_down_body_) {
            pt.getVector3fMap()=R*pt.getVector3fMap()+t;
            points.push_back(pt);
        }
        r.patch->AddPoints(points);
    }
    if (far && age<1.4 && r.seeded)
        LOG(INFO) << "GapDebug " << std::setprecision(16) << lidar_end_time_ << " "
            << predicted_tilt_.pos_.transpose() << " " << predicted_tilt_.vel_.transpose() << " "
            << state_point_.vel_.transpose() << " " << (state_point_.rot_.inverse()*predicted_tilt_.rot_).log().norm();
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
        if (far) r.reentry = lidar_end_time_ + 1.25;
        r.hold = false;
        jumped = true;
        LOG(INFO) << "History resume after " << lidar_end_time_-r.since;
    }
    return true;
}

}  // namespace lightning
