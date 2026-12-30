// Save-time search for a long revisit outside the local registration basin.
// Estimate a rigid transform from scene structure. No assumption that the
// platform starts and stops at the same position, orientation or altitude.
#include "common/keyframe.h"
#include "core/loop_closing/loop_closing.h"
#include <cstdlib>
#include "utils/pointcloud_utils.h"
#include <flann/flann.hpp>
#include <Eigen/SVD>
#include <Eigen/Cholesky>
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <memory>
#include <set>

#include "core/background_budget.h"
#include "core/loop_closing/revisit_validation.h"

namespace lightning {
namespace {
using Frames = std::vector<Keyframe::Ptr>;
using Grid = std::set<std::pair<int,int>>;
// The scan fits need only one XYZ neighbour inside a known rejection
// radius. Use the same FLANN single tree and leaf size as PCL, with a
// bounded result set so empty space does not trigger an unbounded search.
class Tree {
    using Index = ::flann::KDTreeSingleIndex<::flann::L2_Simple<float>>;
    struct Hit final : ::flann::ResultSet<float> {
        explicit Hit(float limit) : distance(std::nextafter(limit,INFINITY)) {}
        float distance;
        int index=-1;
        bool full() const override { return index>=0; }
        float worstDist() const override { return distance; }
        void addPoint(float d,size_t i) override {
            if (d<distance) { distance=d; index=static_cast<int>(i); }
        }
    };
    CloudPtr cloud_;
    std::vector<float> xyz_;
    std::unique_ptr<Index> index_;
    const ::flann::SearchParams params_{-1,0.f};
public:
    void setInputCloud(const CloudPtr& cloud) {
        index_.reset();
        cloud_=cloud;
        xyz_.clear();
        if (!cloud || cloud->empty()) return;
        xyz_.reserve(3*cloud->size());
        for (const auto& p:*cloud) {
            xyz_.push_back(p.x); xyz_.push_back(p.y); xyz_.push_back(p.z);
        }
        ::flann::Matrix<float> points(xyz_.data(),cloud->size(),3);
        index_=std::make_unique<Index>(points,::flann::KDTreeSingleIndexParams(15));
        index_->buildIndex();
    }
    const CloudPtr& getInputCloud() const { return cloud_; }
    bool nearest(const PointType& p,double limit,int& id,float& d) const {
        if (!index_ || !p.getVector3fMap().allFinite()) return false;
        Hit hit(static_cast<float>(limit));
        const float q[]{p.x,p.y,p.z};
        index_->findNeighbors(hit,q,params_);
        if (!hit.full() || hit.distance>limit) return false;
        id=hit.index; d=hit.distance;
        return true;
    }
};
Vec3d XYZ(const PointType &p) { return p.getVector3fMap().cast<double>(); }
PointType Point(const Vec3d &v) {
    PointType p{};
    p.getVector3fMap() = v.cast<float>();
    return p;
}
struct Patch {
    CloudPtr fit, test;
    Grid walls;
};
Patch Sample(const Frames &frames, int center, bool raw_pose=false) {
    CloudPtr raw[2] = {CloudPtr(new PointCloudType), CloudPtr(new PointCloudType)};
    const Vec3d origin = (raw_pose ? frames[center]->GetLIOPose() : frames[center]->GetOptPose()).translation();
    for (int i = std::max(0, center - 9); i <= std::min(int(frames.size())-1, center + 9); ++i) {
        const auto cloud = frames[i]->GetCloud();
        if (!cloud) continue;
        const auto state = frames[i]->GetState();
        const auto world = (raw_pose ? frames[i]->GetLIOPose() : frames[i]->GetOptPose()) * SE3(state.offset_R_lidar_,state.offset_t_lidar_);
        for (const auto &p : *cloud) {
            const Vec3d q = XYZ(p);
            if (!q.allFinite() || q.squaredNorm() < 4.) continue;
            const Vec3d v = world*q - origin;
            if (v.squaredNorm() <= 900.) raw[std::abs(i-center)%2]->push_back(Point(v));
        }
    }
    Patch patch;
    if (raw[0]->empty() || raw[1]->empty()) return patch;
    patch.fit = VoxelGrid(raw[0], .38);
    patch.test = VoxelGrid(raw[1], .28);
    // Collapsing elevated returns into occupied pillars prevents the ground
    // and close, densely sampled walls from dominating translation voting.
    for (const auto &p : *patch.fit)
        if (p.z > .35 && p.z < 6.) patch.walls.emplace(std::floor(p.x),std::floor(p.y));
    return patch;
}
struct Seed { int votes = 0; SE3 transform; };
std::vector<Seed> Vote(const Grid &a, const Grid &b) {
    std::vector<Seed> seeds;
    constexpr int r = 25, n = r*2+1;
    BackgroundBudget budget;
    for (int deg=-30;deg<=30;deg+=2) {
        budget.Checkpoint();
        std::array<int,n*n> hist{};
        const SO3 rot = SO3::exp(Vec3d(0.,0.,deg*0.0174532925199433));
        for (auto [x,y] : b) {
            const Vec3d q = rot * Vec3d(x+.5,y+.5,0.);
            const int u = std::floor(q.x()), v = std::floor(q.y());
            for (auto [i,j] : a) {
                const int dx=i-u,dy=j-v;
                if (std::abs(dx)<=r && std::abs(dy)<=r) ++hist[(dx+r)*n+dy+r];
            }
        }
        // Grid quantization can split a real match between adjacent bins.
        for (int pass=0;pass<3;++pass) {
            const auto peak=std::max_element(hist.begin(),hist.end());
            const int k=peak-hist.begin();
            seeds.push_back({*peak, SE3(rot,Vec3d(k/n-r,k%n-r,0.))});
            *peak=0;
        }
    }
    std::stable_sort(seeds.begin(),seeds.end(),[](const Seed &x,const Seed &y){return x.votes>y.votes;});
    return seeds;
}
bool Fit(const Tree &tree, const CloudPtr &src, SE3 &t, bool correct_reflection=false) {
    int id;
    float dist;
    for (int iter=0;iter<36;++iter) {
        const double radius=iter<8?1.6:(iter<18?.85:.48);
        Mat3d cross=Mat3d::Zero();
        Vec3d a=Vec3d::Zero(), b=Vec3d::Zero();
        double sum=0.;
        for (size_t k=0;k<src->size();k+=2) {
            const Vec3d q=t*XYZ((*src)[k]);
            if (!tree.nearest(Point(q),radius*radius,id,dist)) continue;
            const Vec3d p=XYZ((*tree.getInputCloud())[id]);
            const double w=1./(1.+dist*4./(radius*radius));
            a+=w*p; b+=w*q; cross.noalias()+=w*p*q.transpose(); sum+=w;
        }
        if (sum<70.) return false;
        a/=sum; b/=sum;
        Eigen::JacobiSVD<Mat3d> svd(cross-sum*a*b.transpose(),Eigen::ComputeFullU|Eigen::ComputeFullV);
        if (svd.singularValues()[1]<sum) return false;
        Mat3d R=svd.matrixU()*svd.matrixV().transpose();
        if (R.determinant()<0.) {
            if (!correct_reflection) return false;
            Mat3d sign=Mat3d::Identity();
            sign(2,2)=-1.;
            R=svd.matrixU()*sign*svd.matrixV().transpose();
        }
        SE3 delta(SO3(R),a-R*b);
        t=delta*t;
        if (iter>=18 && delta.log().norm()<.0002) break;
    }
    return t.matrix().allFinite();
}
double Support(const Tree &tree,const CloudPtr &src,const SE3 &t,
               double* width=nullptr, double* core=nullptr, double* bias=nullptr) {
    int id;
    float dist;
    size_t total=0, inliers=0, high=0, walls=0, close=0;
    Vec3d offset=Vec3d::Zero();
    Grid cells;
    for (const auto &p : *src) {
        ++total;
        high+=p.z>.35;
        const auto q=Point(t*XYZ(p));
        if (!tree.nearest(q,.32*.32,id,dist)) continue;
        ++inliers;
        if (bias) offset+=XYZ((*tree.getInputCloud())[id])-XYZ(q);
        if (p.z>.35) {
            ++walls;
            close+=dist<=.16*.16;
            cells.emplace(std::floor(p.x/3),std::floor(p.y/3));
        }
    }
    if (width) *width=revisit::Width(cells);
    if (core) *core=walls ? double(close)/walls : 0.;
    if (bias) *bias=inliers ? offset.norm()/inliers : 1.;
    if (high<100 || cells.size()<8 || walls<80) return 0.;
    return std::min(double(inliers)/total,double(walls)/high);
}
// Express each accelerometer up direction in the graph's frame. Integrating
// local inclinations avoids treating an endpoint tilt as a linear drift
// along the entire route. No assumption on the vehicle's altitude or slope.
bool InteriorGravity(const Frames& f, int a, int b, bool raw_pose,
                     const std::vector<double>& s, std::vector<Vec3d>& angle) {
    if (b-a < 8 || s[b]-s[a] < 60.) return false;
    std::vector<Vec3d> tilt(f.size());
    Vec3d home;
    for (int i=a; i<=b; ++i) {
        const auto& state=f[i]->GetState();
        const Vec3d gravity=state.grav_.vec_;
        if (!(gravity.norm()>8. && gravity.norm()<12. && state.ba_.norm()<.8)) return false;
        const SO3 rot=(raw_pose ? f[i]->GetLIOPose() : f[i]->GetOptPose()).so3();
        const Vec3d up=(rot*(state.ba_-state.rot_.inverse()*gravity)).normalized();
        if (i==a) home=up;
        if (!(up.dot(home)>.99)) return false;
        tilt[i]=up.cross(home);
    }
    auto trial=angle;
    for (int i=a+1; i<b; ++i) {
        Vec3d mean=Vec3d::Zero();
        double sum=0.;
        for (int j=std::max(a,i-12); j<=std::min(b,i+12); ++j) {
            const double d=(s[j]-s[i])/4.;
            if (std::abs(d)>3.) continue;
            const double w=std::exp(-.5*d*d);
            mean+=w*tilt[j];
            sum+=w;
        }
        mean/=sum;
        const double blend=std::min(1.,std::min(s[i]-s[a],s[b]-s[i])/30.);
        trial[i].head<2>()+=blend*(mean-angle[i]).head<2>();
        // A single high-tilt segment must not switch the entire route back
        // to endpoint interpolation. Bound the correction at each sample.
        const Vec3d change=trial[i]-angle[i];
        const double magnitude=change.norm();
        if (!(magnitude<=.14)) return false;
        if (magnitude>.09) trial[i]=angle[i]+(.09/magnitude)*change;
    }
    angle.swap(trial);
    return true;
}
// A long IMU outage during a turn can invalidate the assumption of
// uniform yaw drift. Assign more variance to unobserved heading changes.
// Only use this model after a separate, validated 3D registration.
bool RedistributeYaw(const Frames &f, int a, int b, const std::vector<Vec3d> &x,
                     const std::vector<double> &u, std::vector<Vec3d> &angle,
                     const Vec3d &target) {
    const double yaw=angle[b].z();
    const bool interrupted=std::abs(yaw)>=.1 && f[b]->imu_coast_seconds_-f[a]->imu_coast_seconds_>=5.;
    std::vector<double> weight(f.size(),0.);
    double sum=0.;
    for (int i=a+1;i<=b;++i) {
        const double dt=f[i]->GetState().timestamp_-f[i-1]->GetState().timestamp_;
        const double missing=f[i]->imu_coast_seconds_-f[i-1]->imu_coast_seconds_;
        if (!(dt>0.) || !(missing>=0.)) return false;
        if (u[i]<=u[i-1]) continue;
        const double turn=std::abs((f[i-1]->GetLIOPose().so3().inverse()*f[i]->GetLIOPose().so3()).log().z());
        weight[i]=interrupted ? (.02+turn)*std::min(1.,missing/dt) : u[i]-u[i-1];
        sum+=weight[i];
    }
    if (!(sum>.05)) return false;
    auto trial=angle;
    for (int i=a+1;i<=b;++i) {
        weight[i]=(weight[i]/sum+.1*(u[i]-u[i-1]))/1.1;
        trial[i].z()=trial[i-1].z()+yaw*weight[i];
    }
    // One damped least-squares step. Center lever arms so the total
    // heading change stays fixed. Preserve independent tilt estimates.
    std::vector<Vec3d> jac(f.size());
    Vec3d tail=Vec3d::Zero(), mean=Vec3d::Zero();
    for (int i=b;i>a;--i) {
        const Vec3d step=SO3::exp(.5*(trial[i-1]+trial[i]))*(x[i]-x[i-1]);
        jac[i]=Vec3d::UnitZ().cross(tail+.5*step);
        mean+=weight[i]*jac[i];
        tail+=step;
    }
    Mat3d normal=225.*Mat3d::Identity(); // 15 m lever-arm regularization
    for (int i=a+1;i<=b;++i) {
        jac[i]-=mean;
        normal.noalias()+=weight[i]*jac[i]*jac[i].transpose();
    }
    const Vec3d step=normal.ldlt().solve(target-x[a]-tail);
    double adjust=0.;
    for (int i=a+1;i<=b;++i) {
        adjust+=weight[i]*jac[i].dot(step);
        trial[i].z()+=adjust;
        if (!trial[i].allFinite() || std::abs(adjust)>.15 ||
            std::abs(trial[i].z()-trial[i-1].z())>.12) return false;
    }
    if (std::abs(adjust)>1.e-7) return false;
    trial[b]=angle[b];
    angle.swap(trial);
    return true;
}
} // namespace

// A validated long loop constrains both translation and endpoint attitude.
// During simultaneous sensor starvation, part of the vertical mismatch can
// be explained by small interior roll/pitch errors. Center the downstream
// lever arms to keep both endpoint rotations fixed. No ground-plane prior.
static bool FitInteriorTilt(const Frames &f, int a, int b, const std::vector<double>& u,
                            std::vector<Vec3d>& pos, std::vector<Vec3d>& angle, Vec3d& residual) {
    const double dt=f[b]->GetState().timestamp_-f[a]->GetState().timestamp_;
    const double coast=f[b]->imu_coast_seconds_-f[a]->imu_coast_seconds_;
    const double gaps=f[b]->lidar_gap_seconds_-f[a]->lidar_gap_seconds_;
    if (!(dt>0. && coast>5. && gaps>=.15*dt)) return false;
    std::vector<double> w(b+1,0.);
    double sum=0.;
    for (int i=a+1;i<=b;++i) {
        const double missing=f[i]->imu_coast_seconds_-f[i-1]->imu_coast_seconds_;
        const double gap=f[i]->lidar_gap_seconds_-f[i-1]->lidar_gap_seconds_;
        if (!(missing>=0. && gap>=0.)) return false;
        if (u[i]>u[i-1]) sum+=w[i]=std::min(missing,gap);
    }
    if (!(sum>0.)) return false;
    std::vector<Vec3d> lever(b+1);
    Vec3d mean=Vec3d::Zero();
    for (int i=a+1;i<=b;++i) {
        w[i]=(w[i]/sum+.1*(u[i]-u[i-1]))/1.1;
        lever[i]=(pos[b]-.5*(pos[i]+pos[i-1])).cross(Vec3d::UnitZ());
        mean+=w[i]*lever[i];
    }
    // Ridge regularization is equivalent to a 15 m virtual lever arm.
    double normal=225.;
    for (int i=a+1;i<=b;++i) normal+=w[i]*(lever[i]-mean).squaredNorm();
    std::vector<Vec3d> tilt(b+1,Vec3d::Zero());
    double peak=0.;
    for (int i=a+1;i<b;++i) {
        tilt[i]=tilt[i-1]+w[i]*(lever[i]-mean)*(residual.z()/normal);
        peak=std::max(peak,tilt[i].norm());
    }
    if (!(peak>0. && std::isfinite(peak))) return false;
    const double scale=std::min(1.,.01/peak);
    auto trial=pos;
    for (int i=a+1;i<=b;++i)
        trial[i]=trial[i-1]+SO3::exp(.5*scale*(tilt[i-1]+tilt[i]))*(pos[i]-pos[i-1]);
    const Vec3d drift=trial[b]-pos[b], left=residual-drift;
    if (!(left.norm()<residual.norm() && std::abs(left.z())<std::abs(residual.z()) &&
          drift.head<2>().norm()<.1*std::abs(residual.z()))) return false;
    // Endpoint agreement alone cannot rule out a large excursion on
    // an out-and-back path. Bound the change relative to the original
    // endpoint-constrained distribution, including its linear component.
    double dz=0., xy=0.;
    for (int i=a+1;i<b;++i) {
        const Vec3d change=trial[i]-pos[i]-u[i]*drift;
        if (!change.allFinite() || !tilt[i].allFinite()) return false;
        dz=std::max(dz,std::abs(change.z()));
        xy=std::max(xy,change.head<2>().norm());
    }
    if (dz>std::min(1.,.5*std::abs(residual.z())) || xy>.1) return false;
    for (int i=b+1;i<int(pos.size());++i) trial[i]+=drift;
    for (int i=a+1;i<b;++i) angle[i]=(SO3::exp(scale*tilt[i])*SO3::exp(angle[i])).log();
    pos.swap(trial);
    LOG(INFO)<<"GapTilt peak_rad "<<scale*peak<<" max_z "<<dz<<" max_xy "<<xy<<" sum_s "<<sum<<" old "<<residual.transpose()<<" new "<<left.transpose();
    residual=left;
    return true;
}
// A validated loop may have a predominantly vertical closure residual even
// after the low-frequency gravity correction. A translation ramp alone then
// shears the map relative to the orientation of each local scan. Split the
// residual between translation and a small, smooth along-track pitch mode.
// End poses remain constrained by registration. No target floor or height.
static bool FitTravelPitch(int a, int b, const std::vector<double>& arc,
                           const std::vector<double>& u, std::vector<Vec3d>& pos,
                           std::vector<Vec3d>& angle, Vec3d& residual) {
    const double span=arc[b]-arc[a];
    if (!(span>80. && std::abs(residual.z())>.005*span &&
          std::abs(residual.z())<.012*span && residual.head<2>().norm()<.25)) return false;
    std::vector<Vec3d> mode(b+1,Vec3d::Zero());
    int lo=a, hi=a;
    for (int i=a+1;i<b;++i) {
        while (lo+1<i && arc[lo+1]<=arc[i]-3.) ++lo;
        while (hi<b && arc[hi]<arc[i]+3.) ++hi;
        const double length=arc[hi]-arc[lo];
        if (length<1.) continue;
        const double taper=std::min({1.,(arc[i]-arc[a])/8.,(arc[b]-arc[i])/8.});
        mode[i]=taper*(pos[hi]-pos[lo]).cross(Vec3d::UnitZ())/length;
    }
    double lever=0.;
    for (int i=a+1;i<=b;++i)
        lever+=.5*(mode[i-1]+mode[i]).cross(pos[i]-pos[i-1]).z();
    if (!(lever>.6*span)) return false;
    const double scale=std::clamp(.5*residual.z()/lever,-.004,.004);
    auto trial=pos;
    for (int i=a+1;i<=b;++i) {
        if (!mode[i].allFinite() || mode[i].norm()>1.01) return false;
        trial[i]=trial[i-1]+SO3::exp(.5*scale*(mode[i-1]+mode[i]))*(pos[i]-pos[i-1]);
    }
    const Vec3d change=trial[b]-pos[b], left=residual-change;
    if (!(std::abs(left.z())<.8*std::abs(residual.z()) && change.head<2>().norm()<.05)) return false;
    double max_xy=0., max_z=0.;
    for (int i=a+1;i<b;++i) {
        const Vec3d delta=trial[i]-pos[i]-u[i]*change;
        if (!delta.allFinite()) return false;
        max_xy=std::max(max_xy,delta.head<2>().norm());
        max_z=std::max(max_z,std::abs(delta.z()));
    }
    if (max_xy>.05 || max_z>.2) return false;
    for (int i=b+1;i<int(pos.size());++i) trial[i]+=change;
    for (int i=a+1;i<b;++i) angle[i]=(SO3::exp(scale*mode[i])*SO3::exp(angle[i])).log();
    pos.swap(trial);
    LOG(INFO)<<"TravelPitch scale_rad "<<scale<<" max_xy "<<max_xy<<" max_z "<<max_z
             <<" residual_before "<<residual.transpose()<<" residual_after "<<left.transpose();
    residual=left;
    return true;
}
static bool TryWide(const Frames &frames,std::vector<SE3> &output,bool raw_pose,size_t split=0) {
    const int n=frames.size();
    if (n<40) return false;
    std::vector<double> s(n,0.);
    std::vector<Vec3d> x;
    for (int i=0;i<n;++i) {
        const auto t=(raw_pose ? frames[i]->GetLIOPose() : frames[i]->GetOptPose());
        if (!t.matrix().allFinite()) return false;
        x.push_back(t.translation());
        if (i) s[i]=s[i-1]+(x[i]-x[i-1]).norm();
    }
    // Prioritize independent observations separated by a long path. Bound
    // both search and possible drift. A near pass alone never adds an edge.
    int a=-1,b=-1;
    double span=150.;
    for (int i=0;i<n;++i) {
        if (s.back()-s[i]<=span) break;
        for (int j=n-1;j>i+20 && s[j]-s[i]>span;--j) {
            if ((x[j]-x[i]).norm()>std::min(25.,5.+.045*(s[j]-s[i]))) continue;
            a=i; b=j; span=s[j]-s[i]; break;
        }
    }
    // A recovered loop must have independent sampling windows on opposite
    // sides of the isolation boundary. Never use the seam as its own proof.
    if (a<0 || (split && (size_t(a+9)>=split || size_t(b)<split+9))) {
        LOG(INFO) << "Wide revisit: no eligible pair";
        return false;
    }
    const auto p=Sample(frames,a,raw_pose), q=Sample(frames,b,raw_pose);
    if (p.walls.size()<30 || q.walls.size()<30) {
        LOG(INFO) << "Wide revisit: sparse walls " << a << " " << b << " " << p.walls.size() << " " << q.walls.size();
        return false;
    }
    Tree fit,back,valid,reverse;
    back.setInputCloud(q.fit);
    fit.setInputCloud(p.fit); valid.setInputCloud(p.test); reverse.setInputCloud(q.test);
    const SE3 prior(SO3(),x[b]-x[a]);
    const auto check=[](const Tree &f,const Tree &r,const Patch &p,const Patch &q,const SE3 &t){
        return std::min(Support(f,q.test,t),Support(r,p.test,t.inverse()));
    };
    const double before=check(valid,reverse,p,q,prior);
    const auto seeds=Vote(p.walls,q.walls);
    SE3 best;
    double score=0.;
    std::vector<std::pair<SE3,double>> fits;
    // Score both directions on training data. Reserve odd scans exclusively
    // for validation of the selected transform, never for model selection.
    BackgroundBudget budget;
    for (size_t i=0;i<std::min<size_t>(10,seeds.size());++i) {
        budget.Checkpoint();
        auto t=seeds[i].transform;
        if (seeds[i].votes<25 || !Fit(fit,q.fit,t)) continue;
        const double trial=std::min(Support(fit,q.fit,t),Support(back,p.fit,t.inverse()));
        fits.emplace_back(t,trial);
        if (trial>score) {score=trial;best=t;}
    }
    budget.Checkpoint();
    if (score==0.) {LOG(INFO)<<"Wide revisit: no fit "<<a<<" "<<b;return false;}
    double alternative=0., fw=0., rw=0.;
    for (const auto& [pose,quality]:fits) {
        if (revisit::Distinct((pose.translation()-best.translation()).norm(),
                              (pose.so3().inverse()*best.so3()).log().norm()))
            alternative=std::max(alternative,quality);
    }
    double fc=0., rc=0., fb=0., rb=0.;
    const double forward=Support(valid,q.test,best,&fw,&fc,&fb);
    const double backward=Support(reverse,p.test,best.inverse(),&rw,&rc,&rb);
    const double after=std::min(forward,backward);
    const char* invalid=revisit::Check(score,alternative,before,forward,backward,std::min(fw,rw),
                                       std::min(fc,rc),std::max(fb,rb));
    LOG(INFO)<<"Wide holdout "<<a<<" "<<b<<" fits "<<fits.size()<<" runner "<<alternative
             <<" forward "<<forward<<" reverse "<<backward<<" width_m "<<fw<<" "<<rw
             <<" core_fraction "<<fc<<" "<<rc<<" bias_m "<<fb<<" "<<rb;
    const Vec3d corr=best.translation()-prior.translation();
    const Vec3d omega=best.so3().log();
    const char* reason = invalid ? invalid :
        !(corr.norm()<.055*span) ? "translation" : !(omega.head<2>().norm()<.16) ? "tilt" :
        !(std::abs(omega.z())<.52) ? "yaw" : nullptr;
    const bool accept = reason == nullptr;
    // Integrate smoothly rotated increments, then spread the remaining
    // translation by distance. Never move stationary poses relative to one another.
    std::vector<Vec3d> pos(n),angle(n);
    std::vector<double> u(n);
    for (int i=0;i<n;++i) {
        u[i]=std::clamp((s[i]-s[a])/span,0.,1.);
        angle[i]=u[i]*omega;
    }
    const bool local_tilt=accept && InteriorGravity(frames,a,b,raw_pose,s,angle);
    const auto before_yaw=angle;
    auto integrate=[&]() -> Vec3d {
        pos[0]=x[0];
        for (int i=1;i<n;++i)
            pos[i]=pos[i-1]+SO3::exp(.5*(angle[i-1]+angle[i]))*(x[i]-x[i-1]);
        return x[b]+corr-pos[b];
    };
    Vec3d residual=integrate();
    if (accept && RedistributeYaw(frames,a,b,x,u,angle,x[b]+corr)) {
        const Vec3d trial=integrate();
        const bool improve=trial.norm()<residual.norm();
        LOG(INFO)<<"Gap yaw: uniform_m "<<residual.norm()<<" trial_m "<<trial.norm()<<" used "<<improve;
        if (improve) residual=trial;
        else {
            angle=before_yaw;
            residual=integrate();
        }
    }
    const bool applied=accept && residual.norm()<=.065*span;
    LOG(INFO)<<"Wide revisit: "<<a<<" "<<b<<" pillars "<<p.walls.size()<<" "<<q.walls.size()
             <<" vote "<<seeds[0].votes<<" fit "<<score<<" test "<<before<<" -> "<<after
             <<" delta "<<corr.transpose()<<" rot "<<omega.transpose()<<" accepted "<<applied;
    if (accept) reason = applied ? "accepted" : "strain";
    LOG(INFO) << "Wide decision " << a << " " << b << " " << reason << " span_m " << span
              << " prior_dz_m " << prior.translation().z() << " measured_dz_m " << best.translation().z()
              << " integrated_residual_m " << residual.transpose();
    if (!applied) return false;
    LOG(INFO)<<"Wide interior gravity "<<local_tilt;
    if (local_tilt && after>.35 && std::abs(omega.z())<.05)
        FitTravelPitch(a,b,s,u,pos,angle,residual);
    if (!local_tilt && !raw_pose && std::abs(residual.z())>.002*span)
        FitInteriorTilt(frames,a,b,u,pos,angle,residual);
    for (int i=0;i<n;++i)
        output.emplace_back(SO3::exp(angle[i])*(raw_pose ? frames[i]->GetLIOPose() : frames[i]->GetOptPose()).so3(), pos[i]+u[i]*residual);
    return true;
}
// A confirmed view reset breaks the odometry chain.  Never integrate the
// jump or smear endpoint drift across it.  A repeated traversal can reuse
// a previous deformation only from its verified anchor, and only while the
// *whole* raw 6-DoF path matches that continuous section in order.  Apply
// the correction field, not the reference poses: retain local differences.
static bool Transport(const Frames &frames, size_t first, size_t end, size_t anchor,
                      const std::vector<SE3> &saved, std::vector<SE3> &part) {
    size_t stop=anchor+1;
    while (stop<first && frames[stop]->view_origin_<0) ++stop;
    if (stop-anchor<2 || end-first<2) return false;
    size_t cursor=anchor;
    double last=0.;
    for (size_t i=first;i<end;++i) {
        const SE3 here=frames[i]->GetLIOPose();
        double best=1., along=0.;
        size_t edge=cursor;
        // Bounded forward search, with no skipping across crossings or
        // floors. Interpolate between neighboring keyframes, including turns.
        for (size_t j=cursor; j+1<stop && j<cursor+6; ++j) {
            const SE3 r=frames[j]->GetLIOPose(), t=frames[j+1]->GetLIOPose();
            const Vec3d dp=t.translation()-r.translation(), dx=here.translation()-r.translation();
            const Vec3d dr=(r.so3().inverse()*t.so3()).log(), dw=(r.so3().inverse()*here.so3()).log();
            const double u=std::clamp((dp.dot(dx)+dr.dot(dw))/std::max(1e-9,dp.squaredNorm()+dr.squaredNorm()),
                                      j==cursor ? last : 0., 1.);
            const double cost=(dx-u*dp).squaredNorm()/.36 + (dw-u*dr).squaredNorm()/.0225;
            if (cost<best) {best=cost; edge=j; along=u;}
        }
        if (best>=1.) return false;
        cursor=edge;
        last=along;
        const SE3 a=saved[edge]*frames[edge]->GetLIOPose().inverse();
        const SE3 b=saved[edge+1]*frames[edge+1]->GetLIOPose().inverse();
        const SO3 rot=a.so3()*SO3::exp(along*(a.so3().inverse()*b.so3()).log());
        part.emplace_back(rot*here.so3(),(1.-along)*(a*here.translation())+along*(b*here.translation()));
    }
    return true;
}

static bool SegmentRevisits(const Frames &frames, std::vector<SE3> &output) {
    output.reserve(frames.size());
    for (size_t first=0, end; first<frames.size(); first=end) {
        end=first+1;
        while (end<frames.size() && frames[end]->view_origin_<0) ++end;
        const int anchor=frames[first]->view_origin_;
        std::vector<SE3> part;
        const bool valid=anchor>=0 && size_t(anchor)<first;
        const bool transported=valid && Transport(frames,first,end,anchor,output,part);
        bool fitted=false;
        if (!transported) {
            part.clear(); // never keep a partial correspondence
            const Frames block(frames.begin()+first,frames.begin()+end);
            // No continuous optimised trajectory spans a confirmed reset. Allow a
            // locally observed loop on a clean section too. TryWide still requires
            // independent cloud support, gain, bounded rotation and strain.
            const double gaps=block.back()->lidar_gap_seconds_-block.front()->lidar_gap_seconds_;
            const double dt=block.back()->GetState().timestamp_-block.front()->GetState().timestamp_;
            fitted=dt>0. && gaps>=0. && gaps<.15*dt && TryWide(block,part,true);
            if (!fitted) for (const auto &f:block) part.push_back(f->GetLIOPose());
            if (valid) {
                const SE3 correction=output[anchor]*frames[anchor]->GetLIOPose().inverse();
                for (auto &pose:part) pose=correction*pose;
            }
        }
        LOG(INFO)<<"Revisit segment "<<first<<" "<<end<<" anchor "<<anchor
                 <<" transported "<<transported<<" independent_fit "<<fitted;
        output.insert(output.end(),part.begin(),part.end());
    }
    return true;
}

// Called only after the independent re-entry proof and anchor agreement.
// The suffix never enters the live optimizer. A save transaction restores the
// live poses even on success, keeping repeated exports independent.
bool LoopClosing::RefineRecoveredExport(const std::vector<Keyframe::Ptr>& frames, size_t split) const {
    if (!split || split>=frames.size() || !sparse_corrections_ || options_.with_height_ ||
        !std::getenv("LF_EXPERIMENT_VERIFIED_REVISITS") || !std::getenv("LF_EXPERIMENT_GAP_COAST"))
        return false;
    const double coast=frames.back()->imu_coast_seconds_-frames.front()->imu_coast_seconds_;
    const double elapsed=frames.back()->GetState().timestamp_-frames.front()->GetState().timestamp_;
    const double gaps=frames.back()->lidar_gap_seconds_-frames.front()->lidar_gap_seconds_;
    if (!(coast>5. && elapsed>0. && gaps>=0. && gaps<.15*elapsed) ||
        std::any_of(frames.begin(),frames.end(),[](const auto &f){return f->view_origin_>=0;})) return false;
    std::vector<SE3> fit;
    if (!TryWide(frames,fit,true,split) || fit.size()!=frames.size()) return false;
    for (const auto &pose:fit) if (!pose.matrix().allFinite()) return false;
    const SE3 raw=frames[split-1]->GetLIOPose().inverse()*frames[split]->GetLIOPose();
    const SE3 delta=raw.inverse()*(fit[split-1].inverse()*fit[split]);
    const double shift=delta.translation().norm(), turn=delta.so3().log().norm();
    const bool safe=shift<=.25 && turn<=.05;
    LOG(INFO)<<"RecoveryLayer export seam "<<split<<" shift_m "<<shift<<" turn_rad "<<turn<<" accepted "<<safe;
    if (!safe) return false;
    for (size_t i=0;i<frames.size();++i) frames[i]->SetOptPose(fit[i]);
    return true;
}

bool WideRevisit(const Frames &frames,std::vector<SE3> &output) {
    if (frames.size()<40) return false;
    if (std::any_of(frames.begin(),frames.end(),[](const auto &f){return f->view_origin_>=0;}))
        return SegmentRevisits(frames,output);
    const double coast=frames.back()->imu_coast_seconds_-frames.front()->imu_coast_seconds_;
    const double elapsed=frames.back()->GetState().timestamp_-frames.front()->GetState().timestamp_;
    const double gaps=frames.back()->lidar_gap_seconds_-frames.front()->lidar_gap_seconds_;
    // Raw odometry is a useful alternative only while scans remain sufficiently continuous.
    LOG(INFO)<<"Wide coast "<<coast<<" lidar gaps "<<gaps<<" elapsed "<<elapsed;
    if (coast>5. && elapsed>0. && gaps>=0. && gaps<.15*elapsed && TryWide(frames,output,true)) return true;
    return TryWide(frames,output,false);
}

bool BridgeRevisits(const Frames &frames, size_t last, std::vector<SE3> &output, std::vector<std::pair<size_t,size_t>>& anchors) {
    const int n=frames.size();
    std::vector<double> s(n);
    std::vector<Vec3d> x;
    for (int i=0;i<n;++i) {
        x.push_back(frames[i]->GetOptPose().translation());
        if (!x.back().allFinite()) return false;
        if (i) s[i]=s[i-1]+(x[i]-x[i-1]).norm();
    }
    struct Anchor {int a,b; SE3 adjust;};
    std::vector<Anchor> candidates;
    BackgroundBudget budget;
    int attempts=0;
    for (int b=n-1, prev=n; b>int(last)+9 && n-b<=250; --b) {
        if (prev<n && s[prev]-s[b]<5.) continue;
        int a=-1;
        double d=18.;
        for(int i=0;i<int(last) && s[b]-s[i]>180.;++i) {
            const double xy=(x[b]-x[i]).head<2>().norm();
            if(xy<d) {d=xy;a=i;}
        }
        if(a<0 || std::abs(x[b].z()-x[a].z())<1.6) continue;
        if(++attempts>42) break;
        prev=b;
        const auto p=Sample(frames,a),q=Sample(frames,b);
        LOG(INFO)<<"Bridge pair "<<a<<" "<<b<<" s "<<s[b]-s[last]<<" centers "<<x[a].transpose()<<" / "<<x[b].transpose()
                 <<" walls "<<p.walls.size()<<" "<<q.walls.size();
        if(p.walls.size()<15 || q.walls.size()<15) continue;
        Tree fit,back,valid,reverse;
        fit.setInputCloud(p.fit); back.setInputCloud(q.fit);
        valid.setInputCloud(p.test); reverse.setInputCloud(q.test);
        const auto seeds=Vote(p.walls,q.walls);
        double score=0.;
        SE3 best;
        int picked=-3;
        for(int i=-2;i<std::min<int>(8,seeds.size());++i){
            budget.Checkpoint();
            SE3 t;
            if(i==-2){
                if(candidates.empty()) continue;
                t=candidates.back().adjust;
                t.translation()=t*x[b]-x[a];
            } else if(i<0){t.translation()=x[b]-x[a];t.translation().z()=0.;}
            else {if(seeds[i].votes<20) continue;t=seeds[i].transform;}
            if(!Fit(fit,q.fit,t,true)) continue;
            const double trial=std::min(Support(fit,q.fit,t),Support(back,p.fit,t.inverse()));
            if(trial>score){score=trial;best=t;picked=i;}
        }
        if(score==0.) { LOG(INFO)<<"Bridge no match "<<a<<" "<<b;continue;}
        const double after=std::min(Support(valid,q.test,best),Support(reverse,p.test,best.inverse()));
        const SE3 prior(SO3(),x[b]-x[a]);
        const double before=std::min(Support(valid,q.test,prior),Support(reverse,p.test,prior.inverse()));
        const Vec3d delta=best.translation()-prior.translation(), omega=best.so3().log();
        LOG(INFO)<<"Bridge match "<<a<<" "<<b<<" support "<<before<<" "<<score<<" "<<after
                 <<" delta "<<delta.transpose()<<" rot "<<omega.transpose()<<" seed "<<picked;
        if(score<.12 || after<.12 || std::sqrt(score*after)<.145 || after<before+.12 || omega.head<2>().norm()>.16 ||
           std::abs(omega.z())>.35 || delta.norm()>.055*(s[b]-s[a])) continue;
        candidates.push_back({a,b,SE3(best.so3(),x[a]+best.translation()-best.so3()*x[b])});
    }
    std::vector<Anchor> matches;
    for (const auto& v:candidates) {
        for (const auto& w:candidates) {
            const double dist=std::abs(s[v.b]-s[w.b]);
            if (dist<12. || dist>65. || std::abs(s[v.a]-s[w.a])<10.) continue;
            const Vec3d mid=.5*(x[v.b]+x[w.b]);
            if ((v.adjust*mid-w.adjust*mid).norm()>.25+.035*dist ||
                (v.adjust.so3().inverse()*w.adjust.so3()).log().norm()>.025+.001*dist) continue;
            LOG(INFO)<<"Bridge consistent "<<v.b<<" "<<w.b;
            matches.push_back(v);
            break;
        }
    }
    if(matches.size()<3 || s[matches.front().b]-s[matches.back().b]<32.) return false;
    // Grow a confirmed chain only when two distinct local patch fits
    // agree and the change from the nearest established anchor is bounded.
    std::vector<Anchor> extra;
    for (const auto& v:candidates) {
        if (v.b>=matches.back().b) continue;
        const auto& ref=matches.back();
        const double gap=s[ref.b]-s[v.b];
        const Vec3d center=.5*(x[ref.b]+x[v.b]);
        if(gap>100. || (ref.adjust*center-v.adjust*center).norm()>.3+.06*gap ||
           (ref.adjust.so3().inverse()*v.adjust.so3()).log().norm()>.03+.0015*gap) continue;
        for (const auto& w:candidates) {
            double dist=std::abs(s[v.b]-s[w.b]);
            if (dist<5. || dist>20. || std::abs(s[v.a]-s[w.a])<1.5) continue;
            const Vec3d mid=.5*(x[v.b]+x[w.b]);
            if ((v.adjust*mid-w.adjust*mid).norm()>.10+.03*dist ||
                (v.adjust.so3().inverse()*w.adjust.so3()).log().norm()>.012+.0012*dist) continue;
            LOG(INFO)<<"Bridge extra "<<v.b<<" "<<w.b;
            extra.push_back(v);
            break;
        }
    }
    matches.insert(matches.end(),extra.begin(),extra.end());
    std::reverse(matches.begin(),matches.end());
    int l=last;
    SE3 from;
    output.reserve(n);
    for(int i=0;i<=l;++i) output.push_back(frames[i]->GetOptPose());
    for(const auto& v:matches) {
        anchors.emplace_back(v.a,v.b);
        const double length=s[v.b]-s[l];
        if (!(length>1e-6)) return false;
        const Vec3d omega=(from.so3().inverse()*v.adjust.so3()).log();
        // Interior rotation offsets vanish at the measured anchors. Use the
        // lever arm of each step to minimize non-rigid translation strain.
        Vec3d correction;
        auto fit = [&](double damping) {
            std::array<Vec3d,3> offset{Vec3d::Zero(),Vec3d::Zero(),Vec3d::Zero()};
            auto rotation=[&](double u) {
                Vec3d extra=Vec3d::Zero();
                for(int j=0;j<3;++j) extra+=offset[j]*std::sin((j+1)*M_PI*u);
                return SO3::exp(extra)*from.so3()*SO3::exp(u*omega);
            };
            Vec3d pos;
            for(int iter=0;iter<3;++iter) {
                std::array<Mat3d,3> jac{Mat3d::Zero(),Mat3d::Zero(),Mat3d::Zero()};
                pos=from*x[l];
                for(int i=l+1;i<=v.b;++i) {
                    const double mid=(.5*(s[i-1]+s[i])-s[l])/length;
                    const Vec3d step=rotation(mid)*(x[i]-x[i-1]);
                    pos+=step;
                    if(iter==2) output.emplace_back(rotation((s[i]-s[l])/length)*frames[i]->GetOptPose().so3(),pos);
                    else for(int j=0;j<3;++j) jac[j]-=SO3::hat(step)*std::sin((j+1)*M_PI*mid)/(j+1);
                }
                if(iter==2) break;
                Mat3d normal=damping*Mat3d::Identity();
                for(const auto& m:jac) normal+=m*m.transpose();
                const Vec3d solve=normal.ldlt().solve(v.adjust*x[v.b]-pos);
                for(int j=0;j<3;++j) {
                    offset[j]+=jac[j].transpose()*solve/(j+1);
                    if(!offset[j].allFinite() || offset[j].norm()>.09) {
                        return false;
                    }
                }
            }
            correction=v.adjust*x[v.b]-pos;
            return correction.allFinite() && correction.norm() <= .065*length;
        };
        // Retry only from the last accepted anchor. Each fit must satisfy
        // the same rotation and fractional translation bounds.
        bool fitted=false;
        for (double damping : {225., 400., 900.}) {
            output.resize(l+1);
            if (fit(damping)) { fitted=true; break; }
        }
        if (!fitted) return false;
        for(int i=l+1;i<=v.b;++i) output[i].translation()+=correction*((s[i]-s[l])/length);
        l=v.b;
        from=v.adjust;
    }
    for(int i=l+1;i<n;++i) output.push_back(from*frames[i]->GetOptPose());
    return true;
}
}
