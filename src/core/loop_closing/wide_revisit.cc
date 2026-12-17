// Save-time search for a long revisit outside the local registration basin.
// Estimate a rigid transform from scene structure. No assumption that the
// platform starts and stops at the same position, orientation or altitude.
#include "common/keyframe.h"
#include "utils/pointcloud_utils.h"
#include <pcl/kdtree/kdtree_flann.h>
#include <Eigen/SVD>
#include <Eigen/Cholesky>
#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <set>

#include "core/background_budget.h"

namespace lightning {
namespace {
using Frames = std::vector<Keyframe::Ptr>;
using Grid = std::set<std::pair<int,int>>;
using Tree = pcl::KdTreeFLANN<PointType>;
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
Patch Sample(const Frames &frames, int center) {
    CloudPtr raw[2] = {CloudPtr(new PointCloudType), CloudPtr(new PointCloudType)};
    const Vec3d origin = frames[center]->GetOptPose().translation();
    for (int i = std::max(0, center - 9); i <= std::min(int(frames.size())-1, center + 9); ++i) {
        const auto cloud = frames[i]->GetCloud();
        if (!cloud) continue;
        const auto state = frames[i]->GetState();
        const auto world = frames[i]->GetOptPose() * SE3(state.offset_R_lidar_,state.offset_t_lidar_);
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
bool Fit(const Tree &tree, const CloudPtr &src, SE3 &t) {
    std::vector<int> ids(1);
    std::vector<float> dist(1);
    for (int iter=0;iter<36;++iter) {
        const double radius=iter<8?1.6:(iter<18?.85:.48);
        Mat3d cross=Mat3d::Zero();
        Vec3d a=Vec3d::Zero(), b=Vec3d::Zero();
        double sum=0.;
        for (size_t k=0;k<src->size();k+=2) {
            const Vec3d q=t*XYZ((*src)[k]);
            if (!tree.nearestKSearch(Point(q),1,ids,dist) || dist[0]>radius*radius) continue;
            const Vec3d p=XYZ((*tree.getInputCloud())[ids[0]]);
            const double w=1./(1.+dist[0]*4./(radius*radius));
            a+=w*p; b+=w*q; cross.noalias()+=w*p*q.transpose(); sum+=w;
        }
        if (sum<70.) return false;
        a/=sum; b/=sum;
        Eigen::JacobiSVD<Mat3d> svd(cross-sum*a*b.transpose(),Eigen::ComputeFullU|Eigen::ComputeFullV);
        if (svd.singularValues()[1]<sum) return false;
        Mat3d R=svd.matrixU()*svd.matrixV().transpose();
        if (R.determinant()<0.) return false;
        SE3 delta(SO3(R),a-R*b);
        t=delta*t;
        if (iter>=18 && delta.log().norm()<.0002) break;
    }
    return t.matrix().allFinite();
}
double Support(const Tree &tree,const CloudPtr &src,const SE3 &t) {
    std::vector<int> ids(1);
    std::vector<float> dist(1);
    size_t total=0, inliers=0, high=0, walls=0;
    Grid cells;
    for (const auto &p : *src) {
        ++total;
        high+=p.z>.35;
        if (!tree.nearestKSearch(Point(t*XYZ(p)),1,ids,dist) || dist[0]>.32*.32) continue;
        ++inliers;
        if (p.z>.35) {
            ++walls;
            cells.emplace(std::floor(p.x/3),std::floor(p.y/3));
        }
    }
    if (high<100 || cells.size()<8 || walls<80) return 0.;
    return std::min(double(inliers)/total,double(walls)/high);
}
// A long IMU outage during a turn can invalidate the assumption of
// uniform yaw drift. Assign more variance to unobserved heading changes.
// Only use this model after a separate, validated 3D registration.
bool RedistributeYaw(const Frames &f, int a, int b, const std::vector<Vec3d> &x,
                     const std::vector<double> &u, std::vector<Vec3d> &angle,
                     const Vec3d &target) {
    const double yaw=angle[b].z();
    if (std::abs(yaw)<.1 || f[b]->imu_coast_seconds_-f[a]->imu_coast_seconds_<5.) return false;
    std::vector<double> weight(f.size(),0.);
    double sum=0.;
    for (int i=a+1;i<=b;++i) {
        const double dt=f[i]->GetState().timestamp_-f[i-1]->GetState().timestamp_;
        const double missing=f[i]->imu_coast_seconds_-f[i-1]->imu_coast_seconds_;
        if (!(dt>0.) || !(missing>=0.)) return false;
        if (u[i]<=u[i-1]) continue;
        const double turn=std::abs((f[i-1]->GetLIOPose().so3().inverse()*f[i]->GetLIOPose().so3()).log().z());
        weight[i]=(.02+turn)*std::min(1.,missing/dt);
        sum+=weight[i];
    }
    if (!(sum>.05)) return false;
    auto trial=angle;
    for (int i=a+1;i<=b;++i) {
        weight[i]=(weight[i]/sum+.1*(u[i]-u[i-1]))/1.1;
        trial[i].z()=trial[i-1].z()+yaw*weight[i];
    }
    // One damped least-squares step. Center lever arms so the total
    // heading change stays fixed. Pitch/roll remain distance-weighted.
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

bool WideRevisit(const Frames &frames,std::vector<SE3> &output) {
    const int n=frames.size();
    if (n<40) return false;
    std::vector<double> s(n,0.);
    std::vector<Vec3d> x;
    for (int i=0;i<n;++i) {
        const auto t=frames[i]->GetOptPose();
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
    if (a<0) return false;
    const auto p=Sample(frames,a), q=Sample(frames,b);
    if (p.walls.size()<30 || q.walls.size()<30) return false;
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
    // Score both directions on training data. Reserve odd scans exclusively
    // for validation of the selected transform, never for model selection.
    BackgroundBudget budget;
    for (size_t i=0;i<10;++i) {
        budget.Checkpoint();
        auto t=seeds[i].transform;
        if (seeds[i].votes<25 || !Fit(fit,q.fit,t)) continue;
        const double trial=std::min(Support(fit,q.fit,t),Support(back,p.fit,t.inverse()));
        if (trial>score) {score=trial;best=t;}
    }
    budget.Checkpoint();
    if (score==0.) {LOG(INFO)<<"Wide revisit: no fit "<<a<<" "<<b;return false;}
    const double after=check(valid,reverse,p,q,best);
    const Vec3d corr=best.translation()-prior.translation();
    const Vec3d omega=best.so3().log();
    const bool accept=after>.29 && after>before+.14 && corr.norm()<.055*span &&
                      omega.head<2>().norm()<.16 && std::abs(omega.z())<.52;
    // Integrate smoothly rotated increments, then spread the remaining
    // translation by distance. Never move stationary poses relative to one another.
    std::vector<Vec3d> pos(n),angle(n);
    std::vector<double> u(n);
    for (int i=0;i<n;++i) {
        u[i]=std::clamp((s[i]-s[a])/span,0.,1.);
        angle[i]=u[i]*omega;
    }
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
            for (int i=0;i<n;++i) angle[i]=u[i]*omega;
            residual=integrate();
        }
    }
    const bool applied=accept && residual.norm()<=.065*span;
    LOG(INFO)<<"Wide revisit: "<<a<<" "<<b<<" pillars "<<p.walls.size()<<" "<<q.walls.size()
             <<" vote "<<seeds[0].votes<<" fit "<<score<<" test "<<before<<" -> "<<after
             <<" delta "<<corr.transpose()<<" rot "<<omega.transpose()<<" accepted "<<applied;
    if (!applied) return false;
    for (int i=0;i<n;++i)
        output.emplace_back(SO3::exp(angle[i])*frames[i]->GetOptPose().so3(), pos[i]+u[i]*residual);
    return true;
}
} // namespace lightning

