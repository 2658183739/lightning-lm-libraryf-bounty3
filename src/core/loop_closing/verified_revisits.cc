#include "core/loop_closing/loop_closing.h"

#include "revisit_support.h"
#include "facade_tracks.h"
#include "planar_revisits.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include "core/miao/core/graph/base_unary_edge.h"
#include <map>
#include <memory>
#include <utility>
#include <vector>

#include <Eigen/Eigenvalues>
#include <Eigen/SparseCholesky>
#include <pcl/kdtree/kdtree_flann.h>

#include "core/graph/base_binary_edge.h"
#include "core/opti_algo/algo_select.h"
#include "core/robust_kernel/cauchy.h"
#include "utils/pointcloud_utils.h"

namespace lightning {
namespace {

constexpr double kSampleSize = 0.48;
constexpr double kCellSize = 2.0;
constexpr double kRobustScale = 0.18;
constexpr double kPairInformation = 160.0;
constexpr size_t kSamplesPerCell = 6;
using Cell = std::array<int, 3>;
using Vertices = std::vector<std::shared_ptr<miao::VertexSE3>>;

Vec3d Xyz(const PointType& point) { return point.getVector3fMap().cast<double>(); }

struct Surface {
    Vec3d center;
    Vec3d normal;
    double variance = 0.;
};

class ScanGeometry {
   public:
    explicit ScanGeometry(Keyframe& frame) {
        const auto cloud = frame.GetCloud();
        if (!cloud) return;
        const auto state = frame.GetState();
        const SE3 body_from_lidar(state.offset_R_lidar_, state.offset_t_lidar_);
        CloudPtr transformed(new PointCloudType);
        transformed->reserve(cloud->size());
        for (const auto& input : *cloud) {
            const Vec3d point = Xyz(input);
            if (!point.allFinite() || point.squaredNorm() < 4.0 || point.squaredNorm() > 2025.0) continue;
            PointType output = input;
            output.getVector3fMap() = (body_from_lidar * point).cast<float>();
            transformed->push_back(output);
        }
        points = VoxelGrid(transformed, kSampleSize);
        if (points->size() < 10) return;
        tree.setInputCloud(points);
        surface_index.assign(points->size(), -1);
        std::vector<int> ids(10);
        std::vector<float> distances(10);
        for (size_t i = 0; i < points->size(); ++i) {
            const int found = tree.nearestKSearch((*points)[i], 10, ids, distances);
            const int count = std::upper_bound(distances.begin(), distances.begin() + found, 2.25f) - distances.begin();
            if (count < 6) continue;
            Vec3d center = Vec3d::Zero();
            for (int j = 0; j < count; ++j) center += Xyz((*points)[ids[j]]);
            center /= count;
            Mat3d covariance = Mat3d::Zero();
            for (int j = 0; j < count; ++j) {
                const Vec3d offset = Xyz((*points)[ids[j]]) - center;
                covariance.noalias() += offset * offset.transpose();
            }
            Eigen::SelfAdjointEigenSolver<Mat3d> solver(covariance / count);
            const Vec3d values = solver.eigenvalues();
            if (values[1] < 0.025 || values[0] > 0.0016 || values[0] > 0.025 * values.sum()) continue;
            surface_index[i] = surfaces.size();
            // First-order variance of the least certain component of the plane normal.
            const double gap = values[1] - values[0];
            const double variance = std::max(0., values[0]) * values[1] / (count * gap * gap);
            surfaces.push_back({center, solver.eigenvectors().col(0), variance});
        }
    }

    const Surface* GetSurface(size_t i) const {
        if (surface_index.empty() || surface_index[i] < 0) return nullptr;
        return &surfaces[surface_index[i]];
    }

    CloudPtr points;
    pcl::KdTreeFLANN<PointType> tree;
    std::vector<int> surface_index;
    std::vector<Surface> surfaces;
};

struct Observation {
    Vec3d point;
    Surface plane;
    double squared_distance;
    Vec3d source_normal;
    Vec3d reverse_point;
    Surface reverse_plane;
};

using Cells = std::map<Cell, std::vector<Observation>>;

Cells Match(const ScanGeometry& target, const ScanGeometry& source, const SE3& target_from_source) {
    Cells cells;
    if (target.surfaces.empty() || source.surfaces.empty()) return cells;
    std::vector<int> ids(3);
    std::vector<float> distances(3);
    for (size_t k = 0; k < source.points->size(); ++k) {
        const Vec3d point = Xyz((*source.points)[k]);
        const Vec3d projected = target_from_source * point;
        PointType query{};
        query.getVector3fMap() = projected.cast<float>();
        const Surface* source_surface = source.GetSurface(k);
        const int found = target.tree.nearestKSearch(query, 3, ids, distances);
        for (int j = 0; j < found && distances[j] < 1.21; ++j) {
            const Surface* plane = target.GetSurface(ids[j]);
            if (!plane || std::abs(plane->normal.dot(projected - plane->center)) > 0.65) continue;
            Vec3d source_normal = Vec3d::Zero();
            if (source_surface) {
                const double agreement = plane->normal.dot(target_from_source.so3() * source_surface->normal);
                if (std::abs(agreement) < 0.866) continue;
                if (std::abs(agreement) >= 0.985) source_normal = std::copysign(1.0, agreement) * source_surface->normal;
            }
            Vec3d reverse_point = Vec3d::Zero();
            Surface reverse_plane{Vec3d::Zero(), Vec3d::Zero()};
            if (!source_normal.isZero()) {
                const Vec3d neighbor = Xyz((*target.points)[ids[j]]);
                reverse_point = neighbor - plane->normal.dot(neighbor - plane->center) * plane->normal;
                reverse_plane = {source_surface->center, source_normal, source_surface->variance};
            }
            const Cell cell = {static_cast<int>(std::floor(projected.x() / kCellSize)),
                               static_cast<int>(std::floor(projected.y() / kCellSize)),
                               static_cast<int>(std::floor(projected.z() / kCellSize))};
            cells[cell].push_back({point, *plane, distances[j], source_normal, reverse_point, reverse_plane});
            break;
        }
    }
    for (auto iter = cells.begin(); iter != cells.end();) {
        auto& samples = iter->second;
        if (samples.size() < 2) {
            iter = cells.erase(iter);
            continue;
        }
        if (samples.size() > kSamplesPerCell) {
            const auto compare = [](const auto& a, const auto& b) { return a.squared_distance < b.squared_distance; };
            std::partial_sort(samples.begin(), samples.begin() + kSamplesPerCell, samples.end(), compare);
            samples.resize(kSamplesPerCell);
        }
        ++iter;
    }
    return cells;
}

class SurfaceEdge : public miao::BaseBinaryEdge<1, double, miao::VertexSE3, miao::VertexSE3> {
   public:
    explicit SurfaceEdge(const Observation& sample) : point_(sample.point), normal_(sample.plane.normal), center_(sample.plane.center) {}

    void ComputeError() override {
        const Vec3d query = Target().inverse() * (Source() * point_);
        error_[0] = normal_.dot(query - center_);
    }

    void LinearizeOplus() override {
        const Vec3d query = Target().inverse() * (Source() * point_);
        const Eigen::RowVector3d world_normal = (Target().so3() * normal_).transpose();
        jacobian_oplus_xi_.head<3>() = -world_normal;
        jacobian_oplus_xi_.tail<3>() = normal_.transpose() * SO3::hat(query);
        jacobian_oplus_xj_.head<3>() = world_normal;
        jacobian_oplus_xj_.tail<3>() = -world_normal * Source().rotationMatrix() * SO3::hat(point_);
    }

    double Score() {
        ComputeError();
        const double scaled = error_[0] / kRobustScale;
        return std::log1p(scaled * scaled);
    }

   private:
    const SE3& Target() const { return static_cast<const miao::VertexSE3*>(vertices_[0])->Estimate(); }
    const SE3& Source() const { return static_cast<const miao::VertexSE3*>(vertices_[1])->Estimate(); }
    Vec3d point_, normal_, center_;
};

class NormalEdge : public miao::BaseBinaryEdge<3, Vec3d, miao::VertexSE3, miao::VertexSE3> {
   public:
    explicit NormalEdge(const Observation& sample) : target_(sample.plane.normal), source_(sample.source_normal) {}

    void ComputeError() override { error_ = (Target() * target_).cross(Source() * source_); }

    void LinearizeOplus() override {
        const auto& target = Target();
        const auto& source = Source();
        jacobian_oplus_xi_.leftCols<3>().setZero();
        jacobian_oplus_xj_.leftCols<3>().setZero();
        jacobian_oplus_xi_.rightCols<3>() = SO3::hat(source * source_) * target.matrix() * SO3::hat(target_);
        jacobian_oplus_xj_.rightCols<3>() = -SO3::hat(target * target_) * source.matrix() * SO3::hat(source_);
    }

   private:
    const SO3& Target() const { return static_cast<const miao::VertexSE3*>(vertices_[0])->Estimate().so3(); }
    const SO3& Source() const { return static_cast<const miao::VertexSE3*>(vertices_[1])->Estimate().so3(); }
    Vec3d target_;
    Vec3d source_;
};

void AddPoseEdge(miao::Optimizer& graph, const Vertices& vertices, size_t a, size_t b, const SE3& measurement,
                 const Mat6d& information, const std::shared_ptr<miao::RobustKernel>& kernel = nullptr) {
    auto edge = std::make_shared<miao::EdgeSE3>();
    edge->SetVertex(0, vertices[a]);
    edge->SetVertex(1, vertices[b]);
    edge->SetMeasurement(measurement);
    edge->SetInformation(information);
    edge->SetRobustKernel(kernel);
    graph.AddEdge(edge);
}

struct ValidationSample {
    std::shared_ptr<SurfaceEdge> edge;
    double weight;
    bool horizontal_surface;
    size_t revisit_segment;
};

struct ValidationCost {
    std::array<double, 2> error{}, weight{};
};

struct HeightObservation {
    size_t a;
    size_t b;
    double difference;
    double weight;
};

bool SolveHeightDrift(size_t count, const std::vector<HeightObservation>& observations, Eigen::VectorXd& shifts, bool warm=false) {
    shifts = Eigen::VectorXd::Zero(count);
    if (observations.empty()) return false;
    std::vector<Eigen::Triplet<double>> entries;
    entries.reserve(4 * (observations.size() + 2 * count));
    for (int iteration = 0; iteration != 8; ++iteration) {
        entries.clear();
        Eigen::VectorXd rhs = Eigen::VectorXd::Zero(count);
        const auto add = [&](size_t a, size_t b, double difference, double weight) {
            entries.emplace_back(a, a, weight);
            entries.emplace_back(b, b, weight);
            entries.emplace_back(a, b, -weight);
            entries.emplace_back(b, a, -weight);
            rhs[a] -= weight * difference;
            rhs[b] += weight * difference;
        };
        entries.emplace_back(0, 0, 1000000.0);
        for (size_t i = 1; i < count; ++i) {
            add(i - 1, i, 0.0, 900.0);
            if (i > 1) add(i - 2, i, 0.0, 220.0);
        }
        for (const auto& observation : observations) {
            const double residual = shifts[observation.b] - shifts[observation.a] - observation.difference;
            const double scaled = warm && iteration<2 ? 0. : residual / kRobustScale;
            add(observation.a, observation.b, observation.difference, observation.weight / (1.0 + scaled * scaled));
        }
        Eigen::SparseMatrix<double> system(count, count);
        system.setFromTriplets(entries.begin(), entries.end());
        Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver(system);
        if (solver.info() != Eigen::Success) return false;
        const Eigen::VectorXd next = solver.solve(rhs);
        if (solver.info() != Eigen::Success || !next.allFinite()) return false;
        if ((next - shifts).lpNorm<Eigen::Infinity>() < 1e-4) {
            shifts = next;
            break;
        }
        shifts = next;
    }
    return true;
}

// Estimate vertical drift only between verified revisit anchors. Hold out
// entire reference frames and query frames for the acceptance test.
using PatchGrid = std::map<std::pair<int,int>, std::vector<double>>;
using ZMap = std::map<std::pair<int,int>,double>;
double Mid(std::vector<double>& v) {
    std::sort(v.begin(),v.end());
    return .5*(v[v.size()/2]+v[(v.size()-1)/2]);
}
ZMap Thin(PatchGrid& grid, bool strict=false) {
    ZMap out;
    for(auto& [key,z]:grid) {
        if(z.size()<3) continue;
        const double m=Mid(z);
        const size_t k=(z.size()-1)/10;
        const double r=((z.size()-1)%10)*.1;
        const double span=(1.-r)*(z[z.size()-1-k]-z[k])+r*(z[z.size()-2-k]-z[k+1]);
        if(strict ? span<.12 : z[9*(z.size()-1)/10]-z[k]<.12) out.emplace(key,m);
    }
    return out;
}
void CollectPlane(Keyframe& f, const SE3& pose, PatchGrid& grid, double radius_sq=400.) {
    const auto cloud=f.GetCloud();
    if(!cloud) return;
    const auto state=f.GetState();
    const auto world=pose*SE3(state.offset_R_lidar_,state.offset_t_lidar_);
    for(const auto& p:*cloud) {
        const Vec3d raw=Xyz(p);
        if(!raw.allFinite() || raw.squaredNorm()<4. || raw.squaredNorm()>radius_sq) continue;
        const Vec3d x=world*raw;
        grid[{int(std::floor(x.x()/.6)),int(std::floor(x.y()/.6))}].push_back(x.z());
    }
}
struct Constraint {
    size_t a,b;
    Vec3d u,v;
    double z,w,scale;
};
// Linearized world-frame displacement along the measured normal: [dz,roll,pitch].
Vec3d Jacobian(const Vec3d& offset,const Vec3d& n) {
    const Vec3d r=offset.cross(n);
    return {n.z(),r.x(),r.y()};
}
std::vector<Constraint> Terrain(const std::vector<Keyframe::Ptr>& f,const Vertices& v,
                                 const std::vector<double>& traveled,size_t parity) {
    using Index=std::pair<int,int>;
    std::map<Index,std::vector<std::pair<size_t,double>>> patches;
    std::vector<Constraint> edges;
    for(size_t i=parity;i<v.size();i+=2) {
        PatchGrid grid;
        CollectPlane(*f[i],v[i]->Estimate(),grid,1600.);
        for(auto [key,z]:Thin(grid,true))patches[key].emplace_back(i,z);
    }
    for(const auto& [key,hits]:patches) {
        for(auto [a,z]:hits)for(auto [b,h]:hits) {
            if(traveled[b]-traveled[a]<65. || std::abs(z-h)>.55)continue;
            const Vec3d x((key.first+.5)*.6,(key.second+.5)*.6,z);
            const Vec3d l=x-v[a]->Estimate().translation(), r=x-v[b]->Estimate().translation();
            edges.push_back({a,b,-Jacobian(l,Vec3d::UnitZ()),Jacobian(r,Vec3d::UnitZ()),z-h,660./hits.size(),.07});
        }
    }
    return edges;
}
bool TerrainSolve(const Vertices& v,std::vector<Constraint>& rows,Eigen::VectorXd& x) {
    const size_t n=v.size();
    x=Eigen::VectorXd::Zero(n*3);
    auto reg=[&](size_t a,size_t b,Vec3d u,Vec3d w,double info){
        rows.push_back({a,b,u,w,0.,info,0.});
    };
    for(size_t i=0;i<n;i++){
        for(int k=0;k<3;k++)reg(i,i,Vec3d::Unit(k),Vec3d::Zero(),!i?1e10:(k?700.:2.));
        if(!i)continue;
        const Vec3d step=v[i]->Estimate().translation()-v[i-1]->Estimate().translation();
        const Vec3d J=Jacobian(.5*step,Vec3d::UnitZ());
        reg(i-1,i,-J,2.*Vec3d::UnitX()-J,4500.);
        for(int k=1;k<3;k++)reg(i-1,i,-Vec3d::Unit(k),Vec3d::Unit(k),75000.);
    }
    // Many plane samples share the same pair of keyframes. Accumulate in
    // observation order, keeping just one 3x3 block per directed pair.
    // Map nodes keep stable addresses when more pairs are inserted.
    struct Block {
        double value[3][3]{};
        bool used[3]{};
    };
    std::map<std::pair<size_t,size_t>,Block> blocks;
    std::vector<std::array<Block*,4>> targets;
    targets.reserve(rows.size());
    for(const auto& r:rows)
        targets.push_back({&blocks[{r.a,r.a}], &blocks[{r.a,r.b}],
                           &blocks[{r.b,r.a}], &blocks[{r.b,r.b}]});
    for(int iter=0;iter<6;iter++){
        for(auto& entry:blocks) entry.second=Block{};
        std::vector<Eigen::Triplet<double>> trip;
        trip.reserve(9*blocks.size());
        Eigen::VectorXd rhs=Eigen::VectorXd::Zero(n*3);
        size_t row=0;
        for(const auto& r:rows){
            const auto& dst=targets[row++];
            double e=r.u.dot(x.segment<3>(3*r.a))+r.v.dot(x.segment<3>(3*r.b))-r.z;
            double w=r.w;
            if(r.scale>0.)w/=std::max(1.,std::abs(e)/r.scale);
            for(int j=0;j<6;j++){
                const int a=3*(j<3?r.a:r.b)+j%3;
                const double t=w*(j<3?r.u:r.v)[j%3];
                if(t==0.)continue;
                rhs[a]+=t*r.z;
                for(int side=0;side<2;++side) {
                    auto& block=*dst[(j/3)*2+side];
                    block.used[j%3]=true;
                    const auto& basis=side?r.v:r.u;
                    for(int k=0;k<3;k++) block.value[j%3][k]+=t*basis[k];
                }
            }
        }
        for(const auto& [key,block]:blocks)
            for(int j=0;j<3;j++) if(block.used[j])
                for(int k=0;k<3;k++)
                    trip.emplace_back(3*key.first+j,3*key.second+k,block.value[j][k]);
        Eigen::SparseMatrix<double> H(n*3,n*3);
        H.setFromTriplets(trip.begin(),trip.end());
        Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> solver(H);
        if(solver.info()!=Eigen::Success)return false;
        x=solver.solve(rhs);
        if(solver.info()!=Eigen::Success || !x.allFinite())return false;
    }
    x.head<3>().setZero();
    return true;
}
bool FitStrata(const std::vector<Keyframe::Ptr>& frames, const Vertices& v, size_t last,
               const std::vector<std::pair<size_t,size_t>>& anchors, Eigen::VectorXd& dz, ZMap& check, std::vector<HeightObservation>& test) {
    if(anchors.size()<3) return false;
    size_t lo=v.size(),hi=0;
    for(auto [a,b]:anchors){lo=std::min(lo,b);hi=std::max(hi,b);}
    if(lo<=last || hi>=v.size() || hi-lo<8) return false;
    std::array<ZMap,2> ref;
    for(int k=0;k<2;k++){
        PatchGrid grid;
        for(size_t i=k;i<last;i+=2) {
            bool near=false;
            for(size_t j=lo;j<=hi;j+=4)
                if((v[i]->Estimate().translation()-v[j]->Estimate().translation()).squaredNorm()<625.) {near=true;break;}
            if(near) CollectPlane(*frames[i],v[i]->Estimate(),grid);
        }
        ref[k]=Thin(grid);
    }
    std::vector<HeightObservation> obs;
    for(size_t i=lo;i<=hi;i++){
        PatchGrid grid;
        CollectPlane(*frames[i],v[i]->Estimate(),grid);
        std::vector<double> diff;
        const auto& r=ref[i%2];
        for(const auto& [key,z]:Thin(grid)){
            const auto it=r.find(key);
            if(it!=r.end() && std::abs(it->second-z)<1.2)diff.push_back(it->second-z);
        }
        if(diff.size()<8)continue;
        double m=Mid(diff);
        for(double& d:diff)d=std::abs(d-m);
        double mad=Mid(diff);
        if(mad>.15)continue;
        (i%2?test:obs).push_back({0,i,m,std::min(2400.,50.*diff.size())});
    }
    check=std::move(ref[1]);
    if(obs.size()<5 || test.size()<5)return false;
    for(auto [a,b]:anchors) obs.push_back({0,b,0.,3000.});
    if(!SolveHeightDrift(v.size(),obs,dz,true))return false;
    for(size_t i=0;i<lo;i++)dz[i]=0.;
    for(size_t i=hi+1;i<v.size();i++)dz[i]=0.;
    double pre=0.,post=0.,step=0.;
    for(auto& e:test){pre+=std::abs(e.difference);post+=std::abs(e.difference-dz[e.b]);}
    for(size_t i=lo;i<=hi;i++){
        step=std::max(step,std::abs(dz[i]-dz[i-1]));
    }
    LOG(INFO)<<"Bridge height "<<pre<<" "<<post<<" "<<step;
    return post<.8*pre && step<.15 && dz.lpNorm<Eigen::Infinity>()<1.;
}

std::map<size_t, ValidationCost> ScoreSegments(const std::vector<ValidationSample>& validation) {
    std::map<size_t, ValidationCost> segments;
    for (const auto& sample : validation) {
        const size_t index = sample.horizontal_surface ? 1 : 0;
        auto& cost = segments[sample.revisit_segment];
        cost.error[index] += sample.weight * sample.edge->Score();
        cost.weight[index] += sample.weight;
    }
    return segments;
}

std::array<double, 2> MeanCost(const std::map<size_t, ValidationCost>& segments) {
    ValidationCost total;
    for (const auto& [segment, cost] : segments) {
        for (size_t i = 0; i < total.error.size(); ++i) {
            total.error[i] += cost.error[i];
            total.weight[i] += cost.weight[i];
        }
    }
    for (size_t i = 0; i < total.error.size(); ++i) {
        if (total.weight[i] > 0) total.error[i] /= total.weight[i];
    }
    return total.error;
}

bool PreservesLocalMotion(const Vertices& vertices, const std::vector<SE3>& initial) {
    for (size_t i = 1; i < vertices.size(); ++i) {
        const SE3 before = initial[i - 1].inverse() * initial[i];
        const SE3 after = vertices[i - 1]->Estimate().inverse() * vertices[i]->Estimate();
        const SE3 change = before.inverse() * after;
        if (change.translation().norm() > 0.18 + 0.08 * before.translation().norm() ||
            change.so3().log().norm() > 0.035 + 0.05 * before.so3().log().norm()) { LOG(INFO)<<"Bridge motion "<<i<<" "<<change.translation().norm()<<" "<<change.so3().log().norm()<<" vs "<<before.translation().norm()<<" "<<before.so3().log().norm(); return false; }
    }
    return true;
}

bool PreservesSegments(const std::map<size_t, ValidationCost>& before,
                       const std::map<size_t, ValidationCost>& after) {
    for (const auto& [segment, original] : before) {
        const auto& candidate = after.at(segment);
        for (size_t i = 0; i < original.weight.size(); ++i) {
            // Sparse segments are still included in the overall test.
            if (original.weight[i] < 20.0) continue;
            if (candidate.error[i] > 1.12 * original.error[i] + 0.01 * original.weight[i]) {
                LOG(INFO) << "Bridge segment rejected id=" << segment << " axis=" << i
                          << " before=" << original.error[i] / original.weight[i]
                          << " after=" << candidate.error[i] / original.weight[i];
                return false;
            }
        }
    }
    return true;
}

constexpr double kQuarterTurn = 1.5707963267948966;
constexpr double kMaxWallHeadingError = 0.11;

struct WallHeading {
    size_t keyframe;
    Vec3d normal;
    double heading;
    double weight;
};

// Keep the LIO estimate of vertical in the sensor frame as a soft reference.
// Translation is absent and a rotation about world Z leaves the cost unchanged.
class TiltPrior : public miao::BaseUnaryEdge<3, Vec3d, miao::VertexSE3> {
   public:
    explicit TiltPrior(const SO3& rotation) : up_(rotation.inverse() * Vec3d::UnitZ()) {}
    void ComputeError() override {
        error_ = static_cast<const miao::VertexSE3*>(vertices_[0])->Estimate().so3() * up_ - Vec3d::UnitZ();
    }
    void LinearizeOplus() override {
        jacobian_oplus_xi_.leftCols<3>().setZero();
        jacobian_oplus_xi_.rightCols<3>() =
            -static_cast<const miao::VertexSE3*>(vertices_[0])->Estimate().so3().matrix() * SO3::hat(up_);
    }

   private:
    Vec3d up_;
};

class WallHeadingEdge : public miao::BaseUnaryEdge<1, double, miao::VertexSE3> {
   public:
    WallHeadingEdge(const Vec3d& normal, double heading) : normal_(normal), heading_(heading) {}

    void ComputeError() override {
        const Vec3d normal = Rotation() * normal_;
        error_[0] = std::remainder(std::atan2(normal.y(), normal.x()) - heading_, kQuarterTurn);
    }

    void LinearizeOplus() override {
        const auto& rotation = Rotation();
        const Vec3d normal = rotation * normal_;
        const Eigen::RowVector3d derivative(-normal.y(), normal.x(), 0.0);
        jacobian_oplus_xi_.head<3>().setZero();
        jacobian_oplus_xi_.tail<3>() =
            -derivative * rotation.matrix() * SO3::hat(normal_) / normal.head<2>().squaredNorm();
    }

   private:
    const SO3& Rotation() const { return static_cast<const miao::VertexSE3*>(vertices_[0])->Estimate().so3(); }
    Vec3d normal_;
    double heading_;
};

// A vertical surface has a horizontal normal. Its sign is immaterial to the robust loss.
class WallTiltEdge : public miao::BaseUnaryEdge<1, double, miao::VertexSE3> {
   public:
    explicit WallTiltEdge(const Vec3d& normal) : normal_(normal) {}

    void ComputeError() override { error_[0] = (Rotation() * normal_).z(); }

    void LinearizeOplus() override {
        jacobian_oplus_xi_.head<3>().setZero();
        jacobian_oplus_xi_.tail<3>() = -Rotation().matrix().row(2) * SO3::hat(normal_);
    }

   private:
    const SO3& Rotation() const { return static_cast<const miao::VertexSE3*>(vertices_[0])->Estimate().so3(); }
    Vec3d normal_;
};

double AddWallHeadingEdges(miao::Optimizer& graph, const Vertices& vertices, const std::vector<double>& traveled,
                         const std::vector<WallHeading>& walls, bool upright) {
    constexpr double kRegionSpan = 12.0;
    std::map<size_t, Vec2d> votes;
    for (const auto& wall : walls) {
        const size_t region = static_cast<size_t>(traveled[wall.keyframe] / kRegionSpan);
        auto it = votes.try_emplace(region, Vec2d::Zero()).first;
        it->second += wall.weight * Vec2d(std::cos(4.0 * wall.heading), std::sin(4.0 * wall.heading));
    }
    Vec2d consensus = Vec2d::Zero();
    for (const auto& [region, vote] : votes) {
        const double strength = vote.norm();
        if (strength > 1e-9) consensus += vote / strength;
    }
    if (votes.size() < 6 || consensus.norm() < 0.45 * votes.size()) return std::numeric_limits<double>::quiet_NaN();
    double heading = std::atan2(consensus.y(), consensus.x()) / 4.0;
    std::array<double, 2> family_weight{};
    std::map<size_t, double> supported_regions;
    double offset = 0.0;
    for (const auto& wall : walls) {
        const double difference = std::remainder(wall.heading - heading, kQuarterTurn);
        if (std::abs(difference) > kMaxWallHeadingError) continue;
        const auto axis = static_cast<size_t>(std::abs(std::lround((wall.heading - heading) / kQuarterTurn)) % 2);
        family_weight[axis] += wall.weight;
        const size_t region = static_cast<size_t>(traveled[wall.keyframe] / kRegionSpan);
        supported_regions[region] += wall.weight;
        offset += wall.weight * difference;
    }
    if (supported_regions.size() < 6 || std::min(family_weight[0], family_weight[1]) <
                                           0.12 * (family_weight[0] + family_weight[1])) return std::numeric_limits<double>::quiet_NaN();
    heading += offset / (family_weight[0] + family_weight[1]);
    size_t edges = 0;
    for (const auto& wall : walls) {
        if (std::abs(std::remainder(wall.heading - heading, kQuarterTurn)) > kMaxWallHeadingError) continue;
        // Keep the v1.6 heading budget separate from the much weaker tilt prior.
        const double information = (upright ? 48.0 : 18.0) * wall.weight;
        auto edge = std::make_shared<WallHeadingEdge>(wall.normal, heading);
        edge->SetVertex(0, vertices[wall.keyframe]);
        edge->SetInformation(Mat1d::Identity() * information);
        auto robust = std::make_shared<miao::RobustKernelCauchy>();
        robust->SetDelta((upright ? 0.020 : 0.028) * std::sqrt(information));
        edge->SetRobustKernel(robust);
        graph.AddEdge(edge);
        if (upright && std::abs((vertices[wall.keyframe]->Estimate().so3() * wall.normal).z()) < 0.12) {
            const double precision = wall.weight;
            auto tilt = std::make_shared<WallTiltEdge>(wall.normal);
            tilt->SetVertex(0, vertices[wall.keyframe]);
            tilt->SetInformation(Mat1d::Identity() * precision);
            auto kernel = std::make_shared<miao::RobustKernelCauchy>();
            kernel->SetDelta(0.025 * std::sqrt(precision));
            tilt->SetRobustKernel(kernel);
            graph.AddEdge(tilt);
        }
        ++edges;
    }
    LOG(INFO) << "wall heading: angle=" << heading << " supported_regions=" << supported_regions.size()
              << " family_weight=" << family_weight[0] << "," << family_weight[1] << " edges=" << edges;
    return heading;
}

}  // namespace

bool BridgeRevisits(const std::vector<Keyframe::Ptr>&, size_t, std::vector<SE3>&, std::vector<std::pair<size_t,size_t>>&);
bool WideRevisit(const std::vector<Keyframe::Ptr>&, std::vector<SE3>&);

void LoopClosing::FinalizeVerifiedRevisits() {
    if (!std::getenv("LF_EXPERIMENT_VERIFIED_REVISITS") || options_.with_height_) return;
    const size_t count = all_keyframes_.size();
    if (count < 30 || count != kf_vert_.size() || count == verified_revisit_keyframes_) return;
    verified_revisit_keyframes_ = count;
    std::vector<SE3> wide;
    if (sparse_corrections_ && std::getenv("LF_EXPERIMENT_GAP_COAST") && WideRevisit(all_keyframes_, wide)) {
        for (size_t i=0;i<count;++i) {
            kf_vert_[i]->SetEstimate(wide[i]);
            all_keyframes_[i]->SetOptPose(wide[i]);
        }
        return;
    }

    miao::OptimizerConfig config(miao::AlgorithmType::LEVENBERG_MARQUARDT,
                                 miao::LinearSolverType::LINEAR_SOLVER_SPARSE_EIGEN, false);
    config.parallel_ = false;
    auto graph = miao::SetupOptimizer<6, 3>(config);
    Vertices vertices;
    std::vector<SE3> initial;
    std::vector<double> traveled(count, 0.0);
    std::vector<std::unique_ptr<ScanGeometry>> geometry(count);
    for (size_t i = 0; i < count; ++i) {
        initial.push_back(kf_vert_[i]->Estimate());
        if (!initial.back().matrix().allFinite()) return;
        const auto vertex = std::make_shared<miao::VertexSE3>();
        vertex->SetId(i);
        vertex->SetEstimate(initial.back());
        vertex->SetFixed(i == 0);
        graph->AddVertex(vertex);
        vertices.push_back(vertex);
        const auto odometry = all_keyframes_[i]->GetLIOPose();
        if (i > 0) traveled[i] = traveled[i - 1] + (odometry.translation() -
                                                    all_keyframes_[i - 1]->GetLIOPose().translation()).norm();
        for (size_t gap = 1; gap <= std::min(i, size_t(2)); ++gap) {
            const auto relative = all_keyframes_[i - gap]->GetLIOPose().inverse() * odometry;
            AddPoseEdge(*graph, vertices, i - gap, i, relative, info_motion_);
        }
    }
    for (const auto& edge : edge_loops_) {
        if (edge->Level() != 0) continue;
        AddPoseEdge(*graph, vertices, edge->GetVertex(0)->GetId(), edge->GetVertex(1)->GetId(),
                    edge->GetMeasurement(), edge->Information(), edge->GetRobustKernel());
    }

    struct TrainingPlane {size_t a,b; Observation sample; double information;};
    std::vector<TrainingPlane> surfaces, revisit_surfaces;
    size_t last_support = 0;
    size_t pair_count = 0;
    size_t training_count = 0;
    std::vector<ValidationSample> validation;
    std::vector<ValidationSample> local_validation;
    std::vector<HeightObservation> height_observations;
    const char* confidence_flag = std::getenv("LF_EXPERIMENT_PLANE_CONFIDENCE");
    const bool plane_confidence = confidence_flag && std::string(confidence_flag) == "1";
    const bool short_overlap = std::getenv("LF_EXPERIMENT_SHORT_OVERLAP") && !sparse_corrections_;
    const bool upright = short_overlap && std::getenv("LF_EXPERIMENT_UPRIGHT_WALL");
    const bool source_heading = std::getenv("LF_EXPERIMENT_SOURCE_HEADING");
    const bool wall_heading = std::getenv("LF_EXPERIMENT_WALL_HEADING");
    std::vector<WallHeading> wall_observations;
    const bool height_drift = std::getenv("LF_EXPERIMENT_HEIGHT_DRIFT");
    const bool local_planes = std::getenv("LF_EXPERIMENT_LOCAL_PLANES");
    const bool normal_edges = std::getenv("LF_EXPERIMENT_LOCAL_NORMALS");
    const bool symmetric_revisits = std::getenv("LF_EXPERIMENT_SYMMETRIC_REVISITS");
    const bool revisit_normals = std::getenv("LF_EXPERIMENT_REVISIT_NORMALS");
    // Only two scans participate in any one association. Keep recent neighbours,
    // including both inputs of Match, and release the index before solving.
    std::vector<size_t> recent;
    constexpr size_t capacity = 64;
    const auto scan = [&](size_t i) -> const ScanGeometry& {
        if (geometry[i]) {
            recent.erase(std::find(recent.begin(), recent.end(), i));
        } else {
            if (recent.size() == capacity) {
                geometry[recent.front()].reset();
                recent.erase(recent.begin());
            }
            geometry[i] = std::make_unique<ScanGeometry>(*all_keyframes_[i]);
        }
        recent.push_back(i);
        return *geometry[i];
    };
    const auto add_surfaces = [&](size_t a, size_t b, const Cells& cells, bool local,
                                  double information) {
        size_t cell_index = 0;
        for (const auto& [cell, samples] : cells) {
            const bool held_out = (cell_index++ + a + b) % 5 == 0;
            const double weight = information / (cells.size() * samples.size());
            for (const auto& sample : samples) {
                auto edge = std::make_shared<SurfaceEdge>(sample);
                edge->SetVertex(0, vertices[a]);
                edge->SetVertex(1, vertices[b]);
                const double vertical_component = (initial[a].so3() * sample.plane.normal).z();
                if (held_out) {
                    const auto segment = static_cast<size_t>(traveled[b] / 30.0);
                    (local ? local_validation : validation).push_back({edge, weight, std::abs(vertical_component) > 0.7,
                                                                        segment});
                    continue;
                }

                // Both scans contribute uncertainty to an angular measurement.
                // Scale angular terms only. The held-out checks above keep their original weights.
                constexpr double reference_variance = 0.03 * 0.03;  // rad^2
                const double precision = reference_variance /
                    (reference_variance + sample.plane.variance + sample.reverse_plane.variance);
                const double angular_weight = plane_confidence ? 1.5 * precision : 1.0;
                if (wall_heading && local && std::abs(vertical_component) < 0.20 && !sample.source_normal.isZero()) {
                    // The neighbor search selects the target by its residual. At normal
                    // cadence, vote with the independently fitted source plane only.
                    // With sparse corrections, constrain both endpoints. The two votes
                    // share a capped 4x information budget regardless of the skip factor.
                    const auto vote = [&](size_t node, const Vec3d& axis, double scale) {
                        const Vec3d normal = initial[node].so3() * axis;
                        wall_observations.push_back({node, axis, std::atan2(normal.y(), normal.x()),
                                                     scale * weight * angular_weight});
                    };
                    if (!source_heading) {
                        vote(a, sample.plane.normal, 1.);
                    } else if (sparse_corrections_) {
                        vote(a, sample.plane.normal, 2.);
                        vote(b, sample.source_normal, 2.);
                    } else {
                        vote(b, sample.source_normal, short_overlap && !upright ? 8. / 3. : 1.);
                    }
                }
                if (height_drift) {
                    // Solve a relative vertical correction from surfaces visible in both scans.
                    if (!sample.source_normal.isZero() && std::abs(vertical_component) > 0.7) {
                        const Vec3d in_target = initial[a].inverse() * (initial[b] * sample.point);
                        const double difference = sample.plane.normal.dot(sample.plane.center - in_target) /
                                                  vertical_component;
                        height_observations.push_back({a, b, difference, weight * vertical_component *
                                                                                  vertical_component});
                        ++training_count;
                    }
                    continue;
                }
                const auto add_distance = [&](const std::shared_ptr<SurfaceEdge>& observation, double information,
                                              size_t target, size_t source, const Observation& measurement) {
                    observation->SetInformation(Mat1d::Identity() * information);
                    auto robust = std::make_shared<miao::RobustKernelCauchy>();
                    robust->SetDelta(kRobustScale * std::sqrt(information));
                    observation->SetRobustKernel(robust);
                    if (sparse_corrections_) {
                        auto& planes = local ? surfaces : revisit_surfaces;
                        planes.push_back({target, source, measurement, information});
                    }
                    graph->AddEdge(observation);
                    ++training_count;
                };
                const bool use_reverse = !local && symmetric_revisits && !sample.source_normal.isZero();
                // One-sided planes are retained with less influence, especially across revisits.
                const double confidence = plane_confidence && sample.source_normal.isZero() ?
                                          (local ? 0.125 : 0.0625) : 1.0;
                add_distance(edge, (use_reverse ? 0.5 * weight : weight) * confidence, a, b, sample);
                if (use_reverse) {
                    const Observation reverse{sample.reverse_point, sample.reverse_plane, sample.squared_distance,
                                              Vec3d::Zero(), Vec3d::Zero(), sample.plane};
                    auto reverse_edge = std::make_shared<SurfaceEdge>(reverse);
                    reverse_edge->SetVertex(0, vertices[b]);
                    reverse_edge->SetVertex(1, vertices[a]);
                    add_distance(reverse_edge, 0.5 * weight, b, a, reverse);
                }
                if (!(local ? normal_edges : revisit_normals) || sample.source_normal.isZero()) continue;
                const double normal_weight = (local ? 36.0 : 9.0) * weight * angular_weight;
                auto normal = std::make_shared<NormalEdge>(sample);
                normal->SetVertex(0, vertices[a]);
                normal->SetVertex(1, vertices[b]);
                normal->SetInformation(Mat3d::Identity() * normal_weight);
                auto normal_kernel = std::make_shared<miao::RobustKernelCauchy>();
                normal_kernel->SetDelta(0.045 * std::sqrt(normal_weight));
                normal->SetRobustKernel(normal_kernel);
                graph->AddEdge(normal);
            }
        }
    };
    size_t local_pairs = 0;
    if (local_planes) {
        for (size_t b = 2; b < count; b += 2) {
            for (size_t gap : {2, 5, 9}) {
                if (b < gap) continue;
                const size_t a = b - gap;
                const SE3 relative = initial[a].inverse() * initial[b];
                if (relative.translation().squaredNorm() > 144.0) continue;
                const Cells cells = Match(scan(a), scan(b), relative);
                if (cells.size() < 8) continue;
                add_surfaces(a, b, cells, true, 48.0);
                ++local_pairs;
            }
        }
    }
    size_t medium_pairs = 0;
    if (std::getenv("LF_EXPERIMENT_MEDIUM_PLANES")) {
        const bool seek_overlap = std::getenv("LF_EXPERIMENT_MEDIUM_OVERLAP");
        for (size_t b = 4; b < count; b += 2) {
            std::vector<size_t> used_anchors;
            for (const double nominal : {12.0, 20.0, 28.0}) {
                // Shorter baselines preserve overlap when the lidar turns along a wall.
                const double baseline = short_overlap ? nominal - 2.0 : nominal;
                if (traveled[b] < baseline) continue;
                const auto earlier = std::lower_bound(traveled.begin(), traveled.begin() + b, traveled[b] - baseline);
                const auto center = static_cast<ptrdiff_t>(std::distance(traveled.begin(), earlier));
                const std::array<ptrdiff_t, 5> offsets{0, -1, 1, -2, 2};
                const size_t search_count = seek_overlap ? offsets.size() : 1;
                for (size_t attempt = 0; attempt < search_count; ++attempt) {
                    const auto index = center + offsets[attempt];
                    if (index < 0) continue;
                    const auto a = static_cast<size_t>(index);
                    if (a + 9 >= b) continue;
                    const double separation = traveled[b] - traveled[a];
                    if (separation < baseline - 3.0 || (seek_overlap && separation > baseline + 6.0)) continue;
                    if (seek_overlap && std::find(used_anchors.begin(), used_anchors.end(), a) != used_anchors.end())
                        continue;
                    const SE3 relative = initial[a].inverse() * initial[b];
                    if (relative.translation().squaredNorm() > 676.0) continue;
                    Cells cells = Match(scan(a), scan(b), relative);
                    for (auto it = cells.begin(); it != cells.end();) {
                        auto& samples = it->second;
                        samples.erase(std::remove_if(samples.begin(), samples.end(), [&](const Observation& observation) {
                                          const auto normal = initial[a].so3() * observation.plane.normal;
                                          return observation.source_normal.isZero() || std::abs(normal.z()) > 0.6;
                                      }), samples.end());
                        if (samples.size() < 2) {
                            it = cells.erase(it);
                        } else {
                            ++it;
                        }
                    }
                    if (cells.size() < 8) continue;
                    add_surfaces(a, b, cells, true, upright ? 144.0 : 96.0);
                    used_anchors.push_back(a);
                    ++medium_pairs;
                    break;
                }
            }
        }
    }
    for (size_t b = 21; b < count; ++b) {
        std::vector<std::pair<double, size_t>> nearby;
        for (size_t a = 0; a + 20 < b; ++a) {
            const Vec3d separation = initial[a].translation() - initial[b].translation();
            if (traveled[b] - traveled[a] >= 30.0 && std::abs(separation.z()) < 2.0 && separation.squaredNorm() < 144.0)
                nearby.emplace_back(separation.squaredNorm(), a);
        }
        std::sort(nearby.begin(), nearby.end());
        std::vector<size_t> anchors;
        const size_t attempts = std::min(size_t(24), nearby.size());
        for (size_t rank = 0; rank < attempts && anchors.size() < 3; ++rank) {
            const size_t a = nearby[rank].second;
            if (std::any_of(anchors.begin(), anchors.end(),
                            [&](size_t previous) { return std::abs(traveled[a] - traveled[previous]) < 3.0; })) continue;
            const Cells cells = Match(scan(a), scan(b), initial[a].inverse() * initial[b]);
            if (cells.size() < 8) continue;
            anchors.push_back(a);
            ++pair_count;
            last_support = b;
            add_surfaces(a, b, cells, false, kPairInformation);
        }
    }
    geometry.clear();
    LOG(INFO) << "verified revisits: pairs=" << pair_count << " local_pairs=" << local_pairs
              << " medium_pairs=" << medium_pairs << " train=" << training_count << " held_out=" << validation.size();
    if (pair_count < 6 || validation.size() < 40) return;
    const size_t horizontal = std::count_if(validation.begin(), validation.end(),
        [](const ValidationSample& s) { return s.horizontal_surface; });
    if (!revisit_support::HasBothSurfaces(validation.size() - horizontal, horizontal)) {
        LOG(INFO) << "Revisit rejected: insufficient held-out support lateral=" << validation.size() - horizontal
                  << " horizontal=" << horizontal;
        return;
    }
    const auto segments_before = ScoreSegments(validation);
    const auto before = MeanCost(segments_before);
    const auto local_before = MeanCost(ScoreSegments(local_validation));
    if (height_drift) {
        Eigen::VectorXd shifts;
        if (!SolveHeightDrift(count, height_observations, shifts)) return;
        for (size_t i = 0; i < count; ++i) {
            SE3 estimate = initial[i];
            estimate.translation().z() += shifts[i];
            vertices[i]->SetEstimate(estimate);
        }
    } else {
        double heading = std::numeric_limits<double>::quiet_NaN();
        if (wall_heading) heading = AddWallHeadingEdges(*graph, vertices, traveled, wall_observations, upright);
        wall_observations.clear();
        // About three degrees of tilt uncertainty, comparable to a motion
        // edge. Do not propagate the intermediate loop graph's tilt drift.
        constexpr double kTiltInformation = 360.;
        for (size_t i = 1; i < count; ++i) {
            auto edge = std::make_shared<TiltPrior>(all_keyframes_[i]->GetLIOPose().so3());
            edge->SetVertex(0, vertices[i]);
            edge->SetInformation(Mat3d::Identity() * kTiltInformation);
            graph->AddEdge(edge);
        }
        graph->InitializeOptimization();
        graph->SetVerbose(false);
        if (graph->Optimize(12) < 0) return;
        if (upright && std::getenv("LF_EXPERIMENT_FACADE_TRACKS")) {
            facade::Refine(all_keyframes_, vertices, heading);
        }
    }
    // Vertices and held-out observations have their own owners. Do not keep
    // the optimizer's sparse workspaces live through the terrain solve.
    graph.reset();
    std::vector<Vec6d> updates;
    double max_translation = 0.0;
    double max_rotation = 0.0;
    for (size_t i = 0; i < count; ++i) {
        const auto& estimate = vertices[i]->Estimate();
        if (!estimate.matrix().allFinite()) return;
        updates.push_back((initial[i].inverse() * estimate).log());
        max_translation = std::max(max_translation, (estimate.translation() - initial[i].translation()).norm());
        max_rotation = std::max(max_rotation, (initial[i].so3().inverse() * estimate.so3()).log().norm());
    }
    if (max_rotation > 0.20) return;
    double accepted_fraction = 0.0;
    // A coarse fallback can leave a large uncorrected revisit offset.
    // Search near the full update before reverting to conservative steps.
    for (const double fraction : {1.0, 0.95, 0.90, 0.85, 0.80, 0.75, 0.5, 0.25}) {
        for (size_t i = 0; i < count; ++i) vertices[i]->SetEstimate(initial[i] * SE3::exp(fraction * updates[i]));
        const auto segments_after = ScoreSegments(validation);
        const auto after = MeanCost(segments_after);
        const auto local_after = MeanCost(ScoreSegments(local_validation));
        const bool preserves_local_geometry =
            local_after[0] <= 1.03 * local_before[0] + 0.002 && local_after[1] <= 1.03 * local_before[1] + 0.002;
        const bool local_motion = PreservesLocalMotion(vertices, initial);
        const bool segments = PreservesSegments(segments_before, segments_after);
        const bool improves = height_drift ? after[1] < 0.98 * before[1] :
                                             after[0] + after[1] < 0.98 * (before[0] + before[1]);
        const bool accept = std::isfinite(after[0] + after[1]) && improves &&
                            after[0] <= before[0] * 1.03 && after[1] <= before[1] * 1.03 &&
                            local_motion && segments && preserves_local_geometry;
        LOG(INFO) << "verified revisits: fraction=" << fraction << " holdout lateral=" << before[0] << " -> "
                  << after[0] << " horizontal=" << before[1] << " -> " << after[1]
                  << " full_max_translation=" << max_translation << " full_max_rotation=" << max_rotation
                  << " local_motion=" << local_motion << " local_geometry=" << preserves_local_geometry
                  << " segments=" << segments << " accepted=" << accept;
        if (accept) {
            accepted_fraction = fraction;
            break;
        }
    }
    if (accepted_fraction == 0.0) return;
    if (upright && std::getenv("LF_EXPERIMENT_REVISIT_XY")) {
        revisit_xy::Points centers;
        std::vector<SE3> saved;
        for (const auto& node : vertices) {
            saved.push_back(node->Estimate());
            centers.push_back(saved.back().translation());
        }
        const auto read = [&](int h, const auto& visit) {
            const auto cloud = all_keyframes_[h]->GetCloud();
            if (!cloud) return;
            const auto state = all_keyframes_[h]->GetState();
            const SE3 world = saved[h] * SE3(state.offset_R_lidar_, state.offset_t_lidar_);
            for (const auto& sample : *cloud) {
                const Vec3d point = Xyz(sample);
                if (point.allFinite() && point.squaredNorm() >= 4.) visit(world * point);
            }
        };
        revisit_xy::Stats stats;
        const auto u = revisit_xy::Refine(centers, traveled, read, stats);
        bool accepted = u.size() == count;
        if (accepted) {
            for (size_t i = 0; i < count; ++i) {
                const auto rotation = SO3::exp(Vec3d(0., 0., u[i].z())) * saved[i].so3();
                vertices[i]->SetEstimate(SE3(rotation, centers[i] + Vec3d(u[i].x(), u[i].y(), 0.)));
            }
            accepted = PreservesLocalMotion(vertices, initial) && PreservesLocalMotion(vertices, saved);
            if (!accepted) for (size_t i = 0; i < count; ++i) vertices[i]->SetEstimate(saved[i]);
        }
        LOG(INFO) << "Horizontal revisits: proposed=" << stats.proposed << " consistent=" << stats.supported
                  << " checked=" << stats.checked << " support=" << stats.before << " -> " << stats.after
                  << " accepted=" << accepted;
    }
    LOG(INFO) << "Bridge info " << sparse_corrections_ << " " << last_support << " " << count;
    if (sparse_corrections_ && last_support && last_support + 25 < count) {
        std::vector<SE3> saved, proposal;
        for (size_t i=0; i<count; ++i) {
            saved.push_back(vertices[i]->Estimate());
            all_keyframes_[i]->SetOptPose(saved.back());
        }
        const auto local_saved = MeanCost(ScoreSegments(local_validation));
        const auto segments_saved = ScoreSegments(validation);
        std::vector<std::pair<size_t,size_t>> anchors;
        if (BridgeRevisits(all_keyframes_, last_support, proposal, anchors) && proposal.size()==count) {
            // Retry from the same proposal only if the nominal solution failed.
            // Stronger plane and relative rotation terms limit local deformation.
            // All solves must pass the same independent segment and anchor checks.
            std::vector<SE3> winner;
            auto solve_tail = [&](bool regularized, bool reinforce = false) {
                // Rebuild the sparse solver after changing the set of free variables.
                auto tail = miao::SetupOptimizer<6, 3>(config);
                Vertices nodes;
                for (size_t i=0; i<count; ++i) {
                    auto v=std::make_shared<miao::VertexSE3>();
                    v->SetId(i);
                    v->SetEstimate(i<=last_support ? saved[i] : proposal[i]);
                    v->SetFixed(i<=last_support);
                    tail->AddVertex(v);
                    nodes.push_back(v);
                    if (i<=last_support) continue;
                    const auto odometry=all_keyframes_[i]->GetLIOPose();
                    Mat6d adjacent=info_motion_; adjacent.bottomRightCorner<3,3>() *= regularized ? 24. : 12.;
                    for (size_t gap=1; gap<=std::min(size_t(2),i); ++gap)
                        AddPoseEdge(*tail,nodes,i-gap,i,all_keyframes_[i-gap]->GetLIOPose().inverse()*odometry,gap==1?adjacent:info_motion_);
                    auto tilt=std::make_shared<TiltPrior>(odometry.so3());
                    tilt->SetVertex(0,v);
                    tilt->SetInformation(Mat3d::Identity()*12.);
                    tail->AddEdge(tilt);
                }
                for (const auto& edge:edge_loops_) {
                    if(edge->Level()!=0) continue;
                    const size_t a=edge->GetVertex(0)->GetId(), b=edge->GetVertex(1)->GetId();
                    if (std::max(a,b)>last_support)
                        AddPoseEdge(*tail,nodes,a,b,edge->GetMeasurement(),edge->Information(),edge->GetRobustKernel());
                }
                for (const auto& t : surfaces) if (t.b>last_support) {
                    auto edge=std::make_shared<SurfaceEdge>(t.sample);
                    edge->SetVertex(0,nodes[t.a]);
                    edge->SetVertex(1,nodes[t.b]);
                    const double information=(reinforce ? 512. : regularized ? 256. : 16.) * t.information;
                    edge->SetInformation(Mat1d::Identity()*information);
                    auto robust=std::make_shared<miao::RobustKernelCauchy>();
                    robust->SetDelta(kRobustScale*std::sqrt(information));
                    edge->SetRobustKernel(robust);
                    tail->AddEdge(edge);
                }
                Mat6d info=Mat6d::Identity() * (reinforce ? 3600. : 900.);
                info.bottomRightCorner<3,3>()*=12.;
                for (auto [a,b]:anchors)
                    AddPoseEdge(*tail,nodes,a,b,saved[a].inverse()*proposal[b],info);
                tail->InitializeOptimization();
                tail->SetVerbose(false);
                bool solved=tail->Optimize(regularized ? 30 : 12)>=0;
                for (size_t i=last_support+1;i<count;++i) vertices[i]->SetEstimate(nodes[i]->Estimate());
                for (const auto& v:vertices) solved=solved && v->Estimate().matrix().allFinite();
                Eigen::VectorXd dz;
                ZMap check;
                std::vector<HeightObservation> test;
                const bool fitted=solved && FitStrata(all_keyframes_,vertices,last_support,anchors,dz,check,test);
                bool accepted=false;
                double best=1e10;
                for (auto [scale,tilt] : std::vector<std::pair<double,double>>{{.85,.5},{.7,.5},{.5,.5},{.35,.25},{0.,0.}}) {
                    if (!regularized && scale>0. && scale<.85) continue;
                    if (accepted) break;
                    if(!solved || (!fitted && scale>0.)) continue;
                    bool candidate=true;
                    for(size_t i=last_support+1;i<count;++i){
                        auto pose=nodes[i]->Estimate();
                        if(scale>0.){
                            pose.translation().z()+=scale*dz[i];
                            if(tilt>0. && std::abs(dz[i])>.0001) {
                                const size_t a=std::max(last_support,i-2), b=std::min(i+2,count-1);
                                const Vec3d step=nodes[b]->Estimate().translation()-nodes[a]->Estimate().translation();
                                Vec3d rot=step.cross(Vec3d(0.,0.,dz[b]-dz[a]))/std::max(1.,step.head<2>().squaredNorm());
                                if(rot.norm()>.03) rot*=.03/rot.norm();
                                pose.so3()=SO3::exp((tilt*scale*std::min(1.,std::abs(dz[i])/.08))*rot)*pose.so3();
                            }
                        }
                        vertices[i]->SetEstimate(pose);
                    }
                    double pre=0.,post=0.;
                    if(scale>0.) {
                        for(const auto& e:test){
                            PatchGrid grid;
                            CollectPlane(*all_keyframes_[e.b],vertices[e.b]->Estimate(),grid);
                            std::vector<double> diff;
                            for(const auto& [key,z]:Thin(grid)){
                                const auto it=check.find(key);
                                if(it!=check.end() && std::abs(it->second-z)<1.2)diff.push_back(it->second-z);
                            }
                            if(diff.size()<8){candidate=false;break;}
                            pre+=std::abs(e.difference);
                            post+=std::abs(Mid(diff));
                        }
                        candidate=candidate && post<.8*pre;
                    }else post=1e8;
                    for(auto [a,b]:anchors){
                        const Vec6d residual=(proposal[b].inverse()*vertices[b]->Estimate()).log();
                        candidate=candidate && residual.head<3>().norm()<.18 && residual.tail<3>().norm()<.035;
                    }
                    const auto prior = ScoreSegments(local_validation);
                    const auto trial = MeanCost(prior);
                    const bool valid = candidate && PreservesLocalMotion(vertices, saved) && PreservesLocalMotion(vertices, initial)
                        && PreservesSegments(segments_before, ScoreSegments(validation))
                        && PreservesSegments(segments_saved, ScoreSegments(validation))
                        && trial[0] <= 1.03 * local_saved[0] + .002 && trial[1] <= 1.03 * local_saved[1] + .002;
                    LOG(INFO)<<"Bridge slope "<<scale<<" "<<tilt<<" "<<pre<<" "<<post<<" "<<trial[0]<<" "<<trial[1]<<" "<<valid;
                    if(valid && post<best) {
                        best=post;
                        accepted=true;
                        winner.clear();
                        for(const auto& v:vertices) winner.push_back(v->Estimate());
                    }
                }
                for (size_t i=0;i<count;++i)vertices[i]->SetEstimate(accepted?winner[i]:saved[i]);
                return accepted;
            };
            const bool nominal = solve_tail(false);
            if (!nominal) LOG(INFO) << "Bridge retry with stronger local constraints";
            // If the motion prior still pulls the fit off the measured anchors,
            // strengthen both the anchor and surface terms once. A failed
            // attempt restores the saved trajectory before the next solve.
            if (nominal || solve_tail(true) || solve_tail(true, true)) {
                auto rows=Terrain(all_keyframes_,vertices,traveled,0);
                const auto held=Terrain(all_keyframes_,vertices,traveled,1);
                LOG(INFO) << "Bridge terrain " << rows.size() << " " << held.size()
                          << " revisit " << revisit_surfaces.size() << " local " << surfaces.size();
                // Retain both directions and the split information of each training match.
                // Local planes regularize the fit. Long-range matches constrain drift.
                const auto append_planes = [&](const std::vector<TrainingPlane>& planes, double scale) {
                    for (const auto& t : planes) {
                        const auto& a = winner[t.a];
                        const auto& b = winner[t.b];
                        const Vec3d p = b * t.sample.point, n = a.so3() * t.sample.plane.normal;
                        const double z = n.dot(a * t.sample.plane.center - p);
                        // On recovery, keep the already validated lateral alignment
                        // while fitting height. Penalize relative motion along wall
                        // normals without adding a global position or height prior.
                        if (!nominal && std::abs(n.z()) < .7) {
                            rows.push_back({t.a, t.b, -Jacobian(p - a.translation(), n),
                                            Jacobian(p - b.translation(), n), 0., 4. * scale * t.information, 0.});
                        }
                        rows.push_back({t.a, t.b, -Jacobian(p - a.translation(), n),
                                        Jacobian(p - b.translation(), n), z, scale * t.information, .09});
                    }
                };
                rows.reserve(rows.size()+revisit_surfaces.size()+surfaces.size()+6*count);
                append_planes(revisit_surfaces, nominal ? 100. : 400.);
                std::vector<TrainingPlane>().swap(revisit_surfaces);
                append_planes(surfaces, 30.);
                std::vector<TrainingPlane>().swap(surfaces);
                Eigen::VectorXd x;
                // Apply the same joint field we validate. A distance taper after
                // solving can suppress earlier revisits and strain adjacent poses.
                if(held.size()>100 && TerrainSolve(vertices,rows,x)){
                    std::vector<Constraint>().swap(rows);
                    // Retry a shorter step from the same verified poses. Recheck
                    // every constraint and the independent projection on each trial.
                    const Eigen::VectorXd direction = x;
                    for (const double step : {1., .95, .9, .85, .8, .75, .70, .65, .5, .25}) {
                        if (nominal && (step==.95 || step==.85 || step==.75 || step==.70)) continue;
                        x = step * direction;
                        bool ok=true;
                        double before=0., after=0.;
                        for(auto& r:held){
                            before+=std::abs(r.z);
                            after+=std::abs(r.z-r.u.dot(x.segment<3>(3*r.a))-r.v.dot(x.segment<3>(3*r.b)));
                        }
                        for(size_t i=0;i<count;i++){
                            SE3 pose=winner[i];
                            const Vec3d t=x.segment<3>(i*3);
                            ok=ok && std::abs(t.x())<.45 && t.tail<2>().norm()<.035;
                            pose.translation().z()+=t.x();
                            pose.so3()=SO3::exp(Vec3d(t.y(),t.z(),0.))*pose.so3();
                            vertices[i]->SetEstimate(pose);
                        }
                        for(auto [a,b]:anchors){
                            const Vec6d residual=(proposal[b].inverse()*vertices[b]->Estimate()).log();
                            ok=ok && residual.head<3>().norm()<.18 && residual.tail<3>().norm()<.035;
                        }
                        const auto checked = ScoreSegments(validation);
                        auto trial=MeanCost(ScoreSegments(local_validation));
                        bool valid=ok && after<before*.98 && PreservesLocalMotion(vertices,saved) && PreservesLocalMotion(vertices,initial)
                            && PreservesSegments(segments_before,checked) && PreservesSegments(segments_saved,checked)
                            && trial[0]<=1.03*local_saved[0]+.002 && trial[1]<=1.03*local_saved[1]+.002;
                        // Re-bin the held scans at the proposed poses. Check the observed
                        // residual as well as the fixed-correspondence linear prediction.
                        if (valid) {
                            const auto projected=Terrain(all_keyframes_,vertices,traveled,1);
                            double error=0.;
                            for (const auto& r:projected) error+=std::abs(r.z);
                            valid=projected.size()>=.95*held.size() && error*held.size()<before*projected.size();
                            LOG(INFO)<<"Bridge reproject "<<held.size()<<" "<<projected.size()<<" "<<error;
                        }
                        LOG(INFO)<<"Bridge joint "<<valid<<" "<<ok<<" "<<before<<" "<<after<<" "<<trial[0]<<" "<<trial[1]<<" step="<<step;
                        if (valid) break;
                        for (size_t i = 0; i < count; ++i) vertices[i]->SetEstimate(winner[i]);
                    }
                }
            }
        }
    }
    for (size_t i = 0; i < count; ++i) {
        kf_vert_[i]->SetEstimate(vertices[i]->Estimate());
        all_keyframes_[i]->SetOptPose(vertices[i]->Estimate());
    }
}

}  // namespace lightning
