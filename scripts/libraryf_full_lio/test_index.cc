// Build with the same flags as run_loc_offline. Returns nonzero on any mismatch.
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <pcl/kdtree/kdtree_flann.h>
#include "common/point_def.h"
#include "core/ivox3d/ivox3d_node.hpp"
#include "core/localization/lidar_loc/tracking_index.h"
#include "core/localization/lidar_loc/pclomp/voxel_grid_covariance_omp_impl.hpp"
using namespace lightning;
static void require(bool ok, const char* msg) {
    if (!ok) throw std::runtime_error(msg);
}
int main() {
    std::mt19937 engine(314159);
    std::uniform_real_distribution<float> draw(-.25f, .25f);
    auto sample = [&] {
        PointType p{};
        p.x = draw(engine);
        p.y = draw(engine);
        p.z = draw(engine);
        p.intensity = 13.f;
        p.timestamp = 1.;
        return p;
    };
    CloudPtr cloud(new PointCloudType);
    std::vector<CloudPtr> tiles;
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    Eigen::Matrix3d second = Eigen::Matrix3d::Identity();
    pclomp::VoxelGridCovariance<PointType> grid;
    grid.setLeafSize(1.f,1.f,1.f);
    for (int i=0; i<4; ++i) {
        CloudPtr tile(new PointCloudType);
        for (int j=0; j<1024; ++j) {
            auto p = sample();
            tile->push_back(p);
            cloud->push_back(p);
            Eigen::Vector3d x = p.getVector3fMap().cast<double>();
            sum += x;
            second += x * x.transpose();
        }
        grid.AddTarget(tile);
        tiles.push_back(tile);
    }
    grid.ComputeTargetGrids();
    require(grid.getLeaves().size()==1,"voxel count");
    auto& leaf = grid.getLeaves().begin()->second;
    const double n = cloud->size();
    const Eigen::Vector3d mean = sum/n;
    second = ((second-2.*sum*mean.transpose())/n + mean*mean.transpose())*((n-1.)/n);
    require(mean.isApprox(leaf.getMean(),1e-14) && second.inverse().isApprox(leaf.getInverseCov(),1e-13),"NDT moments");
    pcl::KdTreeFLANN<PointType> legacy;
    legacy.setInputCloud(cloud);
    loc::TrackingIndex index(tiles);
    std::vector<float> packed;
    for (const auto& p : *cloud) packed.insert(packed.end(), {p.x, p.y, p.z});
    loc::TrackingIndex compact(std::move(packed));
    bool rejected = false;
    try { loc::TrackingIndex invalid_shape(std::vector<float>{1,2}); }
    catch (const std::invalid_argument&) { rejected = true; }
    require(rejected && loc::TrackingIndex(std::vector<float>{}).empty(), "packed shape");
    tiles.clear();
    IVoxNode<PointType> full;
    IVoxNode<PointType,3,true> xyz;
    size_t k = 0;
    float dist=0;
    std::vector<int> idx(1);
    std::vector<float> d(1);
    for (int i=0; i<10000; ++i) {
        auto p = sample();
        require(legacy.nearestKSearch(p,1,idx,d)==1 && index.nearest(p,k,dist),"nearest failure");
        require(idx[0] == static_cast<int>(k) && dist == d[0],"nearest result");
        require(Eigen::Map<const Eigen::Vector3f>(index.point(k)) == cloud->at(k).getVector3fMap(),"point copy");
        size_t pk = 0;
        float pd = 0;
        require(compact.nearest(p,pk,pd) && pk == k && pd == dist,"packed index parity");
        full.InsertPoint(p);
        xyz.InsertPoint(p);
        require(full.Size() == xyz.Size() && xyz.Size() == size_t(std::min(i+1,9)),"FIFO bound");
        std::vector<decltype(full)::DistPoint> a;
        std::vector<decltype(xyz)::DistPoint> b;
        auto q = sample();
        full.KNNPointByCondition(a,q,5,1.);
        xyz.KNNPointByCondition(b,q,5,1.);
        require(a.size()==b.size(),"neighborhood cardinality");
        for (size_t j=0; j<a.size(); ++j)
            require(a[j].dist==b[j].dist && a[j].Get().getVector3fMap()==b[j].Get().getVector3fMap(),"neighborhood parity");
    }
    PointType bad=sample();
    bad.x=std::numeric_limits<float>::quiet_NaN();
    CloudPtr invalid(new PointCloudType);
    invalid->push_back(bad);
    require(loc::TrackingIndex({nullptr,invalid}).empty() && !index.nearest(bad,k,dist),"NaN handling");
    std::cout << "OK: four tiles, 4096 NDT inputs, 10000 exact NN + FIFO/KNN comparisons, empty and NaN cases.\n";
}
