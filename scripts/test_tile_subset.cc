#include "utils/pointcloud_utils.h"
#include <cassert>
#include <limits>
using namespace lightning;

int main() {
    CloudPtr cloud(new PointCloudType);
    auto add = [&](float x) {
        PointType p{};
        p.x = x; p.y = x / 2; p.z = x / 3;
        p.intensity = cloud->size(); p.timestamp = 0;
        cloud->push_back(p);
    };
    for (int i = 0; i < 1000; ++i) add((i - 500) * .003f);
    add(std::numeric_limits<float>::quiet_NaN());
    add(100000.f);
    auto check = [&](pcl::Indices ids) {
        CloudPtr gathered(new PointCloudType);
        for (auto id : ids) gathered->push_back((*cloud)[id]);
        const auto a = VoxelGrid(gathered, .1f);
        const auto b = VoxelGridSubset(cloud, .1f, pcl::IndicesPtr(new pcl::Indices(ids)));
        assert(a->size() == b->size());
        for (size_t i = 0; i < a->size(); ++i) {
            const auto& u = (*a)[i];
            const auto& v = (*b)[i];
            assert(u.x == v.x && u.y == v.y && u.z == v.z && u.intensity == v.intensity);
        }
    };
    check({});
    check({1000});
    pcl::Indices ids;
    for (int i = 999; i >= 0; i -= 3) ids.push_back(i);
    check(ids);
    ids.push_back(999);
    ids.push_back(1000);
    check(ids);
    check({1001, 500, 499, 501});
    bool rejected = false;
    try { VoxelGridSubset(cloud, .1f, pcl::IndicesPtr(new pcl::Indices{2000})); }
    catch (const std::out_of_range&) { rejected = true; }
    assert(rejected);
}
