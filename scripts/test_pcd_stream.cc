#include "core/lio/compact_pcd.h"
#include <cassert>
#include <iostream>
#include <random>

int main(int argc, char** argv) {
    assert(argc == 2);
    using Cloud = pcl::PointCloud<pcl::PointXYZI>;
    std::mt19937 gen(291);
    std::uniform_real_distribution<float> dist(-70.f, 70.f);
    for (size_t n : {1, 32767, 32768, 32769, 131073, 400003}) {
        Cloud src, back;
        src.resize(n);
        for (auto& p : src) {
            p.x = dist(gen);
            p.y = dist(gen);
            p.z = dist(gen);
            p.intensity = 0.f;
        }
        assert(lightning::structure::SaveCompactPCD(argv[1], src));
        assert(pcl::io::loadPCDFile(argv[1], back) == 0);
        assert(src.size() == back.size());
        for (size_t i = 0; i < n; ++i) {
            assert(src[i].x == back[i].x && src[i].y == back[i].y && src[i].z == back[i].z);
            assert(src[i].intensity == back[i].intensity);
        }
    }
    std::cout << "Streaming LZF PCD round-trip passed\n";
}
