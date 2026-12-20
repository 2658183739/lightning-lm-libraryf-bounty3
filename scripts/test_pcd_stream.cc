#include <sys/resource.h>
#include <csignal>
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
    namespace fs = std::filesystem;
    const std::string dst(argv[1]);
    using lightning::structure::detail::PublishPCD;
    auto read = [&]() {
        std::ifstream in(dst, std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(in), {});
    };
    const auto original = read();
    int calls = 0;
    assert(!PublishPCD(dst, [&](const std::string& file) {
        ++calls;
        std::ofstream(file) << "partial";
        errno = EIO;
        return false;
    }));
    assert(calls == 2 && read() == original);
    calls = 0;
    assert(!PublishPCD(dst, [&](const std::string& file) {
        ++calls;
        std::ofstream(file) << "partial";
        errno = ENOSPC;
        return false;
    }));
    assert(calls == 1 && read() == original);
    calls = 0;
    assert(PublishPCD(dst, [&](const std::string& file) {
        assert(read() == original);
        std::ofstream(file) << (++calls == 1 ? "partial" : "complete");
        errno = EIO;
        return calls == 2;
    }));
    assert(calls == 2 && read() == "complete");
    // Make the kernel stop a real PCD stream after 1 KiB.
    struct rlimit saved;
    assert(getrlimit(RLIMIT_FSIZE, &saved) == 0);
    auto limit = saved;
    limit.rlim_cur = 1024;
    auto prior = std::signal(SIGXFSZ, SIG_IGN);
    Cloud big;
    big.resize(100000);
    assert(setrlimit(RLIMIT_FSIZE, &limit) == 0);
    assert(!lightning::structure::SaveCompactPCD(dst, big));
    assert(setrlimit(RLIMIT_FSIZE, &saved) == 0);
    std::signal(SIGXFSZ, prior);
    assert(read() == "complete");
    for (const auto& entry : fs::directory_iterator(fs::path(dst).parent_path())) {
        assert(entry.path().filename().string().find(".pcd-") != 0);
    }
    std::cout << "PCD failed write, retry and atomic replace passed\n";
}
