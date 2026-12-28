// Standalone post-processing. Never linked into the SLAM application.
#include <pcl/io/pcd_io.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

using Cell = std::array<int, 3>;
using Cloud = pcl::PointCloud<pcl::PointXYZ>;
using Grid = std::vector<Cell>;

static void require(bool condition, const char* why) {
    if (!condition) throw std::runtime_error(why);
}

static Cloud load(const std::string& folder) {
    const std::string filename = folder + "/global.pcd";
    std::ifstream index(folder + "/places.bin", std::ios::binary);
    std::ifstream in(filename, std::ios::binary);
    require(index && in, "Missing map or index");
    std::uint64_t fingerprint{}, h = 14695981039346656037ULL;
    index.seekg(20);
    index.read(reinterpret_cast<char*>(&fingerprint), sizeof(fingerprint));
    require(index.good(), "Invalid places.bin");
    char buffer[65536];
    while (in.read(buffer, sizeof(buffer)) || in.gcount() > 0) {
        for (std::streamsize i = 0; i != in.gcount(); ++i)
            h = (h ^ static_cast<unsigned char>(buffer[i])) * 1099511628211ULL;
    }
    require(in.eof() && h == fingerprint, "The index is for a different cloud");
    Cloud out;
    require(pcl::io::loadPCDFile(filename, out) == 0 && !out.empty(), "Cannot decode global.pcd");
    return out;
}

static Grid grid(const Cloud& cloud, double scale) {
    Grid cells;
    cells.reserve(cloud.size());
    for (const auto& p : cloud) {
        Cell cell{};
        for (int i = 0; i != 3; ++i) {
            const double v = p.data[i] * scale;
            require(std::isfinite(v) && std::abs(v) < 1.e9, "Invalid coordinate");
            cell[i] = static_cast<int>(std::floor(v));
        }
        cells.push_back(cell);
    }
    std::sort(cells.begin(), cells.end());
    cells.erase(std::unique(cells.begin(), cells.end()), cells.end());
    return cells;
}

int main(int argc, char** argv) try {
    if (argc == 3 && std::string(argv[1]) == "--points") {
        Cloud xyz;
        require(pcl::io::loadPCDFile(argv[2], xyz) == 0 && !xyz.empty(), "Cannot decode PCD");
        for (const auto& p : xyz)
            std::cout.write(reinterpret_cast<const char*>(p.data), 3 * sizeof(float));
        return std::cout.good() ? 0 : 1;
    }
    require(argc >= 2, "cloud reference-map [other-map ...]");
    const auto ref = load(argv[1]);
    const auto ref25 = grid(ref, 4.), ref50 = grid(ref, 2.);
    for (int i = 1; i < argc; ++i) {
        const Cloud next = (i == 1 ? Cloud{} : load(argv[i]));
        const Cloud& scan = (i == 1 ? ref : next);
        std::cout << scan.size();
        for (const Grid* fixed : {&ref25, &ref50}) {
            const Grid trial = grid(scan, fixed == &ref25 ? 4. : 2.);
            auto it = fixed->begin();
            std::size_t common = 0;
            for (const auto& cell : trial) {
                while (it != fixed->end() && *it < cell) ++it;
                if (it == fixed->end()) break;
                if (*it == cell) ++common;
            }
            std::cout << " " << common << " " << fixed->size() + trial.size() - common;
        }
        std::cout << std::endl;
    }
    return 0;
} catch (const std::exception& ex) {
    std::cerr << ex.what() << std::endl;
    return 2;
}
