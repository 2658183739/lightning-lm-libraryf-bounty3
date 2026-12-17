#pragma once

#include <pcl/io/pcd_io.h>
#include <pcl/io/lzf.h>
#include <algorithm>
#include <cstdint>
#include "core/background_budget.h"
#include <cstring>
#include <fstream>
#include <limits>
#include <memory>
#include <string>

namespace lightning::structure {

// LZF is a sequence of literal runs and backwards references. Independent
// encoders never refer across a block boundary, so their token streams
// concatenate without separators. The PCD reader sees one planar payload.
template <class Point>
bool SaveCompactPCD(const std::string& path, const pcl::PointCloud<Point>& cloud) {
    if (cloud.empty()) return false;
    const auto fields = pcl::getFields<Point>();
    std::size_t stride = 0;
    for (const auto& field : fields) {
        if (field.name == "_") continue;
        const auto width = std::size_t(field.count) * pcl::getFieldSize(field.datatype);
        if (!width || width > sizeof(Point) || field.offset > sizeof(Point) - width) return false;
        stride += width;
    }
    // PCD 0.7 stores two uint32 lengths. Respect PCL's compression bound.
    if (!stride || cloud.size() > std::numeric_limits<std::uint32_t>::max() / 3 * 2 / stride) return false;
    const auto bytes = static_cast<std::uint32_t>(cloud.size() * stride);
    constexpr std::size_t block = 512 * 1024;
    const auto capacity = static_cast<std::uint32_t>(std::min<std::size_t>(bytes, block));
    std::unique_ptr<char[]> planar(new char[capacity]);
    std::unique_ptr<char[]> packed(new char[capacity + capacity / 2 + 16]);
    std::ofstream os(path, std::ios::binary | std::ios::trunc);
    if (!os) return false;
    os << pcl::PCDWriter().generateHeader(cloud) << "DATA binary_compressed\n";
    const auto header = os.tellp();
    std::uint32_t size = 0;
    os.write(reinterpret_cast<const char*>(&size), sizeof(size));
    os.write(reinterpret_cast<const char*>(&bytes), sizeof(bytes));
    BackgroundBudget budget;
    auto flush = [&](std::uint32_t count) {
        if (!count) return true;
        // PCL's compressor reads the first two bytes to start its hash.
        if (count < 3) {
            packed[0] = static_cast<char>(count - 1);
            std::memcpy(packed.get() + 1, planar.get(), count);
        }
        const auto n = count < 3 ? count + 1 :
            pcl::lzfCompress(planar.get(), count, packed.get(), capacity + capacity / 2 + 16);
        if (!n || n > std::numeric_limits<std::uint32_t>::max() - size) return false;
        size += n;
        os.write(packed.get(), n);
        budget.Checkpoint();
        return os.good();
    };
    std::uint32_t used = 0;
    for (const auto& field : fields) {
        if (field.name == "_") continue;
        const auto width = std::size_t(field.count) * pcl::getFieldSize(field.datatype);
        if (width > capacity) return false;
        for (const auto& p : cloud) {
            if (used + width > capacity) {
                if (!flush(used)) return false;
                used = 0;
            }
            std::memcpy(planar.get() + used, reinterpret_cast<const char*>(&p) + field.offset, width);
            used += width;
        }
    }
    if (!flush(used)) return false;
    os.seekp(header);
    os.write(reinterpret_cast<const char*>(&size), sizeof(size));
    os.close();
    return os.good();
}
}  // namespace lightning::structure
