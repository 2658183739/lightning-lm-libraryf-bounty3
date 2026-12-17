#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <ostream>
#include <string>
#include <vector>

namespace lightning::deploy {
struct Vertex {
    float x, y;
    Vertex(float x, float y) : x(x), y(y) {}
};

// Odd-even rule. Polygon edges and vertices are outside the dynamic region,
// matching pointPolygonTest(..., false) > 0. Use a half-open y interval.
inline bool Inside(const std::vector<Vertex>& ring, Vertex p) {
    if (ring.size() < 3 || !std::isfinite(p.x) || !std::isfinite(p.y)) return false;
    bool inside = false;
    Vertex a = ring.back();
    for (Vertex b : ring) {
        if (!std::isfinite(b.x) || !std::isfinite(b.y)) return false;
        const double cross = (double(b.x) - a.x) * (double(p.y) - a.y) -
                             (double(b.y) - a.y) * (double(p.x) - a.x);
        if (cross == 0 && std::min(a.x, b.x) <= p.x && p.x <= std::max(a.x, b.x) &&
            std::min(a.y, b.y) <= p.y && p.y <= std::max(a.y, b.y)) return false;
        if ((a.y > p.y) != (b.y > p.y) && (cross > 0) == (b.y > a.y)) inside = !inside;
        a = b;
    }
    return inside;
}

// One row of scratch space. ROS starts at the bottom, PGM starts at the top.
inline bool WritePGM(std::ostream& out, size_t width, size_t height, const std::vector<int8_t>& cells) {
    if (!width || !height || width > std::numeric_limits<size_t>::max() / height ||
        width * height != cells.size()) return false;
    out << "P5\n" << width << ' ' << height << "\n255\n";
    std::string row(width, '\0');
    for (size_t y = height; y && out; --y) {
        const auto* src = cells.data() + (y - 1) * width;
        for (size_t x = 0; x < width; ++x)
            row[x] = static_cast<char>(src[x] == 0 ? 255 : src[x] == 100 ? 0 : 128);
        out.write(row.data(), row.size());
    }
    return static_cast<bool>(out);
}
}  // namespace lightning::deploy
