// Build with C++17, including src/ on the header search path.
#include "core/lio/structure_grid.h"

#include <cassert>
#include <vector>

struct Point { float x, y, z; };
struct Origin {
    double x() const { return 0.; }
    double y() const { return 0.; }
    double z() const { return 0.; }
};
using Cloud = std::vector<Point>;

int main() {
    const std::vector<Origin> path(1);
    // Each column has one return per height band, including its anchor.
    // The low point is kept even though it has no vertical structure.
    Cloud base{{-5.f, 0.f, -1.f}};
    for (int level = 0; level < 12; ++level) {
        for (int column = 0; column < 3; ++column) {
            if (level >= 9 + column + (column == 2)) continue;
            base.push_back({column - 2.08f, .01f, 3.25f + level});
        }
    }
    const Cloud spare{
        {-2.15f, .01f, 3.25f},  // eight other bands, below the threshold
        {-1.15f, .01f, 3.25f},  // nine bands, complete map only
        {-.15f, .01f, 3.25f},   // eleven bands, both exports
        {-.151f, .01f, 3.25f},  // neighboring fine cell
        {-.152f, .01f, 3.25f},  // duplicate of the preceding fine cell
        {-.08f, .01f, 3.25f},   // already in the uniform grid
        { .01f, .01f, 3.25f},   // extends into a previously empty metre cell
        {-.32f, .01f, 3.25f},   // close only to an added point
        {-5.f, .01f, -1.1f},    // low
    };
    Cloud loc = base, full;
    lightning::structure::Compact(loc, path, &spare, &full);
    assert(full.size() == base.size() + 3 && loc.size() == base.size() + 2);
    for (size_t i = 0; i < base.size(); ++i) {
        assert(full[i].x == base[i].x && full[i].y == base[i].y && full[i].z == base[i].z);
    }
    assert(full[base.size()].x == spare[1].x);
    assert(loc[base.size()].x == spare[2].x && loc.back().x == spare[3].x);
    assert(loc.front().z == -1.f);
    Cloud old = base;
    lightning::structure::Compact(old, path);
    assert(old.size() == base.size());
}
