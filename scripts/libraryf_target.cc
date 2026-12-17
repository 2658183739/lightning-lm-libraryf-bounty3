// Deliberately independent of ROS. Exercise the installed TBB headers and
// dynamic runtime together, using the common classic TBB / oneTBB API.
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <iostream>
#include <sstream>
#include "utils/deploy_grid.h"

int main() {
    std::vector<int> out(65536, -1);
    tbb::parallel_for(tbb::blocked_range<int>(0, int(out.size()), 128),
                      [&](const tbb::blocked_range<int>& r) {
                          for (int i = r.begin(); i < r.end(); ++i) out[i] = i ^ 0x5a;
                      });
    for (int i = 0; i < int(out.size()); ++i)
        if (out[i] != (i ^ 0x5a)) return 1;

    using namespace lightning::deploy;
    const std::vector<Vertex> ring{{0, 0}, {4, 0}, {4, 4}, {2, 2}, {0, 4}};
    if (!Inside(ring, {2, 1}) || Inside(ring, {2, 3}) || Inside(ring, {3, 3}) ||
        Inside(ring, {0, 0}) || Inside({}, {0, 1})) return 2;
    std::ostringstream pgm;
    if (!WritePGM(pgm, 3, 2, {0, -1, 100, 100, 0, 50}) ||
        pgm.str() != std::string("P5\n3 2\n255\n") + std::string("\0\xff\x80\xff\x80\0", 6) ||
        WritePGM(pgm, 3, 3, {0}) || WritePGM(pgm, 0, 1, {})) return 3;
    std::cout << "OK: TBB parallel_for (65536), polygon edges and binary PGM\n";
}
