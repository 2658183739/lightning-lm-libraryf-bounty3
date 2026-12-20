#pragma once

#include <cstddef>

namespace lightning::revisit_support {
inline bool HasBothSurfaces(std::size_t lateral, std::size_t horizontal) {
    return lateral >= 8 && horizontal >= 8;
}
}  // namespace lightning::revisit_support
