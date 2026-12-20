#pragma once

#include <algorithm>
#if defined(__linux__)
#include <sched.h>
#endif
#if defined(__GLIBC__)
#include <malloc.h>
#endif
#ifdef _OPENMP
#include <omp.h>
#endif

namespace lightning {
// A quota is not a CPU count. Honour the process affinity without modifying
// scheduling, the cgroup or the caller's CPU mask. Keep four as the ceiling.
inline int MappingConcurrency() {
    int limit = 4;
#if defined(__linux__)
    cpu_set_t allowed;
    if (::sched_getaffinity(0, sizeof(allowed), &allowed) == 0)
        limit = std::clamp(CPU_COUNT(&allowed), 1, 4);
#endif
    if (limit == 1) {
#ifdef _OPENMP
        omp_set_num_threads(1);
#endif
#if defined(__GLIBC__)
        // Do not create one arena per ROS / DDS thread on a single CPU.
        ::mallopt(M_ARENA_MAX, 2);
#endif
    }
    return limit;
}
}  // namespace lightning
