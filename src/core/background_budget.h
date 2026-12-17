#pragma once
#include <algorithm>
#include <chrono>
#include <thread>
#ifdef __linux__
#include <sched.h>
#include <time.h>
#endif

namespace lightning {
// Reserve part of a single allowed CPU for sensor callbacks and control.
// Check at natural boundaries only. Time off CPU counts toward the break.
// Never allocate a growing debt or delay the foreground estimator.
class BackgroundBudget {
    using Clock = std::chrono::steady_clock;
    bool enabled_ = false;
    double cpu_ = 0.;
    Clock::time_point start_;
    static double Seconds() {
#ifdef __linux__
        timespec ts{};
        if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &ts) == 0)
            return static_cast<double>(ts.tv_sec) + ts.tv_nsec * 1.e-9;
#endif
        return -1.;
    }
   public:
    explicit BackgroundBudget(bool background = true) {
#ifdef __linux__
        cpu_set_t mask;
        enabled_ = background && sched_getaffinity(0, sizeof(mask), &mask) == 0 && CPU_COUNT(&mask) == 1;
        if (enabled_) {
            start_ = Clock::now();
            cpu_ = Seconds();
            enabled_ = cpu_ >= 0.;
        }
#endif
    }
    void Checkpoint() {
        if (!enabled_) return;
        const double used = Seconds() - cpu_;
        if (used < .004) return;
        const double wall = std::chrono::duration<double>(Clock::now() - start_).count();
        const double delay = std::min(.045, used / .38 - wall);
        if (delay > 0.) std::this_thread::sleep_for(std::chrono::duration<double>(delay));
        start_ = Clock::now();
        cpu_ = Seconds();
        enabled_ = cpu_ >= 0.;
    }
};
}  // namespace lightning
