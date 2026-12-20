#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <ostream>
#include <exception>

namespace lightning {
// Callback fields are written in the mutually exclusive ROS callback group.
// Only the sensor worker records waits. Save reads both after draining it.
struct InputAudit {
    using Clock = std::chrono::steady_clock;
    size_t received = 0;
    size_t publisher_peak = 0;
    size_t query_errors = 0;
    template <class Subscription>
    Clock::time_point Receive(const Subscription& sub, size_t stride) {
        const auto start = Clock::now();
        if (received++ % stride == 0) {
            try {
                publisher_peak = std::max(publisher_peak, sub->get_publisher_count());
            } catch (const std::exception&) {
                ++query_errors;
            }
        }
        return start;
    }

    std::array<size_t, 2001> bins{};
    size_t observed = 0;
    double max_ms = 0.;
    void Observe(Clock::time_point start, Clock::time_point now = Clock::now()) {
        const double ms = std::chrono::duration<double, std::milli>(now - start).count();
        ++bins[std::min<size_t>(bins.size() - 1, static_cast<size_t>(ms))];
        ++observed;
        max_ms = std::max(ms, max_ms);
    }
    // Nearest-rank percentile, rounded down to milliseconds, capped at 2000.
    int P99() const {
        if (!observed) return -1;
        size_t remaining = observed - observed / 100;
        for (size_t i = 0; i < bins.size(); ++i) {
            if (bins[i] >= remaining) return static_cast<int>(i);
            remaining -= bins[i];
        }
        return -1;
    }
    void Write(std::ostream& out, const char* name, size_t worker, bool online) const {
        out << name << ',' << (online ? "online" : "offline") << ',';
        if (online) out << received;
        out << ',' << worker;
        if (online) {
            out << ',' << publisher_peak << ',' << query_errors << ',' << observed << ',';
            if (observed) out << P99();
            out << ',';
            if (observed) out << max_ms;
        } else {
            out << ",,,,,";
        }
        out << '\n';
    }
};
}  // namespace lightning
