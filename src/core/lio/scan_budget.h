#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace lightning::sampling {

// Queue watermarks in sensor messages and actual bytes. Separate recovery
// thresholds prevent isolated bursts from repeatedly changing the sampling.
inline int Pressure(int previous, size_t messages, size_t bytes) {
    constexpr size_t mb = 1024 * 1024;
    if (messages >= 550 || bytes >= 32 * mb) return 2;
    if (previous == 2 && (messages >= 300 || bytes >= 16 * mb)) return 2;
    if (messages >= 128 || bytes >= 6 * mb) return 1;
    if (previous && (messages >= 80 || bytes >= 4 * mb)) return 1;
    return 0;
}

// React to congestion immediately. Only count consecutive lidar callbacks
// below the existing recovery watermarks. A failed match cancels all limits.
inline int StablePressure(int current, size_t messages, size_t bytes, int& quiet, bool valid) {
    const int requested = valid ? Pressure(current, messages, bytes) : 0;
    if (valid && requested < current && ++quiet < (current == 2 ? 3 : 6)) return current;
    quiet = 0;
    return requested;
}

// Decide before the first insertion. Low support can justify a finer map
// without implying that the scene actually contains opposing walls.
struct StartupSupport {
    int sparse = 0, walls = 0;
    bool Update(size_t retained, bool parallel) {
        // Re-filtering at stride 3 changes the very count used for the
        // decision. Do not erase the startup classification on the next scan.
        if (sparse >= 2 || walls >= 2) return false;
        sparse = retained >= 512 && retained < 2048 ? sparse + 1 : 0;
        walls = parallel ? walls + 1 : 0;
        return sparse >= 2 || walls >= 2;
    }
};

// Late entry uses synchronized, deskewed scans. Keep the live map and its
// voxel coordinates intact. Exit more slowly than entry to tolerate doors.
struct WallTracker {
    bool active = false;
    int streak = 0;
    bool Update(bool parallel) {
        if (active == parallel) {
            streak = 0;
            return false;
        }
        if (++streak < (active ? 8 : 3)) return false;
        active = parallel;
        streak = 0;
        return true;
    }
};

// Mid360 full-rate localization only. Repeated multi-scan outages after
// observing a dense stream are different from a deliberately slow sensor.
// Latch the conservative model for the filter lifetime: its accelerometer
// bias and gravity covariance are no longer trained while coasting.
struct OutageDetector {
    int normal = 0;
    double previous = -1., first_gap = -1.;
    bool Update(double stamp) {
        const double dt = stamp - previous;
        const bool reset = previous < 0. || !std::isfinite(stamp) || !(dt > 0.);
        previous = std::isfinite(stamp) ? stamp : -1.;
        if (reset) {
            normal = 0;
            first_gap = -1.;
            return false;
        }
        if (dt >= .07 && dt <= .13) normal = std::min(32, normal + 1);
        if (dt < .25 || normal < 24) return false;
        const bool burst = first_gap >= 0. && stamp - first_gap <= 8.;
        first_gap = stamp;
        return burst || dt >= .75;
    }
};

inline int Stride(int configured, int level, size_t points) {
    if (!level || points <= 10000) return configured;
    const size_t goal = level == 1 ? 3500 : 1800;
    // Avoid locking to an even ring period. Never densify the configured input.
    return std::max(configured, static_cast<int>(std::min<size_t>(63, 1 + (points - 1) / goal)) | 1);
}

// Once a passage separates two open rooms, both endpoints may have
// already lost the wall signature. Keep its last confirmed span in the
// candidate interval. An isolated false wall detection cannot mark a span.
template <class WallAt>
size_t LastPassage(size_t count, WallAt wall) {
    for (size_t end = count; end > 1; --end)
        if (wall(end - 1) && wall(end - 2)) return end - 1;
    return 0;
}

// For a short circular arc, the chord error is approximately length * angle / 8.
// Bound interpolation on moving bends without adding nodes for tiny jitter.
inline bool TurningChord(double travel, double angle) {
    return travel > .25 && angle > .04 && travel * angle > .08;
}

// A long chord can interpolate motion into the stationary part of a start.
// For constant acceleration the maximum interpolation error is |dv| * dt / 8.
// Capture a measured scan above 2 cm, ignoring tiny motions and short intervals.
inline bool StartingChord(double travel, double dt, double delta_v) {
    return travel > .04 && dt >= .3 && delta_v * dt > .16;
}

// A match on continuous repeated walls is not evidence of a revisit.
// Accept a close pass or an approach of at least one nominal keyframe
// interval from the furthest point. Distances use unoptimized 3D odometry.
template <class Distance>
bool Reapproached(size_t first, size_t last, Distance distance) {
    const double current = distance(last);
    if (!std::isfinite(current)) return false;
    if (current <= 6.) return true;
    for (size_t i = last; i > first + 1;) {
        const double d = distance(--i);
        if (std::isfinite(d) && d >= current + 2.) return true;
    }
    return false;
}

// Test for two opposing walls in the sensor frame. An elongated scan alone
// is insufficient: reject a single facade, open ground and sparse returns.
template <class Cloud>
bool ParallelWalls(const Cloud& points) {
    auto usable = [](const auto& p) {
        const double r2 = p.x * p.x + p.y * p.y;
        return std::abs(p.z) < 1.3 && r2 > .3 && r2 < 576.;
    };
    double x = 0, y = 0, xx = 0, yy = 0, xy = 0;
    size_t n = 0;
    for (const auto& p : points) {
        if (!usable(p)) continue;
        ++n;
        x += p.x;
        y += p.y;
        xx += p.x * p.x;
        yy += p.y * p.y;
        xy += p.x * p.y;
    }
    if (n < 256) return false;
    xx -= x * x / n;
    yy -= y * y / n;
    xy -= x * y / n;
    const double delta = std::hypot(xx - yy, 2 * xy);
    if (xx + yy <= delta || 3 * delta < xx + yy) return false;
    const double angle = .5 * std::atan2(2 * xy, xx - yy);
    const double a = -std::sin(angle), b = std::cos(angle);
    std::array<std::array<size_t, 60>, 2> histogram{};
    for (const auto& p : points) {
        if (!usable(p)) continue;
        const double d = a * p.x + b * p.y;
        if (std::abs(d) >= .3 && std::abs(d) < 6.3) {
            const auto bin = static_cast<size_t>((std::abs(d) - .3) * 10);
            if (bin < 60) ++histogram[d < 0][bin];
        }
    }
    size_t total = 0;
    for (const auto& side : histogram) {
        size_t peak = 0;
        for (size_t i = 1; i < side.size(); ++i) peak = std::max(peak, side[i - 1] + side[i]);
        if (peak < .18 * n) return false;
        total += peak;
    }
    return total >= .5 * n;
}

}  // namespace lightning::sampling
