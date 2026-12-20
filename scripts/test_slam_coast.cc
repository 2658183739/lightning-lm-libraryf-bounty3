// Synthetic IMU + small scans. No dataset or ROS daemon needed.
#include "core/lio/imu_processing.hpp"
#include "core/ivox3d/ivox3d.h"
#include <random>
#include <cassert>
using namespace lightning;
static MeasureGroup sample(double t, int count, double yaw = 0.) {
    MeasureGroup group;
    group.lidar_begin_time_ = t - .1;
    group.lidar_end_time_ = t;
    group.scan_.reset(new PointCloudType);
    PointType p{};
    p.x = 1.f;
    p.timestamp = 50;
    group.scan_->push_back(p);
    for (int i = 0; i < count; ++i) {
        auto m = std::make_shared<IMU>();
        m->linear_acceleration.z() = G_m_s2;
        m->angular_velocity.z() = yaw;
        m->timestamp = t - .005 * (count - 1 - i);
        group.imu_.push_back(m);
    }
    return group;
}
// Recovery uses only the distance of the nearest XYZ hit. Check against
// the original K=1 search, including empty, dense and evicted cells.
static void CheckRecoveryDistances() {
    using Grid = IVox<3, IVoxNodeType::XYZ, PointType>;
    std::mt19937 rng(143);
    std::uniform_real_distribution<float> sample(-.65f, .65f);
    auto point = [&] {
        PointType p{};
        p.x = sample(rng);
        p.y = sample(rng);
        p.z = sample(rng);
        return p;
    };
    for (auto stencil : {Grid::NearbyType::CENTER, Grid::NearbyType::NEARBY6,
                         Grid::NearbyType::NEARBY18, Grid::NearbyType::NEARBY26}) {
        Grid::Options options;
        options.nearby_type_ = stencil;
        options.capacity_ = 128;
        Grid grid(options);
        Grid::PointVector hits;
        std::vector<Grid::DistPoint> scratch;
        auto check = [&](const PointType& q) {
            Grid::Neighborhood cell;
            hits.clear();
            grid.GetClosestPoint(q, hits, 1, 1., scratch, &cell);
            for (float cap : {.16f, .36f}) {
                float ref = cap;
                if (!hits.empty()) {
                    const Vec3f delta = hits.front().getVector3fMap() - q.getVector3fMap();
                    ref = std::min(ref, delta.squaredNorm());
                }
                assert(grid.CappedSquaredDistance(q, cap) == ref);
            }
        };
        check(point());
        for (int batch = 0; batch < 10; ++batch) {
            Grid::PointVector points(500);
            for (auto& p : points) p = point();
            grid.AddPoints(points);
            check(points.back());
            for (int i = 0; i < 500; ++i) check(point());
        }
    }
}

int main() {
    CheckRecoveryDistances();
    for (bool recover : {false, true}) {
        ImuProcess process;
        process.SetUseIMUFilter(false);
        process.SetClockDeskew(true);
        process.SetGapCoast(recover);
        process.SetAccCov(Vec3d::Constant(.1));
        process.SetGyrCov(Vec3d::Constant(.1));
        ESKF filter;
        filter.Init(ESKF::Options{});
        CloudPtr scan;
        process.Process(sample(1., 21), filter, scan);
        assert(process.IsIMUInited() && !scan);
        process.Process(sample(1.1, 20), filter, scan);
        assert(scan && !process.Coasted());
        const auto earlier = scan;
        auto empty = sample(1.2, 0);
        process.Process(empty, filter, scan);
        assert(scan != earlier);
        if (!recover) {
            assert(!scan);
            continue;
        }
        assert(scan == empty.scan_ && process.Coasted());
        assert(std::abs(filter.GetX().timestamp_ - 1.2) < 1.e-8);
        // A long unobserved interval, then 19 real steps of yaw motion.
        process.Process(sample(2., 20, 1.), filter, scan);
        assert(process.Coasted() && !filter.ConstantVelocity());
        assert(std::abs(filter.GetX().timestamp_ - 2.) < 1.e-8);
        // Allow the existing S2 (9.809) vs point_def (9.81) gravity convention.
        assert(filter.GetX().pos_.norm() < .0002);
        assert(std::abs(filter.GetX().rot_.log().z() - .105) < 1.e-7);
        assert(filter.GetP().allFinite());
        filter.SetConstantVelocity(true);
        process.Process(sample(2.1, 0), filter, scan);
        assert(process.Coasted() && filter.ConstantVelocity());
        process.Process(sample(2.2, 20), filter, scan);
        process.Process(sample(2.3, 20), filter, scan);
        assert(!process.Coasted() && filter.ConstantVelocity());
        assert(std::abs(filter.GetX().timestamp_ - 2.3) < 1.e-8);
        process.Process(sample(2.4, 20, 1.), filter, scan, true);
        assert(!scan && !process.Coasted());
        assert(std::abs(filter.GetX().timestamp_ - 2.4) < 1.e-8);
        // A point from the preceding skipped interval sees 150 ms of yaw.
        auto overlap = sample(2.5, 20, 1.);
        overlap.lidar_begin_time_ = 2.30;
        for (int i : {51, 52, 53, 54, 56}) {
            auto point = overlap.scan_->front();
            point.timestamp = i;
            overlap.scan_->push_back(point);
        }
        process.Process(overlap, filter, scan);
        assert(scan && !process.Coasted());
        assert(std::abs(scan->front().y + std::sin(.15)) < 1.e-5);
        assert(scan->size() == 6);
        for (const auto &point : scan->points) {
            const double yaw = .20 - point.timestamp * .001;
            assert(std::abs(point.y + std::sin(yaw)) < 1.e-5);
            assert(std::abs(point.x - std::cos(yaw)) < 1.e-5);
        }
        auto hole = sample(2.6, 0);
        process.Process(hole, filter, scan, true);
        assert(scan == hole.scan_ && process.Coasted());
        process.Process(sample(2.7, 20, 1.), filter, scan);
        const auto start = filter.GetX().rot_;
        process.Process(sample(3.2, 1, 1.), filter, scan);
        assert(process.Coasted());
        assert(std::abs((start.inverse() * filter.GetX().rot_).log().z() - .5) < 1.e-6);
    }
    // Short gaps with real measurements retain acceleration and time.
    ImuProcess bounded;
    bounded.SetUseIMUFilter(false);
    bounded.SetClockDeskew(true);
    bounded.SetGapCoast(true);
    bounded.SetAccCov(Vec3d::Constant(.1));
    bounded.SetGyrCov(Vec3d::Constant(.1));
    ESKF filter;
    filter.Init(ESKF::Options{});
    CloudPtr scan;
    bounded.Process(sample(1., 21), filter, scan);
    auto interval = sample(1.1, 11);
    for (auto& m : interval.imu_) m->linear_acceleration.x() = 1.;
    bounded.Process(interval, filter, scan);
    assert(scan && !bounded.Coasted() && filter.GetX().vel_.x() > .06);
    assert(std::abs(filter.GetX().timestamp_ - 1.1) < 1.e-8);
    auto tail = sample(1.2, 10);
    for (auto& m : tail.imu_) m->timestamp -= .05;
    tail.imu_covers_end_ = true;
    bounded.Process(tail, filter, scan);
    assert(scan && !bounded.Coasted() && filter.GetP().allFinite());
    auto timeout = sample(1.3, 10);
    for (auto& m : timeout.imu_) m->timestamp -= .05;
    bounded.Process(timeout, filter, scan);
    assert(scan && bounded.Coasted() && std::abs(bounded.TotalCoastSeconds() - .05) < 1.e-6);
    bounded.Process(sample(1.45, 1), filter, scan);
    assert(bounded.Coasted() && bounded.TotalCoastSeconds() > .1);
    bounded.Process(sample(1.55, 11), filter, scan);
    assert(bounded.Coasted());  // Same 50 ms gap during recovery.
    for (int i = 1; i <= 51; ++i) {
        bounded.Process(sample(1.55 + .1 * i, 20), filter, scan);
        assert(!bounded.Coasted());
    }
    bounded.Process(sample(6.75, 11), filter, scan);
    assert(scan && !bounded.Coasted() && filter.GetP().allFinite());
    bounded.Process(sample(7.05, 1), filter, scan);
    assert(bounded.Coasted());
    bounded.Process(sample(7.15, 11), filter, scan);
    assert(bounded.Coasted());
    assert(!bounded.RecoveringLongCoast(7.15));
    for (int i = 1; i <= 12; ++i) bounded.Process(sample(7.15 + i * .1, 0), filter, scan);
    assert(bounded.RecoveringLongCoast(8.35));
    assert(!bounded.RecoveringLongCoast(13.36));
    for (int i = 1; i <= 30; ++i) bounded.Process(sample(8.35 + i * .1, 20), filter, scan);
    bounded.Process(sample(11.45, 0), filter, scan);
    assert(bounded.RecoveringLongCoast(13.36));
    for (int i = 1; i <= 52; ++i) bounded.Process(sample(11.45 + i * .1, 20), filter, scan);
    assert(!bounded.RecoveringLongCoast(16.65));
    bounded.Reset();
    assert(!bounded.RecoveringLongCoast(8.35));
    std::cout << "SLAM IMU coast checks passed\n";
}

