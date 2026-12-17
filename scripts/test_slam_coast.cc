// Synthetic IMU + single-point scans. No dataset or ROS daemon needed.
#include "core/lio/imu_processing.hpp"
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
int main() {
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
        process.Process(overlap, filter, scan);
        assert(scan && !process.Coasted());
        assert(std::abs(scan->front().y + std::sin(.15)) < 1.e-5);
        auto hole = sample(2.6, 0);
        process.Process(hole, filter, scan, true);
        assert(scan == hole.scan_ && process.Coasted());
        process.Process(sample(2.7, 20, 1.), filter, scan);
        const auto start = filter.GetX().rot_;
        process.Process(sample(3.2, 1, 1.), filter, scan);
        assert(process.Coasted());
        assert(std::abs((start.inverse() * filter.GetX().rot_).log().z() - .5) < 1.e-6);
    }
    std::cout << "SLAM IMU coast checks passed\n";
}

