#pragma once

#ifndef FASTER_LIO_IMU_PROCESSING_H
#define FASTER_LIO_IMU_PROCESSING_H

#include <glog/logging.h>
#include <algorithm>
#include <cstdlib>
#include <cmath>
#include <deque>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <vector>

#include "common/eigen_types.h"
#include "common/measure_group.h"
#include "common/point_def.h"
#include "core/lio/eskf.hpp"
#include "core/lio/imu_filter.h"
#include "core/lio/pose6d.h"
#include "utils/timer.h"

namespace lightning {

/// IMU处理类
class ImuProcess {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    ImuProcess();
    ~ImuProcess();

    void Reset();
    void SetExtrinsic(const Vec3d &transl, const Mat3d &rot);
    void SetGyrCov(const Vec3d &scaler);
    void SetAccCov(const Vec3d &scaler);
    void SetGyrBiasCov(const Vec3d &b_g);
    void SetAccBiasCov(const Vec3d &b_a);

    void Process(const MeasureGroup &meas, ESKF &kf_state, CloudPtr &scan, bool prediction_only = false);

    bool IsIMUInited() const { return imu_need_init_ == false; }
    void SetGapCoast(bool enabled) { gap_coast_ = enabled; }
    bool GapCoastEnabled() const { return gap_coast_; }
    double TotalCoastSeconds() const { return coast_seconds_; }
    bool RecoveringLongCoast(double stamp) const { return stamp < long_coast_until_; }
    bool Coasted() const { return coasted_; }
    void SetClockDeskew(bool enabled) { clock_deskew_ = enabled; }
    void SetUseIMUFilter(bool enabled) { use_imu_filter_ = enabled; }
    bool UseIMUFilter() const { return use_imu_filter_; }

    double GetMeanAccNorm() const { return mean_acc_.norm(); }

    Eigen::Matrix<double, 12, 12> Q_;
    Vec3d cov_acc_;
    Vec3d cov_gyr_;
    Vec3d cov_acc_scale_;
    Vec3d cov_gyr_scale_;
    Vec3d cov_bias_gyr_;
    Vec3d cov_bias_acc_;

   private:
    void IMUInit(const MeasureGroup &meas, ESKF &kf_state, int &N);
    void UndistortPcl(const MeasureGroup &meas, ESKF &kf_state, CloudPtr &pcl_out, bool prediction_only);

    static inline constexpr int max_init_count_ = 20;

    PointCloudType::Ptr cur_pcl_un_ = nullptr;
    lightning::IMUPtr last_imu_ = nullptr;
    std::deque<lightning::IMUPtr> imu_queue_;

    std::vector<Pose6D> imu_pose_;
    Mat3d R_lidar_imu_ = Mat3d ::Identity();
    Vec3d t_lidar_mu_ = Vec3d ::Zero();
    Vec3d mean_acc_ = Vec3d::Zero();
    Vec3d mean_gyr_ = Vec3d::Zero();
    Vec3d angvel_last_ = Vec3d ::Zero();
    Vec3d acc_s_last_ = Vec3d ::Zero();

    double last_lidar_end_time_ = 0;
    int init_iter_num_ = 1;
    bool b_first_frame_ = true;
    bool imu_need_init_ = true;

    bool gap_coast_ = false;
    double coast_seconds_ = 0.;
    double long_coast_until_ = 0.;
    double recovery_until_ = 0.;
    bool coasted_ = false;
    bool clock_deskew_ = false;
    bool use_imu_filter_ = true;
    IMUFilter filter_;
};

inline ImuProcess::ImuProcess() : b_first_frame_(true), imu_need_init_(true) {
    init_iter_num_ = 1;
    Q_.setZero();
    Q_.diagonal() << 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-4, 1e-5, 1e-5, 1e-5, 1e-5, 1e-5, 1e-5;
    cov_acc_ = Vec3d(0.1, 0.1, 0.1);
    cov_gyr_ = Vec3d(0.1, 0.1, 0.1);
    cov_bias_gyr_ = Vec3d(0.0001, 0.0001, 0.0001);
    cov_bias_acc_ = Vec3d(0.0001, 0.0001, 0.0001);
    mean_acc_ = Vec3d(0, 0, -1.0);
    mean_gyr_ = Vec3d(0, 0, 0);
    last_imu_.reset(new lightning::IMU());
}

inline ImuProcess::~ImuProcess() {}

inline void ImuProcess::Reset() {
    coast_seconds_ = 0.;
    recovery_until_ = long_coast_until_ = 0.;
    mean_acc_ = Vec3d(0, 0, -1.0);
    mean_gyr_ = Vec3d(0, 0, 0);
    angvel_last_.setZero();

    imu_need_init_ = true;
    init_iter_num_ = 1;
    imu_queue_.clear();
    imu_pose_.clear();
    last_imu_.reset(new lightning::IMU());
    cur_pcl_un_.reset(new PointCloudType());
}

inline void ImuProcess::SetExtrinsic(const Vec3d &transl, const Mat3d &rot) {
    t_lidar_mu_ = transl;
    R_lidar_imu_ = rot;
}

inline void ImuProcess::SetGyrCov(const Vec3d &scaler) { cov_gyr_scale_ = scaler; }

inline void ImuProcess::SetAccCov(const Vec3d &scaler) { cov_acc_scale_ = scaler; }

inline void ImuProcess::SetGyrBiasCov(const Vec3d &b_g) { cov_bias_gyr_ = b_g; }

inline void ImuProcess::SetAccBiasCov(const Vec3d &b_a) { cov_bias_acc_ = b_a; }

inline void ImuProcess::IMUInit(const MeasureGroup &meas, ESKF &kf_state, int &N) {
    /** 1. initializing the gravity_, gyro bias, acc and gyro covariance
     ** 2. normalize the acceleration measurenments to unit gravity_ **/

    Vec3d cur_acc, cur_gyr;

    if (b_first_frame_) {
        Reset();
        N = 1;
        b_first_frame_ = false;
        const auto &imu_acc = meas.imu_.front()->linear_acceleration;
        const auto &gyr_acc = meas.imu_.front()->angular_velocity;
        mean_acc_ = imu_acc;
        mean_gyr_ = gyr_acc;
    }

    for (const auto &imu : meas.imu_) {
        const auto &imu_acc = imu->linear_acceleration;
        const auto &gyr_acc = imu->angular_velocity;
        cur_acc = imu_acc;
        cur_gyr = gyr_acc;

        mean_acc_ += (cur_acc - mean_acc_) / N;
        mean_gyr_ += (cur_gyr - mean_gyr_) / N;

        cov_acc_ =
            cov_acc_ * (N - 1.0) / N + (cur_acc - mean_acc_).cwiseProduct(cur_acc - mean_acc_) * (N - 1.0) / (N * N);
        cov_gyr_ =
            cov_gyr_ * (N - 1.0) / N + (cur_gyr - mean_gyr_).cwiseProduct(cur_gyr - mean_gyr_) * (N - 1.0) / (N * N);

        N++;
    }

    auto init_state = kf_state.GetX();
    init_state.timestamp_ = meas.imu_.back()->timestamp;
    init_state.grav_ = S2(-mean_acc_ / mean_acc_.norm() * G_m_s2);
    init_state.bg_ = mean_gyr_;
    init_state.offset_t_lidar_ = t_lidar_mu_;
    init_state.offset_R_lidar_ = R_lidar_imu_;
    kf_state.ChangeX(init_state);

    auto init_P = kf_state.GetP();
    init_P.setIdentity();
    init_P(6, 6) = init_P(7, 7) = init_P(8, 8) = 0.00001;
    init_P(9, 9) = init_P(10, 10) = init_P(11, 11) = 0.00001;
    init_P(15, 15) = init_P(16, 16) = init_P(17, 17) = 0.0001;
    init_P(18, 18) = init_P(19, 19) = init_P(20, 20) = 0.001;
    init_P(21, 21) = init_P(22, 22) = 0.00001;
    kf_state.ChangeP(init_P);

    last_imu_ = meas.imu_.back();
}

inline void ImuProcess::UndistortPcl(const MeasureGroup &meas, ESKF &kf_state, CloudPtr &pcl_out, bool prediction_only) {
    const bool use_exact_gyro_scale = std::getenv("LF_EXPERIMENT_EXACT_GYRO_SCALE") != nullptr;

    /*** add the imu_ of the last frame-tail to the of current frame-head ***/
    const bool use_clock_deskew = clock_deskew_ || std::getenv("LF_EXPERIMENT_CLOCK_DESKEW") != nullptr;
    auto v_imu = meas.imu_;
    v_imu.push_front(last_imu_);
    const double &imu_end_time = v_imu.back()->timestamp;

    const double &pcl_beg_time = meas.lidar_begin_time_;
    const double &pcl_end_time = meas.lidar_end_time_;

    /*** Initialize IMU pose ***/
    auto imu_state = kf_state.GetX();
    const double anchor = last_lidar_end_time_ > 0 ? last_lidar_end_time_ : last_imu_->timestamp;
    const double integration_start = use_clock_deskew ? anchor : last_lidar_end_time_;
    // A rotating scan may overlap the preceding integration interval.
    // Rebase the recent IMU path on the corrected anchor. This is a rigid
    // transform of past poses for deskew only, never another propagation.
    size_t keep = 0;
    if (use_clock_deskew && gap_coast_ && anchor > pcl_beg_time && !imu_pose_.empty()) {
        const auto tail = imu_pose_.back();
        const Mat3d rotation = imu_state.rot_.matrix() * tail.rot.transpose();
        for (size_t i = imu_pose_.size() > 64 ? imu_pose_.size() - 64 : 0; i < imu_pose_.size(); ++i) {
            const auto &pose = imu_pose_[i];
            const double dt = pose.offset_time - tail.offset_time;
            if (dt < -.25 || dt >= -1e-8) continue;
            const double t = (anchor - pcl_beg_time) + dt;
            if (keep && t <= imu_pose_[keep-1].offset_time) continue;
            imu_pose_[keep++] = Pose6D(t, rotation * pose.acc, pose.gyr, rotation * pose.vel,
                                       imu_state.pos_ + rotation * (pose.pos - tail.pos), rotation * pose.rot);
        }
    }
    imu_pose_.resize(keep);
    imu_pose_.emplace_back(use_clock_deskew ? anchor - pcl_beg_time : 0.0, acc_s_last_, angvel_last_, imu_state.vel_, imu_state.pos_, imu_state.rot_.matrix());

    /*** forward propagation at each imu_ point ***/
    Vec3d angvel_avr, acc_avr, acc_imu, vel_imu, pos_imu;
    Mat3d R_imu;

    double dt = 0;
    Vec3d acc = Vec3d::Zero();
    Vec3d gyro = Vec3d::Zero();

    if (use_imu_filter_) {
        const auto first = use_clock_deskew && last_lidar_end_time_ > 0 ? v_imu.begin() + 1 : v_imu.begin();
        for (auto it = first; it != v_imu.end(); ++it) {
            **it = filter_.Filter(**it);
        }
    }

    // A missing burst is not a low-rate IMU sample. Keep translational
    // velocity, limit the angular extrapolation horizon and increase uncertainty.
    // Never integrate a single impact acceleration across an entire outage.
    auto coast = [&](double seconds, double age, const Vec3d *other = nullptr) {
        // Age includes earlier scans in the same interruption.
        // Require a clean interval to leave recovery after a long outage.
        if (age + seconds >= 1. || pcl_end_time < long_coast_until_) {
            long_coast_until_ = pcl_end_time + 5.;
        }
        coast_seconds_ += seconds;
        coasted_ = true;
        LOG(WARNING) << "IMU coast span_s=" << seconds << " age_s=" << age
                     << " scan_end=" << std::setprecision(16) << pcl_end_time;
        const bool cv = kf_state.ConstantVelocity();
        kf_state.SetConstantVelocity(true);
        const auto bias = kf_state.GetX().bg_;
        const double horizon = std::clamp(0.12 - age, 0., seconds);
        Vec3d rate = bias + (gyro - bias) * (horizon / seconds);
        // An isolated body swing is a poor long-horizon tilt predictor.
        // Bound the unobserved part, keeping the measured yaw unchanged.
        if (!other && meas.imu_.empty() && seconds > .06 && age < .12) {
            const Vec3d up = kf_state.GetX().rot_.inverse() * Vec3d::UnitZ();
            const Vec3d swing = gyro - bias - (gyro - bias).dot(up) * up;
            if (swing.norm() * horizon > .045) {
                rate -= swing * (std::max(0., horizon - std::max(0., .04 - age)) / seconds);
                LOG(INFO) << "Limited angular coast " << swing.norm() << " for " << horizon;
            }
        }
        // Trust the missing part of a turn only if the measured rates
        // at both ends independently support the same direction. A step
        // from rest or a sign reversal does not locate the turn in time.
        if (age < .01 && seconds > horizon && seconds <= .8 && other) {
            const Vec3d up = kf_state.GetX().rot_.inverse() * Vec3d::UnitZ();
            const double mean = (gyro - bias).dot(up);
            const double end = (*other - bias).dot(up);
            const double start = 2. * mean - end;
            if (std::abs(mean) < 1.5 && start * end > .01 && std::abs(end - start) < .25)
                rate += (1. - horizon / seconds) * mean * up;
        }
        auto noise = Q_;
        noise.block<3,3>(0,0).diagonal().setConstant(0.16);
        noise.block<3,3>(3,3).diagonal().setConstant(4.0);
        const int steps = std::clamp(static_cast<int>(std::ceil(std::min(seconds, 5.) / .02)), 1, 250);
        for (int i = 0; i < steps; ++i)
            kf_state.Predict(seconds / steps, noise, rate, Vec3d::Zero());
        kf_state.SetConstantVelocity(cv);
        angvel_last_ = rate - bias;
        acc_s_last_.setZero();
    };

    // Preserve the regular midpoint prediction within the ESKF's 100 ms
    // step bound. Empty scans and longer outages still use the coast model.
    constexpr double max_prediction_step = .1;
    // After a timeout or a multi-scan outage, do not alternate between
    // extrapolation and mid-point integration across repeated holes.
    // Require five seconds of clean sensor time before relaxing again.
    auto needs_coast = [&](double gap, double stamp, bool timeout) {
        if (gap <= .025) return false;
        if (timeout || gap > 2. * max_prediction_step || stamp < recovery_until_) {
            recovery_until_ = stamp + 5.;
            return true;
        }
        return gap > max_prediction_step;
    };
    for (auto it_imu = v_imu.begin(); it_imu < (v_imu.end() - 1); it_imu++) {
        auto &&head = *(it_imu);
        auto &&tail = *(it_imu + 1);

        if (tail->timestamp < integration_start ||
            (use_clock_deskew && tail->timestamp <= std::max(integration_start, head->timestamp))) {
            continue;
        }

        angvel_avr = .5 * (head->angular_velocity + tail->angular_velocity);
        acc_avr = .5 * (head->linear_acceleration + tail->linear_acceleration);

        acc_avr = acc_avr * G_m_s2 / mean_acc_.norm();  // - state_inout.ba;

        if (head->timestamp < integration_start) {
            dt = tail->timestamp - integration_start;
        } else {
            dt = tail->timestamp - head->timestamp;
        }

        acc = acc_avr;
        gyro = angvel_avr;

        if (gap_coast_ && needs_coast(tail->timestamp - head->timestamp, tail->timestamp, false)) {
            coast(dt, std::max(0., integration_start - head->timestamp), &tail->angular_velocity);
            imu_state = kf_state.GetX();
            imu_pose_.emplace_back(tail->timestamp - pcl_beg_time, acc_s_last_, angvel_last_,
                                   imu_state.vel_, imu_state.pos_, imu_state.rot_.matrix());
            gyro = tail->angular_velocity;
            acc = tail->linear_acceleration * (G_m_s2 / mean_acc_.norm());
            continue;  // Still integrate the valid samples after the hole.
        }

        // Keep the original error path for unbounded or invalid gaps. Only bridge a
        // short, fully bracketed interval after IMU filtering, without fabricating
        // packets or feeding estimates back into the filter.
        const bool bridge = dt > max_prediction_step && dt <= 0.2 && head->timestamp >= integration_start &&
                            std::getenv("LF_EXPERIMENT_BOUNDED_IMU_GAP") &&
                            gyro.allFinite() && acc.allFinite() && mean_acc_.norm() > 1e-6;
        if (dt > max_prediction_step && !bridge) {
            LOG(ERROR) << "get abnormal dt: " << dt;
            kf_state.SetTime((*it_imu)->timestamp);
            break;
        }

        Q_.block<3, 3>(0, 0).diagonal() = cov_gyr_;
        Q_.block<3, 3>(3, 3).diagonal() = cov_acc_;
        Q_.block<3, 3>(6, 6).diagonal() = cov_bias_gyr_;
        Q_.block<3, 3>(9, 9).diagonal() = cov_bias_acc_;
        if (bridge) {
            const int steps = static_cast<int>(std::ceil(dt / 0.01));
            LOG(WARNING) << "Bridging bounded IMU gap: " << dt << " s, substeps=" << steps;
            // Predict injects dt^2 * Q. Keep that first-order noise budget across
            // substeps, since the interpolated inputs are not independent samples.
            const ESKF::ProcessNoiseType gap_noise = Q_ * steps;
            for (int k = 0; k < steps; ++k) {
                const double u = (k + 0.5) / steps;
                gyro = (1.0 - u) * head->angular_velocity + u * tail->angular_velocity;
                acc = ((1.0 - u) * head->linear_acceleration + u * tail->linear_acceleration) *
                      (G_m_s2 / mean_acc_.norm());
                kf_state.Predict(dt / steps, gap_noise, gyro, acc);
            }
        } else {
            kf_state.Predict(dt, Q_, gyro, acc);
        }

        // LOG(INFO) << "gyro: " << gyro.transpose() << ", dt: " << dt;

        // LOG(INFO) << "acc: " << acc.transpose() << " grav: " << kf_state.GetX().grav_.vec_.norm()
        //           << ", vel: " << kf_state.GetX().vel_.transpose() << ", dt: " << dt;

        /* save the poses at each IMU measurements */
        imu_state = kf_state.GetX();
        angvel_last_ = angvel_avr - imu_state.bg_;
        acc_s_last_ = imu_state.rot_ * (acc_avr - imu_state.ba_);
        for (int i = 0; i < 3; i++) {
            acc_s_last_[i] += imu_state.grav_[i];
        }
        if (kf_state.ConstantVelocity()) {
            // Deskew with the same translational model used by prediction.
            acc_s_last_.setZero();
        }

        double &&offs_t = tail->timestamp - pcl_beg_time;
        imu_pose_.emplace_back(
            Pose6D(offs_t, acc_s_last_, angvel_last_, imu_state.vel_, imu_state.pos_, imu_state.rot_.matrix()));
    }

    /*** calculated the pos and attitude prediction at the frame-end ***/
    double note = pcl_end_time > imu_end_time ? 1.0 : -1.0;
    dt = use_clock_deskew ? std::max(0.0, pcl_end_time - std::max(imu_end_time, integration_start))
                          : note * (pcl_end_time - imu_end_time);
    // At a timeout even a partial scan can be the start of a long loss.
    if (gap_coast_ && dt > 0 &&
        (needs_coast(pcl_end_time - imu_end_time, pcl_end_time, !meas.imu_covers_end_) || meas.imu_.empty())) {
        gyro = v_imu.back()->angular_velocity;
        coast(dt, std::max(0., integration_start - imu_end_time));
    } else {
        kf_state.Predict(dt, Q_, gyro, acc);
    }

    imu_state = kf_state.GetX();
    last_imu_ = v_imu.back();
    last_lidar_end_time_ = pcl_end_time;

    if (use_clock_deskew) {
        const double end_offset = pcl_end_time - pcl_beg_time;
        if (end_offset > imu_pose_.back().offset_time) {
            imu_pose_.emplace_back(end_offset, acc_s_last_, angvel_last_, imu_state.vel_, imu_state.pos_,
                                   imu_state.rot_.matrix());
        }

    }
    // Propagation and timestamps must advance even for skipped scans. Coasting
    // overrides the skip schedule and always needs the real deskewed cloud.
    if (prediction_only && !coasted_) {
        pcl_out.reset();
        return;
    }
    /*** sort point clouds by offset time ***/
    pcl_out = meas.scan_;
    std::sort(pcl_out->points.begin(), pcl_out->points.end(),
              [](const PointType &p1, const PointType &p2) { return p1.timestamp < p2.timestamp; });

    /*** undistort each lidar point (backward propagation) ***/
    if (pcl_out->empty()) {
        return;
    }

    if (use_clock_deskew) {
        const SE3 body_from_lidar(imu_state.offset_R_lidar_, imu_state.offset_t_lidar_);
        const SE3 end_lidar_from_world = (SE3(imu_state.rot_, imu_state.pos_) * body_from_lidar).inverse();
        size_t next = 1;
        size_t cached_next = 0;
        size_t first_index = 0;
        SO3 first_rotation(imu_pose_.front().rot);
        Vec3d relative_rotation = Vec3d::Zero();
        for (auto& point : pcl_out->points) {
            const double offset = point.timestamp / 1000.0;
            while (next < imu_pose_.size() && imu_pose_[next].offset_time < offset) ++next;
            const auto& first = imu_pose_[next - 1];
            // Sorted returns in one IMU interval share the same rotation anchor.
            if (first_index != next - 1) {
                first_index = next - 1;
                first_rotation = SO3(first.rot);
            }
            SO3 rotation(first_rotation);
            Vec3d position(first.pos);
            if (offset < first.offset_time) {
                // A non-normalized stream can contain points from the preceding scan.
                const double dt = std::max(-0.025, offset - first.offset_time);
                rotation *= SO3::exp(first.gyr * dt);
                position += dt * first.vel + 0.5 * dt * dt * first.acc;
            } else if (next < imu_pose_.size()) {
                const auto& second = imu_pose_[next];
                const double fraction = (offset - first.offset_time) / (second.offset_time - first.offset_time);
                if (next != cached_next) {
                    cached_next = next;
                    relative_rotation = (rotation.inverse() * SO3(second.rot)).log();
                }
                rotation *= SO3::exp(fraction * relative_rotation);
                position += fraction * (second.pos - first.pos);
            }
            const Vec3d raw(point.x, point.y, point.z);
            const Vec3d compensated = end_lidar_from_world * (SE3(rotation, position) * (body_from_lidar * raw));
            point.x = compensated.x();
            point.y = compensated.y();
            point.z = compensated.z();
        }
        return;
    }

    auto it_pcl = pcl_out->points.end() - 1;
    for (auto it_kp = imu_pose_.end() - 1; it_kp != imu_pose_.begin(); it_kp--) {
        auto head = it_kp - 1;
        auto tail = it_kp;
        R_imu = (head->rot);
        vel_imu = (head->vel);
        pos_imu = (head->pos);
        acc_imu = (tail->acc);
        angvel_avr = (tail->gyr);

        for (; it_pcl->timestamp / double(1000) > head->offset_time; it_pcl--) {
            dt = it_pcl->timestamp / double(1000) - head->offset_time;

            /* Transform to the 'end' frame, using only the rotation
             * Note: Compensation direction is INVERSE of Frame's moving direction
             * So if we want to compensate a point at timestamp-i to the frame-e
             * p_compensate = R_imu_e ^ T * (R_i * P_i + T_ei) where T_ei is represented in global frame */
            const auto rotation = use_exact_gyro_scale ? Sophus::SO3d::exp(angvel_avr * dt)
                                                       : math::exp(angvel_avr, dt);
            Mat3d R_i(R_imu * rotation.matrix());

            Vec3d P_i(it_pcl->x, it_pcl->y, it_pcl->z);
            Vec3d T_ei(pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt - imu_state.pos_);
            Vec3d p_compensate = imu_state.offset_R_lidar_.inverse() *
                                 (imu_state.rot_.inverse() *
                                      (R_i * (imu_state.offset_R_lidar_ * P_i + imu_state.offset_t_lidar_) + T_ei) -
                                  imu_state.offset_t_lidar_);  // not accurate!

            // save Undistorted points and their rotation
            it_pcl->x = p_compensate(0);
            it_pcl->y = p_compensate(1);
            it_pcl->z = p_compensate(2);

            if (it_pcl == pcl_out->points.begin()) {
                break;
            }
        }
    }
}

inline void ImuProcess::Process(const MeasureGroup &meas, ESKF &kf_state, CloudPtr &scan, bool prediction_only) {
    coasted_ = false;
    if (meas.imu_.empty() && (imu_need_init_ || !gap_coast_)) {
        scan.reset();  // Do not feed the previous deskewed scan into the map twice.
        return;
    }

    if (imu_need_init_) {
        /// The very first lidar frame
        IMUInit(meas, kf_state, init_iter_num_);

        imu_need_init_ = true;

        last_imu_ = meas.imu_.back();

        auto imu_state = kf_state.GetX();
        if (init_iter_num_ > max_init_count_) {
            cov_acc_ *= pow(G_m_s2 / mean_acc_.norm(), 2);
            imu_need_init_ = false;

            cov_acc_ = cov_acc_scale_;
            cov_gyr_ = cov_gyr_scale_;
            LOG(INFO) << "imu init done, bg: " << imu_state.bg_.transpose() << ", ba: " << imu_state.ba_.transpose();
        } else {
            LOG(INFO) << "waiting for imu init ... " << init_iter_num_;
        }

        return;
    }

    Timer::Evaluate([&, this]() { UndistortPcl(meas, kf_state, scan, prediction_only); }, "Undistort Pcl");
}
}  // namespace lightning

#endif
