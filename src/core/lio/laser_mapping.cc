#if defined(__GLIBC__) || defined(__linux__)
#include <boost/iterator/counting_iterator.hpp>
#include <malloc.h>
#endif
#include <pcl/common/transforms.h>
#include "vertical_support164.h"
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <atomic>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <numeric>
#include <map>
#include <cmath>
#include <stdexcept>

#include "common/options.h"
#include "core/lio/scan_budget.h"
#include "core/lightning_math.hpp"
#include "laser_mapping.h"
#include "place165.h"
#include "trust166.h"
#include "structure_grid.h"
#include "core/background_budget.h"
#include "compact_pcd.h"
#include <pcl/io/pcd_io.h>
#include <stdexcept>
#include "core/lio/imu_processing.hpp"
#include <array>
#include "ui/pangolin_window.h"
#include "wrapper/ros_utils.h"
#include "utils/console.h"
#include "utils/pointcloud_utils.h"

namespace lightning {
namespace {

// These temporary reference maps are independent of the quarantine layer.
// Both radii visit exactly the same cells. Keep the two reduction orders.
double PairedReferenceScore(const std::vector<Vec3f> &rays, const Vec3f &origin, const Mat3f &rotation,
                            size_t split, float inner_sq, float outer_sq, LaserMapping::IVoxType &reference) {
    double inner = 0., outer = 0.;
    for (size_t k = split; k < rays.size(); k += 2) {
        PointType pt{};
        pt.getVector3fMap() = rotation * rays[k] + origin;
        const float d = reference.CappedSquaredDistance(pt, outer_sq);
        inner += std::max(0.f, 1.f - std::min(inner_sq, d) / inner_sq);
        outer += std::max(0.f, 1.f - d / outer_sq);
    }
    return (inner + outer) / std::max<size_t>(1, rays.size());
}

// Fit in the local centroid frame so that a plane through the origin is
// well conditioned. The longest cross product of covariance columns gives
// a normal without inverting a nearly singular matrix. Reject line-like
// sets using a scale-free area test, then check every point in metres.
bool FitSparsePlane(Vec4f &plane, const PointVector &current, float threshold = .025f) {
    Vec3f center = Vec3f::Zero();
    for (const auto &p : current) center += p.getVector3fMap();
    center /= float(current.size());
    Mat3f cov = Mat3f::Zero();
    for (const auto &p : current) {
        const Vec3f d = p.getVector3fMap() - center;
        cov.noalias() += d * d.transpose();
    }
    const Vec3f a = cov.col(0).cross(cov.col(1));
    const Vec3f b = cov.col(1).cross(cov.col(2));
    const Vec3f c = cov.col(2).cross(cov.col(0));
    const Vec3f ab = a.squaredNorm() > b.squaredNorm() ? a : b;
    Vec3f n = ab.squaredNorm() > c.squaredNorm() ? ab : c;
    const float length = n.norm();
    if (!(length > .02f * cov.trace() * cov.trace())) return false;
    n /= length;
    plane.head<3>() = n;
    plane[3] = -n.dot(center);
    for (const auto &p : current)
        if (std::abs(n.dot(p.getVector3fMap()) + plane[3]) > threshold) return false;
    return true;
}

}  // namespace

NavState LaserMapping::GetIMUState() const {
    if (p_imu_->IsIMUInited() && !flg_first_scan_) {
        return kf_imu_.GetX();
    } else {
        NavState s;
        s.pose_is_ok_ = false;
        return s;
    }
}

bool LaserMapping::Init(const std::string &config_yaml) {
    LOG(INFO) << "init laser mapping from " << config_yaml;
    if (!LoadParamsFromYAML(config_yaml)) {
        return false;
    }

    // localmap init (after LoadParams)
    ivox_ = std::make_shared<IVoxType>(ivox_options_);

    // esekf init
    ESKF::Options eskf_options;
    eskf_options.max_iterations_ = fasterlio::NUM_MAX_ITERATIONS;
    eskf_options.epsi_ = 1e-3 * Eigen::Matrix<double, 23, 1>::Ones();
    eskf_options.lidar_obs_func_ = [this](NavState &s, ESKF::CustomObservationModel &obs) { ObsModel(s, obs); };
    eskf_options.use_aa_ = use_aa_;
    kf_.Init(eskf_options);

    return true;
}

bool LaserMapping::LoadParamsFromYAML(const std::string &yaml_file) {
    // get params from yaml
    int lidar_type, ivox_nearby_type;
    double gyr_cov, acc_cov, b_gyr_cov, b_acc_cov;
    double filter_size_scan;
    Vec3d lidar_T_wrt_IMU;
    Mat3d lidar_R_wrt_IMU;

    auto yaml = YAML::LoadFile(yaml_file);
    try {
        fasterlio::NUM_MAX_ITERATIONS = yaml["fasterlio"]["max_iteration"].as<int>();
        fasterlio::ESTI_PLANE_THRESHOLD = yaml["fasterlio"]["esti_plane_threshold"].as<float>();

        filter_size_scan = yaml["fasterlio"]["filter_size_scan"].as<float>();
        filter_size_map_min_ = yaml["fasterlio"]["filter_size_map"].as<float>();
        keep_first_imu_estimation_ = yaml["fasterlio"]["keep_first_imu_estimation"].as<bool>();
        gyr_cov = yaml["fasterlio"]["gyr_cov"].as<float>();
        acc_cov = yaml["fasterlio"]["acc_cov"].as<float>();
        b_gyr_cov = yaml["fasterlio"]["b_gyr_cov"].as<float>();
        b_acc_cov = yaml["fasterlio"]["b_acc_cov"].as<float>();
        preprocess_->Blind() = yaml["fasterlio"]["blind"].as<double>();
        preprocess_->TimeScale() = yaml["fasterlio"]["time_scale"].as<double>();
        lidar_type = yaml["fasterlio"]["lidar_type"].as<int>();
        preprocess_->NumScans() = yaml["fasterlio"]["scan_line"].as<int>();
        preprocess_->PointFilterNum() = yaml["fasterlio"]["point_filter_num"].as<int>();
        extrinsic_est_en_ = yaml["fasterlio"]["extrinsic_est_en"].as<bool>();
        extrinT_ = yaml["fasterlio"]["extrinsic_T"].as<std::vector<double>>();
        extrinR_ = yaml["fasterlio"]["extrinsic_R"].as<std::vector<double>>();

        ivox_options_.resolution_ = yaml["fasterlio"]["ivox_grid_resolution"].as<float>();
        ivox_nearby_type = yaml["fasterlio"]["ivox_nearby_type"].as<int>();
        use_aa_ = yaml["fasterlio"]["use_aa"].as<bool>();
        // Preserve the historical default, but honor the Mid360 preset's raw IMU setting.
        p_imu_->SetUseIMUFilter(yaml["fasterlio"]["imu_filter"].as<bool>(true));
        const auto motion_model = yaml["fasterlio"]["motion_model"].as<std::string>("inertial");
        if (motion_model != "inertial" && motion_model != "constant_velocity") {
            LOG(ERROR) << "Unknown motion_model: " << motion_model;
            return false;
        }
        kf_.SetConstantVelocity(motion_model == "constant_velocity");
        options_.kf_dis_th_ = yaml["fasterlio"]["kf_dis_th"].as<double>(options_.kf_dis_th_);
        options_.kf_angle_th_ =
            yaml["fasterlio"]["kf_angle_th"].as<double>(options_.kf_angle_th_ * 180.0 / M_PI) * M_PI / 180.0;
        if (options_.kf_dis_th_ <= 0 || options_.kf_angle_th_ <= 0) {
            LOG(ERROR) << "Keyframe thresholds must be positive";
            return false;
        }

        skip_lidar_num_ = yaml["fasterlio"]["skip_lidar_num"].as<int>();
        enable_skip_lidar_ = skip_lidar_num_ > 0;
        adaptive_input_ = std::getenv("LF_EXPERIMENT_ADAPTIVE_INPUT") && lidar_type == 3;
        configured_stride_ = preprocess_->PointFilterNum();
        probe_walls_ = adaptive_input_ && options_.is_in_slam_mode_ && skip_lidar_num_ == 0 &&
                       std::getenv("LF_EXPERIMENT_PARALLEL_WALLS") && !std::getenv("LF_EXPERIMENT_SPARSE_INPUT") &&
                       configured_stride_ == 6 && filter_size_scan >= .49 && filter_size_map_min_ >= .49 &&
                       ivox_options_.resolution_ >= .49;
        late_history_ = adaptive_input_ && std::getenv("LF_EXPERIMENT_LATE_HISTORY");
        if (adaptive_input_ && (skip_lidar_num_ >= 2 || std::getenv("LF_EXPERIMENT_SPARSE_INPUT"))) {
            // A causal multi-stage gyro filter adds phase lag between sparse corrections.
            p_imu_->SetUseIMUFilter(false);
            p_imu_->SetClockDeskew(true);
            // Sparse localization must not integrate the last sample across a sensor outage.
            // Keep legacy configurations and the full-rate front end unchanged.
            const bool coast_mapping = options_.is_in_slam_mode_ && std::getenv("LF_EXPERIMENT_GAP_COAST");
            const bool coast_localization = !options_.is_in_slam_mode_ && skip_lidar_num_ >= 2 &&
                                            std::getenv("LF_EXPERIMENT_LOAD_BUDGET") &&
                                            std::getenv("LF_EXPERIMENT_LOCALIZATION_COAST");
            p_imu_->SetGapCoast(coast_mapping || coast_localization);
            // Sparse voxel cap retains more spatial constraints per correction.
            // Respect finer user settings and the independent local iVox resolution.
            if (filter_size_scan > .45f) filter_size_scan = .45f;
            if (filter_size_map_min_ > .45f) filter_size_map_min_ = .45f;
            LOG(INFO) << "Sparse voxel sizes: " << filter_size_scan << " / " << filter_size_map_min_;
            LOG(INFO) << "Sparse lidar updates: retain the raw angular rates";
        }

    } catch (...) {
        LOG(ERROR) << "bad conversion";
        return false;
    }

    LOG(INFO) << "lidar_type " << lidar_type;
    if (lidar_type == 1) {
        preprocess_->SetLidarType(LidarType::AVIA);
        LOG(INFO) << "Using Livox LiDAR";
    } else if (lidar_type == 2) {
        preprocess_->SetLidarType(LidarType::VELO32);
        LOG(INFO) << "Using Velodyne 32 Lidar";
    } else if (lidar_type == 3) {
        preprocess_->SetLidarType(LidarType::ROBOSENSE);
        LOG(INFO) << "Using RoboSense LiDAR";
    } else {
        LOG(WARNING) << "unknown lidar_type";
        return false;
    }

    if (ivox_nearby_type == 0) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::CENTER;
    } else if (ivox_nearby_type == 6) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY6;
    } else if (ivox_nearby_type == 18) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY18;
    } else if (ivox_nearby_type == 26) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY26;
    } else {
        LOG(WARNING) << "unknown ivox_nearby_type, use NEARBY18";
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY18;
    }

    voxel_scan_.setLeafSize(filter_size_scan, filter_size_scan, filter_size_scan);

    lidar_T_wrt_IMU = math::VecFromArray<double>(extrinT_);
    lidar_R_wrt_IMU = math::MatFromArray<double>(extrinR_);

    p_imu_->SetExtrinsic(lidar_T_wrt_IMU, lidar_R_wrt_IMU);
    // Use the configured gyro noise on each axis during regular prediction.
    // Missing bursts carry their own additional process uncertainty.
    p_imu_->SetGyrCov(Vec3d::Constant(gyr_cov));
    p_imu_->SetAccCov(Vec3d(acc_cov, acc_cov, acc_cov));
    p_imu_->SetGyrBiasCov(Vec3d(b_gyr_cov, b_gyr_cov, b_gyr_cov));
    p_imu_->SetAccBiasCov(Vec3d(b_acc_cov, b_acc_cov, b_acc_cov));

    return true;
}

LaserMapping::LaserMapping(Options options) : options_(options) {
    preprocess_.reset(new PointCloudPreprocess());
    p_imu_.reset(new ImuProcess());
}

void LaserMapping::ProcessIMU(const lightning::IMUPtr &imu) {
    publish_count_++;

    double timestamp = imu->timestamp;

    UL lock(mtx_buffer_);
    if (timestamp < last_timestamp_imu_) {
        LOG(WARNING) << "imu loop back, clear buffer";
        imu_buffer_.clear();
    }

    if (p_imu_->IsIMUInited() && !flg_first_scan_) {
        /// 更新最新imu状态
        const double dt = timestamp - kf_imu_.GetX().timestamp_;
        if (dt > 0) {
            kf_imu_.Predict(dt, p_imu_->Q_, imu->angular_velocity, imu->linear_acceleration);
            kf_imu_.SetTime(timestamp);
        }

        // LOG(INFO) << "newest wrt lidar: " << timestamp - kf_.GetX().timestamp_;

        /// 更新ui
        if (ui_) {
            ui_->UpdateNavState(kf_imu_.GetX());
        }
    }

    last_timestamp_imu_ = timestamp;

    imu_buffer_.emplace_back(imu);
    // Keep a bounded synchronization history through long LiDAR outages.
    // Only stores received samples, never reserves a full queue in steady state.
    const bool full_rate = adaptive_input_ && !options_.is_in_slam_mode_ && skip_lidar_num_ == 0;
    // Keep the inertial history through the local search horizon
    // (20 s at 200 Hz). The far-history search uses no integrated path.
    const bool surveying = adaptive_input_ && options_.is_in_slam_mode_ && skip_lidar_num_ >= 2;
    const size_t history_limit = full_rate ? 8192u : (surveying ? 4096u : 2000u);
    if (imu_buffer_.size() > history_limit) {
        imu_buffer_.pop_front();
        LOG_EVERY_N(ERROR, 200) << "IMU synchronization queue overflow: check LiDAR input and timestamps";
    }
}

bool LaserMapping::Run(bool quiet_sync) {
    if (!SyncPackages()) {
        // Asynchronous inputs normally wait here for IMU coverage; this is not
        // a sensor failure. Actual timestamp/queue failures have their own warnings.
        if (!quiet_sync) LOG(INFO) << "Waiting for synchronized LiDAR/IMU input";
        return false;
    }

    return RunSynchronized(measures_);
}

bool LaserMapping::RunSynchronized(const MeasureGroup& input) {
    measures_ = input;
    lidar_end_time_ = measures_.lidar_end_time_;
    // Snapshot before ImuProcess sorts and deskews the shared cloud in place.
    if (input_callback_) input_callback_(measures_);

    /// IMU process, kf prediction, undistortion
    const bool imu_was_initialized = p_imu_->IsIMUInited();
    if (adaptive_input_ && !options_.is_in_slam_mode_ && skip_lidar_num_ == 0 &&
        !kf_.ConstantVelocity() && imu_was_initialized && outages_.Update(lidar_end_time_)) {
        // Continue to integrate angular velocity and to update 3D position
        // and velocity from LiDAR. Do not reset the map or replay old scans.
        kf_.SetConstantVelocity(true);
        kf_imu_.SetConstantVelocity(true);
        LOG(WARNING) << "Repeated lidar outage: gyro and velocity prediction at "
                     << std::setprecision(16) << lidar_end_time_;
    }
    // A decimator must not discard the first useful observation after
    // a long propagation. Keep the regular cadence on healthy input.
    const bool reacquire = adaptive_input_ && options_.is_in_slam_mode_ && skip_lidar_num_ >= 2 &&
        imu_was_initialized && !flg_first_scan_ && last_lidar_time_ > 0. &&
        measures_.lidar_begin_time_ - last_lidar_time_ > .45;
    const bool prediction_only = !reacquire && enable_skip_lidar_ && !flg_first_scan_ && imu_was_initialized && !ui_ &&
        adaptive_input_ && options_.is_in_slam_mode_ && skip_lidar_num_ >= 2 &&
        (skip_lidar_cnt_ + 1) % skip_lidar_num_ != 0 &&
        measures_.scan_ && !measures_.scan_->empty() &&
        (!measures_.imu_.empty() || std::getenv("LF_EXPERIMENT_GAP_COAST"));
    p_imu_->Process(measures_, kf_, scan_undistort_, prediction_only);
    if (RelockPending()) ObserveIslandIMU(p_imu_->Coasted());
    if (prediction_only && !p_imu_->Coasted()) {
        ++skip_lidar_cnt_;
        return false;
    }
    if (adaptive_input_ && !imu_was_initialized && p_imu_->IsIMUInited() && flg_first_scan_) {
        // Near-field, gravity-normalized data with uncertain inertial calibration.
        // Switch before the first map point; never replace an active local map.
        const double g = p_imu_->GetMeanAccNorm();
        size_t finite = 0, near = 0;
        for (const auto &pt : *measures_.scan_) {
            const double r2 = pt.getVector3fMap().squaredNorm();
            if (std::isfinite(r2) && r2 > 0.01) { ++finite; near += r2 < 36.; }
        }
        if (g > .75 && g < 1.25 && finite >= 100 && near > finite / 2) {
            near_field_ = true;
            kf_.SetConstantVelocity(true);
            kf_imu_.SetConstantVelocity(true);
            voxel_scan_.setLeafSize(.12f, .12f, .12f);
            filter_size_map_min_ = .12f;
            ivox_options_.resolution_ = .20f;
            ivox_ = std::make_shared<IVoxType>(ivox_options_);
            LOG(INFO) << "Near-field constant velocity: initial |a|=" << g << " close=" << near << "/" << finite;
        }
    }

    if (!scan_undistort_ || scan_undistort_->empty()) {
        if (imu_was_initialized) LOG(WARNING) << "No point, skip this scan!";
        else LOG(INFO) << "Initializing IMU; waiting for the first deskewed scan";
        return false;
    }

    /// the first scan
    if (flg_first_scan_) {
        lidar_gap_seconds_ = 0.;
        last_lidar_gap_ = lidar_recovery_until_ = sparse_returns_until_ = measures_.lidar_end_time_;
        coast_streak_ = 0;
        coast_rate_time_ = -1.;
        coast_yaw_rate_ = 0.;
        witness_ = {};
        relock_.reset();
        pending_view_origin_ = -1;
        tilt_evidence_ = {};
        export_health_ = {};
        motion_.clear();
        recovery_ = {};
        sustained_coast_ = false;
        LOG(INFO) << "first scan pts: " << scan_undistort_->size();

        state_point_ = kf_.GetX();
        scan_down_world_->resize(scan_undistort_->size());
        for (int i = 0; i < scan_undistort_->size(); i++) {
            PointBodyToWorld(scan_undistort_->points[i], scan_down_world_->points[i]);
        }
        ivox_->AddPoints(scan_down_world_->points);

        first_lidar_time_ = measures_.lidar_end_time_;
        state_point_.timestamp_ = lidar_end_time_;
        flg_first_scan_ = false;
        UpdateIMUPrediction();
        return true;
    }

    if (enable_skip_lidar_) {
        skip_lidar_cnt_++;
        skip_lidar_cnt_ = skip_lidar_cnt_ % skip_lidar_num_;

        if (skip_lidar_cnt_ != 0 && !reacquire && !p_imu_->Coasted()) {
            /// 更新UI中的内容
            if (ui_) {
                ui_->UpdateNavState(kf_.GetX());
                ui_->UpdateScan(scan_undistort_, kf_.GetX().GetPose());
            }

            return false;
        }
    }

    // LOG(INFO) << "LIO get cloud at beg: " << std::setprecision(14) << measures_.lidar_begin_time_
    //           << ", end: " << measures_.lidar_end_time_;

    if (last_lidar_time_ > 0 && (measures_.lidar_begin_time_ - last_lidar_time_) > 0.5) {
        LOG(ERROR) << "检测到雷达断流，时长：" << (measures_.lidar_begin_time_ - last_lidar_time_);
    }

    last_lidar_time_ = measures_.lidar_begin_time_;

    flg_EKF_inited_ = (measures_.lidar_begin_time_ - first_lidar_time_) >= fasterlio::INIT_TIME;

    const auto previous = state_point_;
    /// downsample
    if (probe_walls_ && !near_field_ && walls_.Update(sampling::ParallelWalls(*scan_undistort_))) {
        LOG(INFO) << "Wall tracking active=" << walls_.active << " scan=" << scan_count_
                  << " time=" << std::setprecision(16) << measures_.lidar_end_time_;
    }
    // Coverage belongs to the previous solved scan, before replacing its cloud.
    const double coverage = scan_down_body_ && !scan_down_body_->empty()
        ? std::clamp(double(effect_feat_num_) / scan_down_body_->size(), 0., 1.) : 0.;
    const double silence = lidar_end_time_ - previous.timestamp_;
    enum class InputHealth { Nominal, LidarGap, InertialGap, JointGap };
    const InputHealth health = p_imu_->Coasted()
        ? (silence >= .4 ? InputHealth::JointGap : InputHealth::InertialGap)
        : (silence >= .4 ? InputHealth::LidarGap : InputHealth::Nominal);
    const bool field = options_.is_in_slam_mode_ && adaptive_input_ && skip_lidar_num_ >= 2 &&
                       std::getenv("LF_EXPERIMENT_GAP_COAST");
    // Bridge one skipped scan only if both packets lack IMU and prediction
    // contributed no rotation. The previous rate is about the world vertical.
    double bridge_yaw = 0.;
    Vec3d bridge_tilt = Vec3d::Zero();
    if (field && health == InputHealth::InertialGap && measures_.imu_.empty() &&
        silence >= .14 && silence <= .25 && lidar_end_time_ >= sparse_returns_until_ &&
        lidar_end_time_ >= lidar_recovery_until_ && scan_undistort_->size() >= 600 &&
        !sustained_coast_ && coast_streak_ >= 2 && (kf_.GetX().rot_ * previous.rot_.inverse()).log().norm() < 1.e-5 &&
        coast_rate_time_ == previous.timestamp_ && coverage > .55 && std::abs(coast_yaw_rate_) >= .38) {
        bridge_yaw = std::clamp(silence * coast_yaw_rate_, -.22, .22);
    }
    // Estimate the missing yaw *increment* from the map, with acquisition
    // times. A rigid end-pose search alone leaves the scan bent on turns.
    // Use only rays inside the integration interval, hold out alternate
    // rays and require a margin over the actual IMU prediction on both.
    const bool recent_loss = lidar_end_time_ < sparse_returns_until_ || lidar_end_time_ < lidar_recovery_until_;
    const bool blind_return = recent_loss && silence >= .15 && measures_.imu_.empty() &&
        (kf_.GetX().rot_ * previous.rot_.inverse()).log().norm() < 1.e-5;
    const bool partial_turn = field && health == InputHealth::InertialGap &&
        silence >= .14 && silence <= .25 && measures_.imu_.size() >= 5 &&
        measures_.imu_.size() < 130. * silence &&
        std::abs((kf_.GetX().rot_ * previous.rot_.inverse()).log().z()) > .10;
    if (field && health == InputHealth::InertialGap && silence >= .06 && silence <= .25 &&
        ((coast_streak_ >= 1 && !recent_loss) || blind_return || partial_turn) &&
        scan_undistort_->size() >= 600 && (measures_.imu_.size() < 5 || partial_turn) && bridge_yaw == 0.) {
        const auto seed = kf_.GetX();
        const Mat3f R = (seed.rot_ * seed.offset_R_lidar_).matrix().cast<float>();
        const Vec3f t = (seed.rot_ * seed.offset_t_lidar_).cast<float>();
        const Vec3f origin = seed.pos_.cast<float>();
        struct Ray { Vec3f x; float u; };
        const auto find_turn = [&](bool diverse) {
            std::vector<Ray> rays;
            // Decimate in space and time so repeated returns from the closest
            // surfaces cannot overwhelm azimuth evidence from more distant ones.
            const size_t stride = diverse ? 1 : (scan_undistort_->size() + 767) / 768;
            std::array<unsigned char, 4096> occupied{};
            for (size_t i = 0; i < scan_undistort_->size(); i += stride) {
                const auto& p = (*scan_undistort_)[i];
                const double u = (measures_.lidar_begin_time_ - previous.timestamp_ + .001 * p.timestamp) / silence;
                const Vec3f x = R * p.getVector3fMap() + t;
                if (!(u > .18 && u <= 1.01 && x.z() > -.45f && x.head<2>().squaredNorm() >= 9.f)) continue;
                if (diverse) {
                    if (!x.allFinite() || x.squaredNorm()>1600.f) continue;
                    const auto hash=[](float v) { return static_cast<unsigned>(static_cast<int>(std::floor(2.f*v))); };
                    unsigned slot=(hash(x.x())*73856093u ^ hash(x.y())*19349663u ^ hash(x.z())*83492791u) % 512;
                    slot+=512u*std::min(7u,static_cast<unsigned>(u*8));
                    if (occupied[slot]) continue;
                    occupied[slot]=1;
                }
                rays.push_back({x, float(std::min(u, 1.))});
            }
            if (rays.size() >= 100) {
                auto score = [&](float angle, size_t split) {
                    double sum = 0.;
                    for (size_t k = split; k < rays.size(); k += 2) {
                        const auto& ray = rays[k];
                        PointType pt{};
                        pt.getVector3fMap() = Eigen::AngleAxisf(angle * ray.u, Vec3f::UnitZ()) * ray.x + origin;
                        const float d = ivox_->CappedSquaredDistance(pt, .25f);
                        sum += std::max(0.f, 1.f - d / .25f);
                    }
                    return sum;
                };
                const double base = score(0., 0);
                double best = base, yaw = 0.;
                const int radius = silence > .14 ? 8 : 5;
                for (int j = -radius; j <= radius; ++j) {
                    if (!j) continue;
                    const double val = score(.03 * j, 0);
                    if (val > best) { best = val; yaw = .03 * j; }
                }
                const double margin = diverse ? std::max(12., .25*base) : 3.;
                if (best >= 10. && best > base + margin) {
                    const double center = yaw;
                    for (double a : {center - .015, center + .015}) {
                        const double val = score(a, 0);
                        if (val > best) { best = val; yaw = a; }
                    }
                    if (diverse && std::abs(yaw)<.09) return;
                    // Large increments can sit at a search boundary when motion
                    // distortion dominates. Bound angular acceleration, then verify
                    // the bounded prediction on both disjoint ray sets.
                    if (diverse && yaw * coast_yaw_rate_ > 0.) {
                        const double limit = silence * (std::abs(coast_yaw_rate_) + 6. * silence);
                        if (std::abs(yaw) > limit) {
                            yaw = std::copysign(limit, yaw);
                            best = score(yaw, 0);
                            if (best < 10. || best <= base + margin) return;
                        }
                    }
                    const double held = score(0., 1);
                    if (score(yaw, 1) > held + (diverse ? std::max(9., .18*held) : 2.)) {
                        bridge_yaw = yaw;
                        LOG(INFO) << "Time-resolved turn " << yaw << " support " << base << " -> " << best;
                    }
                }
            }
        };
        find_turn(blind_return || partial_turn);
        // Recheck only during fast rotation when the sparse search missed a turn.
        if (bridge_yaw == 0. && coast_streak_ >= 4 && measures_.imu_.empty() && silence < .14 &&
            coast_rate_time_ == previous.timestamp_ && std::abs(coast_yaw_rate_) > .35)
            find_turn(true);
        // At the onset of another IMU dropout a sparse scan can flip
        // the yaw rate in a single frame. Re-test that direction with
        // spatially balanced, time-resolved returns before propagation.
        // Once sustained coasting owns the prediction, leave it alone.
        if (!sustained_coast_ && measures_.imu_.empty() && coast_rate_time_ == previous.timestamp_ &&
            p_imu_->TotalCoastSeconds() > 2. && lidar_gap_seconds_ < .45) {
            const double rate = bridge_yaw / silence;
            if (std::abs(rate) > .88 && rate * coast_yaw_rate_ < 0. &&
                std::abs(rate - coast_yaw_rate_) > 1.25) {
                bridge_yaw = 0.;
                find_turn(true);
            }
        }
    }
    // A turn model about vertical alone cannot explain transient body tilt.
    // Score relative to the chosen yaw and use independent points for acceptance.
    if (field && health == InputHealth::InertialGap && silence >= .06 && silence <= .25 &&
        coast_streak_ >= 1 && lidar_end_time_ >= sparse_returns_until_ &&
        lidar_end_time_ >= lidar_recovery_until_ && measures_.imu_.empty() &&
        scan_undistort_->size() >= 600) {
        const auto seed = kf_.GetX();
        const Mat3f R = (seed.rot_ * seed.offset_R_lidar_).matrix().cast<float>();
        const Vec3f t = (seed.rot_ * seed.offset_t_lidar_).cast<float>();
        const Vec3f origin = seed.pos_.cast<float>();
        struct Sample { Vec3f point; float u; };
        std::vector<Sample> samples;
        const size_t stride = (scan_undistort_->size() + 639) / 640;
        for (size_t i = 0; i < scan_undistort_->size(); i += stride) {
            const auto& p = (*scan_undistort_)[i];
            const double u = (measures_.lidar_begin_time_ - previous.timestamp_ + .001 * p.timestamp) / silence;
            const Vec3f x = R * p.getVector3fMap() + t;
            if (u > .3 && u <= 1.01 && x.squaredNorm() > 9.f && x.squaredNorm() < 400.f)
                samples.push_back({Eigen::AngleAxisf(float(bridge_yaw * u), Vec3f::UnitZ()) * x, float(u)});
        }
        if (samples.size() >= 160) {
            auto support = [&](const Vec3d &tilt, size_t split) {
                double sum = 0.;
                for (size_t i = split; i < samples.size(); i += 2) {
                    const auto &s = samples[i];
                    PointType pt{};
                    pt.getVector3fMap() = Sophus::SO3d::exp(tilt * s.u).matrix().cast<float>() * s.point + origin;
                    sum += std::max(0.f, 1.f - ivox_->CappedSquaredDistance(pt, .09f) / .09f);
                }
                return sum;
            };
            const double base = support(Vec3d::Zero(), 0);
            double best = base;
            Vec3d proposal = Vec3d::Zero();
            for (int i = -2; i <= 2; ++i) {
                for (int j = -2; j <= 2; ++j) {
                    if (i*i + j*j > 5 || (!i && !j)) continue;
                    const Vec3d step(.0175 * i, .0175 * j, 0.);
                    const double score = support(step, 0);
                    if (score > best) { best = score; proposal = step; }
                }
            }
            if (best >= 16 && best > base + 4 && support(proposal, 1) > support(Vec3d::Zero(), 1) + 3) {
                bridge_tilt = proposal;
                LOG(INFO) << "Time-resolved tilt " << proposal.transpose() << " support " << base << " -> " << best;
            }
        }
    }
    const bool tilted = bridge_tilt.squaredNorm() > 0.;
    if (bridge_yaw != 0. || tilted) {
        const auto seed = kf_.GetX();
        const Mat3f R = (seed.rot_ * seed.offset_R_lidar_).matrix().cast<float>();
        const Vec3f t = (seed.rot_ * seed.offset_t_lidar_).cast<float>();
        for (auto& p : *scan_undistort_) {
            const double dt = std::clamp((measures_.lidar_begin_time_ - lidar_end_time_) + .001 * p.timestamp, -silence, 0.);
            const Vec3f x = R * p.getVector3fMap() + t;
            Vec3f v = Eigen::AngleAxisf(float(bridge_yaw * dt / silence), Vec3f::UnitZ()) * x;
            if (tilted) {
                const auto yaw_end = Sophus::SO3d::exp(Vec3d(0., 0., bridge_yaw));
                v = (yaw_end.inverse() * Sophus::SO3d::exp(bridge_tilt * (dt / silence)) *
                     Sophus::SO3d::exp(Vec3d(0., 0., bridge_yaw * (1. + dt / silence)))).matrix().cast<float>() * x;
            }
            p.getVector3fMap() = R.transpose() * (v - t);
        }
    }
    const float leaf = voxel_scan_.getLeafSize()[0];
    // Spend extra matching rays only on the first return after a short outage.
    float resolution = walls_.active ? std::min(.30f, leaf) : leaf;
    if (field && health == InputHealth::LidarGap && silence > .45 && silence < 1.5 &&
        lidar_end_time_ >= lidar_recovery_until_ && coverage > .15 && coverage < .85 && scan_undistort_->size() >= 600) {
        resolution *= float(1. - .20 * (1. - coverage / .85));
        LOG(INFO) << "Return coverage " << coverage << " leaf " << resolution;
    }
    scan_down_body_ = VoxelGrid(scan_undistort_, resolution);

    int cur_pts = scan_down_body_->size();
    if (cur_pts < 5) {
        LOG(WARNING) << "Too few points, skip this scan!" << scan_undistort_->size() << ", " << scan_down_body_->size();
        return false;
    }

    if (cur_pts < (scan_undistort_->size() * 0.1)) {
        // A direct 0.5 -> 0.1 m jump in a small room can multiply the work
        // of every IEKF iteration. Try an intermediate cloud only in healthy
        // online tracking. Retain the fine fallback for weak support or loss.
        if (adaptive_input_ && options_.is_in_slam_mode_ && skip_lidar_num_ >= 2 && leaf >= .25f) {
            // Require enough distinct cells before replacing the fine fallback.
            scan_down_body_ = VoxelGrid(scan_undistort_, .24f);
            if (scan_down_body_->size() < 768)
                scan_down_body_ = VoxelGrid(scan_undistort_, .10f);
        } else if (adaptive_input_ && tracking_valid_ && !options_.is_in_slam_mode_ && !near_field_ && leaf >= .49f) {
            scan_down_body_ = VoxelGrid(scan_undistort_, .20f);
            if (scan_down_body_->size() < std::max<size_t>(512, scan_undistort_->size() / 10))
                scan_down_body_ = VoxelGrid(scan_undistort_, .10f);
        } else {
            scan_down_body_ = VoxelGrid(scan_undistort_, .10f);
        }
        cur_pts = scan_down_body_->size();
    }

    const bool timed_turn = bridge_yaw != 0. || tilted;
    if (timed_turn) {
        auto seed = kf_.GetX();
        seed.rot_ = Sophus::SO3d::exp(Vec3d(0., 0., bridge_yaw)) * seed.rot_;
        if (tilted) seed.rot_ = Sophus::SO3d::exp(bridge_tilt) * seed.rot_;
        kf_.ChangeX(seed);
        LOG(INFO) << "Turn bridge " << bridge_yaw << " prior " << coast_yaw_rate_;
    }
    const double span = silence;
    // With IMU still present, a long lidar gap can amplify a small tilt
    // error quadratically. Regularize the translation seed only on recent
    // steady motion. Retain the IMU attitude and let registration refine it.
    // A multi-second interruption makes subsequent short gaps riskier.
    // Keep the earlier trigger until a minute passes without another large gap.
    if (span >= 1.5 || (span >= .6 && previous.timestamp_ < lidar_recovery_until_)) {
        lidar_recovery_until_ = lidar_end_time_ + 60.;
    }
    if (span >= .4) sparse_returns_until_ = lidar_end_time_ + 3.;
    const double trigger = lidar_end_time_ < lidar_recovery_until_ ? .6 : .8;
    if (!p_imu_->Coasted() && span > trigger && span <= 5. && options_.is_in_slam_mode_ &&
        adaptive_input_ && skip_lidar_num_ >= 2 && cur_pts >= 300) {
        for (auto it = motion_.rbegin(); it != motion_.rend(); ++it) {
            const auto &ref = *it;
            const double baseline = previous.timestamp_ - ref.timestamp_;
            if (baseline < .8) continue;
            if (baseline > 4.) break;
            const Vec3d v = (previous.pos_ - ref.pos_) / baseline;
            auto seed = kf_.GetX();
            const Vec3d delta = previous.pos_ + span * v - seed.pos_;
            if (!delta.allFinite() || v.norm() > 3. || v.norm() < .25 ||
                (ref.rot_.inverse() * previous.rot_).log().norm() > .45 ||
                (previous.rot_.inverse() * seed.rot_).log().norm() > .65 ||
                delta.norm() > 3. * span) break;
            seed.pos_ += .8 * delta;
            seed.vel_ += .85 * (v - seed.vel_);
            kf_.ChangeX(seed);
            LOG(INFO) << "Inertial gap prior span " << span << " correction " << .8 * delta.norm();
            break;
        }
    }
    const bool bridged = field && !near_field_ && all_keyframes_.size() >= 4 && ProbeRelock(previous, span, coverage);
    // Integrate body-frame travel through a long LiDAR-only turn. An
    // accelerometer tilt error otherwise integrates twice over the outage.
    // Require uninterrupted angular-rate coverage and consistent measured
    // pre-gap velocity. Keep inertial attitude, biases and covariance intact.
    if (span > 5. && span < 8. && !bridged && options_.is_in_slam_mode_ && adaptive_input_ && skip_lidar_num_ >= 2 &&
        cur_pts >= 300) {
        for (auto it = motion_.rbegin(); it != motion_.rend(); ++it) {
            const double baseline = previous.timestamp_ - it->timestamp_;
            if (baseline < .8) continue;
            if (baseline > 2.) break;
            const Vec3d v = (previous.pos_ - it->pos_) / baseline;
            if (!v.allFinite() || v.norm() > 3. || (v-previous.vel_).norm() > 1.2) break;
            auto rot = previous.rot_;
            const Vec3d body = rot.inverse() * (.65*v + .35*previous.vel_);
            Vec3d travel = Vec3d::Zero();
            double stamp = previous.timestamp_;
            for (const auto &imu : measures_.imu_) {
                const double dt = std::min(lidar_end_time_, imu->timestamp)-stamp;
                if (dt <= 0.) continue;
                if (dt > .08 || !imu->angular_velocity.allFinite()) break;
                rot *= Sophus::SO3d::exp((imu->angular_velocity-previous.bg_)*dt);
                travel += (rot*body)*dt;
                stamp += dt;
            }
            if (lidar_end_time_-stamp > .08 || !travel.allFinite()) break;
            auto prior = kf_.GetX();
            if ((rot.inverse()*prior.rot_).log().norm() > .15) break;
            prior.pos_ = previous.pos_ + travel + (rot*body)*(lidar_end_time_-stamp);
            prior.vel_ = rot*body;
            kf_.ChangeX(prior);
            LOG(INFO) << "Inertial body travel " << span << " " << travel.transpose();
            break;
        }
    }
    // At normal scan cadence with missing IMU, regularize only the
    // velocity carried into the next scan. Never constrain the height
    // itself. Ignore large innovations and rapid changes of heading.
    const bool regular_coast = health == InputHealth::InertialGap && span >= .06 && span < .14;
    coast_streak_ = regular_coast ? std::min(32, coast_streak_ + 1) : 0;
    if (coast_streak_ >= 3 && options_.is_in_slam_mode_ &&
        adaptive_input_ && skip_lidar_num_ >= 2 && cur_pts >= 300) {
        for (auto it = motion_.rbegin(); it != motion_.rend(); ++it) {
            const auto &ref = *it;
            const double dt = previous.timestamp_ - ref.timestamp_;
            if (dt < .35) continue;
            const double turn = (ref.rot_.inverse() * previous.rot_).log().norm();
            if (dt > 1.6 || turn > .3) break;
            auto seed = kf_.GetX();
            const Vec3d dv = (previous.pos_ - ref.pos_) / dt - seed.vel_;
            if (!dv.allFinite() || dv.norm() > 1.) break;
            // Trust lidar velocity only with sustained support and small innovations.
            const double trust = std::clamp((coverage - .35) * 2., 0., 1.) *
                                 std::clamp((coast_streak_ - 8) / 8., 0., 1.) *
                                 std::max(0., 1. - dv.squaredNorm() * 4.);
            // The chord averages changes of heading. During prolonged
            // IMU loss reduce its extra weight in proportion to the turn.
            const double confidence = sustained_coast_ ? std::max(0., 1. - turn / .3) : 1.;
            seed.vel_ += (.35 + .06 * trust * confidence) * dv;
            kf_.ChangeX(seed);
            break;
        }
    }
    // During joint outages blend a bounded horizontal secant into the prediction.
    bool severe_joint_gap = false;
    if (!RelockPending() && health == InputHealth::JointGap && span > .45 && span <= 5. && options_.is_in_slam_mode_ &&
        adaptive_input_ && skip_lidar_num_ >= 2) {
        for (auto it = motion_.rbegin(); it != motion_.rend(); ++it) {
            const auto &ref = *it;
            const double baseline = previous.timestamp_ - ref.timestamp_;
            if (baseline < .8) continue;
            // Consecutive long gaps can push the last usable chord past
            // three seconds. Allow a longer baseline on stable motion.
            if (baseline > (field && span >= 1. ? 4.5 : 3.)) break;
            const Vec3d turn = (ref.rot_.inverse() * previous.rot_).log();
            const Vec3d v = (previous.pos_ - ref.pos_) / baseline;
            if (turn.norm() > (baseline > 3. ? .3 : .45) || v.norm() > 3. || v.norm() < .35) break;
            auto seed = kf_.GetX();
            Vec3d delta = previous.pos_ + span * v - seed.pos_;
            delta.z() = 0.;
            if (!delta.allFinite() || delta.norm() > 3. * span) break;
            // A large velocity discrepancy after a joint outage makes the
            // integrated seed unreliable. Prefer the recent lidar chord
            // only with strong pre-gap support and a stable heading.
            severe_joint_gap = field && span >= 1. && coverage > .65 &&
                               turn.norm() < .25 && delta.norm() > span * .75;
            const double gain = severe_joint_gap ? std::min(.9, 2. / delta.norm())
                                                 : std::min(.5, 1. / std::max(.01, delta.norm()));
            if (severe_joint_gap) {
                LOG(INFO) << "Joint recovery span " << span << " delta " << delta.transpose()
                          << " velocity " << v.transpose() << " gain " << gain;
            }
            seed.pos_ += gain * delta;
            seed.vel_.head<2>() += gain * (v - seed.vel_).head<2>();
            kf_.ChangeX(seed);
            LOG(INFO) << "Coast prior span " << span << " correction " << gain * delta.norm();
            break;
        }
    }
    // A translation-only prediction may enter the wrong yaw basin after
    // simultaneous outages. Test heading against occupied cells BEFORE
    // inserting this scan. Use disjoint rays for proposal and validation.
    // Only extend yaw search to ordinary scan intervals if lidar
    // has been continuous and the inertial outage is sustained.
    // Hysteresis prevents intermittent IMU returns from toggling
    // the heading search. Clear on fresh IMU coverage or stale history.
    bool inertial_outage = false;
    // One missed lidar packet may interrupt an established IMU outage.
    // Recheck its history without carrying velocity across the longer interval.
    const bool bridge = sustained_coast_ && health == InputHealth::InertialGap &&
                        span >= .14 && span <= .25;
    if ((coast_streak_ >= 2 || bridge) && lidar_end_time_ >= sparse_returns_until_ &&
        options_.is_in_slam_mode_ && adaptive_input_ && skip_lidar_num_ >= 2) {
        for (auto it = motion_.rbegin(); it != motion_.rend(); ++it) {
            const double dt = lidar_end_time_ - it->timestamp_;
            if (dt < 15.) continue;
            const double coast = p_imu_->TotalCoastSeconds() - it->coast;
            const double threshold = sustained_coast_ ? .10 : .60;
            inertial_outage = dt <= 20. && coast > threshold * dt;
            break;
        }
        sustained_coast_ = inertial_outage;
    }
    // Even rays propose the correction, odd rays must confirm it.
    // Use the existing map, before inserting any points of this scan.
    // A few surviving IMUs during a missed sweep can still give a
    // plausible but seriously underestimated turn rate. Verify the heading
    // against the pre-update voxel map, even before a sustained outage.
    // A short blind arc may have too few IMU readings even to trigger a
    // turn-rate test. Search both ways and require support on held-out rays.
    const bool blind_arc = field && health == InputHealth::InertialGap &&
        span >= .25 && span < .40 && measures_.imu_.size() < 100. * span;
    const bool sparse_turn = blind_arc || (field && health == InputHealth::InertialGap &&
        span >= .28 && span <= .65 && measures_.imu_.size() < 80. * span &&
        std::abs((kf_.GetX().rot_ * previous.rot_.inverse()).log().z()) > .10);
    bool interior_heading = false;
    double boundary_yaw = 0.;
    if (!RelockPending() && (!timed_turn || sparse_turn) &&
        (sparse_turn || inertial_outage || (health == InputHealth::JointGap && span <= 5.)) &&
        options_.is_in_slam_mode_ && adaptive_input_ && skip_lidar_num_ >= 2 && cur_pts >= 300) {
        auto seed = kf_.GetX();
        const Mat3f R = (seed.rot_ * seed.offset_R_lidar_).matrix().cast<float>();
        const Vec3f t = (seed.rot_ * seed.offset_t_lidar_).cast<float>();
        const Vec3f origin = seed.pos_.cast<float>();
        std::vector<Vec3f> rays;
        rays.reserve(512);
        for (int i = 0; i < cur_pts; i += (cur_pts + 511) / 512) {
            Vec3f x = R * scan_down_body_->points[i].getVector3fMap() + t;
            if (x.z() > -.4f && x.head<2>().squaredNorm() >= 9.f) rays.push_back(x);
        }
        if (rays.size() >= 80) {
            auto score = [&](double a, size_t split) {
                const Mat3f rot = Eigen::AngleAxisf(a, Vec3f::UnitZ()).matrix();
                return SupportScore(rays, origin, rot, split, .36f, QuarantinedLayer());
            };
            const double base = score(0., 0);
            double best = base, yaw = 0.;
            // Short inertial gaps still have recent lidar support. Limit the
            // heading hypothesis to a plausible single-scan turn.
            constexpr int local_radius = 8;
            int radius = sparse_turn ? (blind_arc ? 15 : local_radius) : (inertial_outage ? 4 : 10);
            double local_best = base, local_yaw = 0.;
            for (int j = -radius; j <= radius; ++j) {
                if (!j) continue;
                const double val = score(j * .035, 0);
                if (val > best) { best = val; yaw = j * .035; }
                if (blind_arc && std::abs(j) <= local_radius && val > local_best) {
                    local_best = val;
                    local_yaw = j * .035;
                }
            }
            // A clipped maximum has no support on its far side. An alias
            // can win on both ray subsets. Retry inside the original range
            // with the stricter gain test, without refitting on held-out rays.
            const bool clipped = blind_arc && std::abs(yaw) >= radius * .035;
            if (clipped) {
                LOG(INFO) << "Clipped heading " << yaw << " local " << local_yaw
                          << " scan_end=" << std::setprecision(16) << lidar_end_time_;
                radius = local_radius;
                best = local_best;
                yaw = local_yaw;
            }
            // Refine inertial and joint outage proposals without touching the validation rays.
            // A short return inside an outage cluster can still carry a
            // large heading error. Use the existing recovery hysteresis.
            const bool refine = sparse_turn || inertial_outage || (field && health == InputHealth::JointGap &&
                                (span >= 1. || lidar_end_time_ < lidar_recovery_until_));
            if (refine && yaw != 0. && best > base + 3 && best >= 8) {
                const double center = yaw;
                for (double angle : {center - .0175, center + .0175}) {
                    if (std::abs(angle) > radius * .035) continue;
                    const double val = score(angle, 0);
                    if (val > best) { best = val; yaw = angle; }
                }
            }
            const bool relaxed = blind_arc && !clipped;
            if ((!blind_arc || std::abs(yaw) < radius * .035) &&
                best > base + 3 && best >= 8 && score(yaw, 1) > score(0., 1) + 2 &&
                (!sparse_turn || (inertial_outage && !clipped) || (std::abs(yaw) >= .07 &&
                 best > base + (relaxed ? 3 : 7) && score(yaw, 1) > score(0., 1) + (relaxed ? 3 : 6)))) {
                if (sparse_turn) LOG(INFO) << "Sparse turn " << yaw;
                seed.rot_ = Sophus::SO3d::exp(Vec3d(0.,0.,yaw)) * seed.rot_;
                kf_.ChangeX(seed);
                interior_heading = std::abs(yaw) < radius * .035;
                if (!interior_heading) boundary_yaw = yaw;
                LOG(INFO) << "Recovered heading " << yaw << " score " << base << " -> " << best;
            }
        }
    }
    // Coasting through a stop and a turn can invalidate both position
    // and heading. Search the traveled chord, then confirm on disjoint rays.
    const bool long_joint_gap =
        field && !RelockPending() && health == InputHealth::JointGap && span >= 1. && span <= 5.;
    const bool short_outage = field && span >= .35 && span < 1. &&
        (span >= .45 || std::abs((kf_.GetX().rot_ * previous.rot_.inverse()).log().z()) > .1) &&
        (health == InputHealth::JointGap || health == InputHealth::InertialGap);
    bool dual = false;
    bool grade_changed = false;
    bool chord_reseeded = false;
    bool braking = false;
    NavState alternate;
    double yaw_hint = 0.;
    if ((long_joint_gap || short_outage) && measures_.imu_.size() >= 6) {
        const Vec3d up = previous.rot_.inverse() * (-previous.grav_.vec_.normalized());
        double signed_sum = 0., abs_sum = 0.;
        for (const auto &imu : measures_.imu_) {
            const double w = up.dot(imu->angular_velocity - previous.bg_);
            signed_sum += w;
            abs_sum += std::abs(w);
        }
        // Only use a directional prior if opposing rates are a small minority
        // by magnitude. Validation still requires two disjoint sets of rays.
        if (std::isfinite(signed_sum) && std::abs(signed_sum) > .7 * abs_sum) {
            yaw_hint = span * signed_sum / measures_.imu_.size();
        }
    }
    // A maximum at the local search boundary has no opposing flank. When
    // even the *direction* contradicts the coherent surviving rates, undo
    // that unverified update before it can bias the wider search or the KF.
    // The rates can be sparse in time. Use them to request a second search,
    // never as a direct yaw measurement.
    const bool boundary_conflict = short_outage && measures_.imu_.size() >= 12 &&
        std::abs(yaw_hint) > .18 && boundary_yaw * yaw_hint < 0. &&
        (kf_.GetX().rot_ * previous.rot_.inverse()).log().z() * yaw_hint < 0.;
    if (boundary_conflict) {
        auto restored = kf_.GetX();
        restored.rot_ = Sophus::SO3d::exp(Vec3d(0., 0., -boundary_yaw)) * restored.rot_;
        kf_.ChangeX(restored);
        LOG(INFO) << "GapHeadingConflict " << std::setprecision(16) << lidar_end_time_
                  << " " << boundary_yaw << " " << yaw_hint << " " << measures_.imu_.size();
    }
    if ((long_joint_gap || short_outage) && cur_pts >= 600) {
        auto seed = kf_.GetX();
        const Vec3d chord = seed.pos_ - previous.pos_;
        const Mat3f R = (previous.rot_ * seed.offset_R_lidar_).matrix().cast<float>();
        const Vec3f t = (previous.rot_ * seed.offset_t_lidar_).cast<float>();
        std::vector<Vec3f> rays;
        rays.reserve(1024);
        for (int i = 0; i < cur_pts; i += (cur_pts + 1023) / 1024) {
            Vec3f x = R * scan_down_body_->points[i].getVector3fMap() + t;
            if (x.z() > -.4f && x.head<2>().squaredNorm() >= 9.f &&
                x.head<2>().squaredNorm() < 900.f) rays.push_back(x);
        }
        // Few high returns may still constrain a stop on a grade. Use these
        // for proposals only. Require a second test against pre-gap scans.
        const bool can_verify = long_joint_gap && !near_field_ && !witness_.Active() &&
                                all_keyframes_.size() >= 4;
        const bool sparse = rays.size() < 160;
        if ((!sparse || (can_verify && rays.size() >= 80)) && chord.norm() <= 4. * span) {
            struct Candidate {
                Vec3d pos, angle;
                double score;
            };
            auto rotation = [](const Vec3d &a) {
                return Sophus::SO3d::exp(Vec3d(a.x(), a.y(), 0.)) * Sophus::SO3d::exp(Vec3d(0., 0., a.z()));
            };
            auto* overlay = QuarantinedLayer();
            IVoxType::ScoreCache cache(overlay ? *overlay : *ivox_, overlay ? ivox_.get() : nullptr);
            auto test = [&](const Candidate &c, size_t split, float r) {
                const Mat3f rot = rotation(c.angle).matrix().cast<float>();
                const Vec3f origin = c.pos.cast<float>();
                double sum = 0.;
                for (size_t k = split; k < rays.size(); k += 2) {
                    const Vec3f query = rot * rays[k] + origin;
                    float d = cache.Distance(query, r);
                    sum += std::max(0.f, 1.f - d / r);
                }
                return sum;
            };
            const Mat3f prior = (seed.rot_ * previous.rot_.inverse()).matrix().cast<float>();
            const double base = SupportScore(rays, seed.pos_.cast<float>(), prior, 0, .0625f, QuarantinedLayer());
            Candidate best{seed.pos_, Vec3d::Zero(), base};
            // Keep a separate optimum per start. A coarse yaw match alone
            // can favour a parallel wall several metres away.
            auto explore = [&](const Vec3d &origin, double v = 0., int band = 0) {
                Candidate cur{origin, Vec3d::Zero(), 0.};
                auto consider = [&](Candidate trial, float r) {
                    if (trial.angle.head<2>().norm() > .15 || std::abs(trial.angle.z()) > 1.65) return;
                    if (short_outage && std::abs(yaw_hint) > .18 && trial.angle.z() * yaw_hint <
                        (std::abs(yaw_hint) > .35 ? .55 * yaw_hint*yaw_hint : -.03)) return;
                    trial.score = test(trial, 0, r);
                    if (trial.score > cur.score) cur = trial;
                };
                if (v <= 0.) {
                    for (int j = -32; j <= 32; ++j) consider({cur.pos, Vec3d(0., 0., j * .05), 0.}, .25f);
                } else {
                    for (int j = -5; j <= 5; ++j) {
                        const double a = (10 * band + j) * .04;
                        const Vec3d curve = Sophus::SO3d::exp(Vec3d(0., 0., .7 * a)) *
                                            (previous.rot_ * Vec3d::UnitX());
                        consider({origin + (v * span) * curve, Vec3d(0., 0., a), 0.}, .25f);
                    }
                }
                // Alternate orientation and translation at shrinking radii.
                for (double step : {.20, .10, .05, .025}) {
                    const float r = step >= .10 ? .16f : .0625f;
                    cur.score = test(cur, 0, r);
                    for (int cycle = 0; cycle < 2; ++cycle) {
                        auto pivot = cur;
                        const double before = cur.score;
                        for (int x = -1; x <= 1; ++x)
                            for (int y = -1; y <= 1; ++y)
                                for (int z = -1; z <= 1; ++z)
                                    if (x || y || z) consider({pivot.pos, pivot.angle + Vec3d(x,y,z) * (.15 * step), 0.}, r);
                        pivot = cur;
                        for (int x = -1; x <= 1; ++x)
                            for (int y = -1; y <= 1; ++y)
                                for (int z = -1; z <= 1; ++z)
                                    if (x || y || z) consider({pivot.pos + Vec3d(x,y,z) * step, pivot.angle, 0.}, r);
                        if (cur.score == before) break;
                    }
                }
                if (cur.score > best.score) best = cur;
            };
            // A strong seed cannot pass the short-gap override below.
            if (!short_outage || base < .16 * rays.size()) {
                for (int i = 0; i <= 6; ++i) explore(previous.pos_ + chord * (double(i) / 6.));
            }
            // A blind bend can couple transverse translation and tilt. With
            // weak support, test offsets outside the propagated chord before
            // trusting the tilt inferred from the remaining IMU samples.
            bool cross_check = false;
            const Vec3d spin = (seed.rot_ * previous.rot_.inverse()).log();
            if (long_joint_gap && span > 1.5 && base < .125 * rays.size() &&
                spin.head<2>().norm() > .05 && std::abs(spin.z()) < .7) {
                const auto initial = best;
                for (double heading : {spin.z(), yaw_hint}) {
                    Candidate pivot{seed.pos_, Vec3d(0., 0., heading), 0.};
                    for (int x=-3; x<=3; ++x)
                        for (int y=-3; y<=3; ++y)
                            for (int z=-1; z<=1; ++z) {
                                Candidate p{seed.pos_+.4*Vec3d(x,y,z), Vec3d(0.,0.,heading), 0.};
                                p.score=test(p,0,.16f);
                                if (p.score>pivot.score) pivot=p;
                            }
                    explore(pivot.pos);
                }
                const double check0 = test(initial,1,.0625f), check1 = test(best,1,.0625f);
                cross_check = std::min(best.score-initial.score, check1-check0) > .02*rays.size() &&
                    // A transverse rescue needs independent overlap and must
                    // not explain missing horizontal travel by a height jump.
                    std::min(best.score,check1) > .20*rays.size() &&
                    std::abs(best.pos.z()-seed.pos_.z()) < (best.pos-seed.pos_).head<2>().norm() &&
                    std::abs(best.angle.z()-spin.z()) < .18 && (best.pos-previous.pos_).norm() < 2.8*span;
                if (!cross_check) best=initial;
                LOG(INFO) << "Recovery cross " << cross_check << " " << best.angle.transpose()
                          << " " << (best.pos-seed.pos_).transpose() << " " << check1/rays.size();
            }
            const auto original = best;
            const bool turn = std::abs(best.angle.z()) > .25;
            const bool weak_seed = base < .14 * rays.size() && best.score > base + 10.;
            const bool gyro_turn = short_outage && (std::abs(yaw_hint) > .35 || boundary_conflict) &&
                                   base < .16 * rays.size();
            const bool uncertain = gyro_turn || (turn && weak_seed && !(severe_joint_gap && interior_heading));
            if (uncertain) {
                // A stopped or backwards seed cannot explain a bend at walking speed.
                // Sample arcs around the last heading, with two independently scored ray sets.
                const Vec3d up = -previous.grav_.vec_.normalized();
                Vec3d forward = previous.rot_ * Vec3d::UnitX();
                forward -= up * up.dot(forward);
                if (forward.squaredNorm() > .5) {
                    forward.normalize();
                    const Vec3d arc = Sophus::SO3d::exp((.5 * (gyro_turn ? yaw_hint : original.angle.z())) * up) * forward;
                    for (double speed : {1., 1.6, 2.2}) {
                        explore(previous.pos_ + speed * span * arc);
                        explore(previous.pos_ + speed * span * forward);
                    }
                    const double balance = std::min(best.score-original.score,
                        test(best,1,.0625f)-test(original,1,.0625f));
                    if (balance < 5. || (best.pos - previous.pos_).norm() > 3. * span) best = original;
                }
            }
            const double held = SupportScore(rays, seed.pos_.cast<float>(), prior, 1, .0625f, QuarantinedLayer());
            // A joint outage can hide a turn. Retain the straight-line candidate
            // while matching several speeds and headings. Check the winning
            // arc on separate rays before it can enter the live map.
            const auto linear = best;
            const double v0 = previous.vel_.dot(previous.rot_ * Vec3d::UnitX());
            // When the last velocity is near zero the chord never reaches
            // a robot that started walking during the gap. Probe a bounded
            // set of starts. Do not feed them to the legacy turn selector.
            Candidate restart = linear;
            // A nearly horizontal coast can leave a grade outside the vertical
            // capture range of the fine search. Extend only on weak support.
            if (can_verify && chord.head<2>().norm() > 2. &&
                std::max(base, held) < .10 * rays.size() && std::abs(linear.pos.z()-seed.pos_.z()) > .35) {
                const double dz = std::copysign(std::min(1.5, .22*chord.head<2>().norm()),
                                                linear.pos.z()-seed.pos_.z());
                explore(seed.pos_ + dz * Vec3d::UnitZ());
                explore(linear.pos + .5 * dz * Vec3d::UnitZ());
                if (std::min(best.score-linear.score, test(best,1,.0625f)-test(linear,1,.0625f)) > 3.)
                    restart = best;
                best = linear;
            }
            if (can_verify && std::abs(v0) < .7 && chord.norm() < .8 * span &&
                std::min(base, held) < .20 * rays.size()) {
                for (double speed : {.55, 1., 1.45}) explore(previous.pos_, speed);
                if (std::min(best.score-linear.score, test(best,1,.0625f)-test(linear,1,.0625f)) > 3.)
                    restart = best;
                best = linear;
            }
            bool confirmed = false;
            const bool truncated = can_verify && span >= 1.2 && chord.norm() > .7*span &&
                std::abs(best.angle.z()) > .18 && std::abs(best.angle.z()) < .35 &&
                (best.pos-previous.pos_).norm() < .8*chord.norm() &&
                std::min(base,held) < .125*rays.size() &&
                std::min(best.score,test(best,1,.0625f)) < .23*rays.size();
            if (long_joint_gap && v0 > .15 && v0 < 2.8 &&
                (truncated || (std::min(base,held) < .10 * rays.size() &&
                std::min(best.score,test(best,1,.0625f)) < .18 * rays.size()))) {
                Candidate peak = linear;
                double high = -1.;
                const Vec3d forward = previous.rot_ * Vec3d::UnitX();
                for (double v : {v0, .7, 1.2, 1.65, 2.1}) {
                    for (int band : {-1,0,1}) {
                        best = {seed.pos_,Vec3d::Zero(),0.};
                        explore(previous.pos_,v,band);
                        const double val = test(best,1,.0625f);
                        const Vec3d curved = Sophus::SO3d::exp(Vec3d(0.,0.,.55*best.angle.z())) * forward;
                        const Vec3d d = best.pos-previous.pos_;
                        const double arc_len = d.dot(curved);
                        const double lateral = (d-arc_len*curved).norm();
                        const double rank = std::min(best.score,val) - rays.size() *
                            (.035 * lateral / span + .014 * std::abs(arc_len/span-v0));
                        if (rank > high && arc_len > .20 * span && arc_len < 2.8 * span &&
                            lateral < .35 * span) { high = rank; peak = best; }
                    }
                }
                best = peak;
                const double validation = test(best,1,.0625f);
                const double lift = std::min(best.score-base,validation-held);
                const bool gyro_support = measures_.imu_.size() >= 12 && std::abs(yaw_hint) > .25 &&
                    best.angle.z() * yaw_hint > .05 && std::abs(best.angle.z()-yaw_hint) < .16;
                confirmed =
                    high >= 0. &&
                    std::min(best.score, validation) > (gyro_support ? .13 : .18) * rays.size() &&
                    lift > .032 * rays.size() &&
                    ((best.pos - seed.pos_).norm() > .5 ||
                     std::abs((rotation(best.angle) * previous.rot_ * seed.rot_.inverse()).log().z()) > .08);
                LOG(INFO) << "Recovery arc " << std::fixed << std::setprecision(3) << lidar_end_time_ << " " << v0
                          << " " << high << " " << lift << " " << best.angle.transpose() << " "
                          << (previous.rot_.inverse() * (best.pos-previous.pos_)).transpose() << " " << confirmed;
                if (!confirmed) best = linear;
            }
            double check = test(best, 1, .0625f);
            const bool translation = long_joint_gap && !turn && ((best.pos - seed.pos_).norm() < 1.5 ||
                std::min(base, held) > .11 * rays.size()) && (best.pos-seed.pos_).norm() > 1. &&
                (best.pos-seed.pos_).norm() < 2.5 &&
                (best.pos-previous.pos_).norm() > .25 * span &&
                std::min(best.score-base,check-held) > .10*rays.size() && std::min(best.score,check) > .22*rays.size();
            const bool regular = !sparse && (cross_check || confirmed || std::abs(best.angle.z()) > .35 ||
                                 translation || (uncertain && best.score > original.score));
            if (!regular && restart.score > best.score) {
                best = restart;
                check = test(best, 1, .0625f);
            }
            const double yaw_disagreement =
                std::abs((rotation(best.angle) * previous.rot_ * seed.rot_.inverse()).log().z());
            // Only override a short-gap prior when the proposed turn is
            // kinematically plausible and both ray sets favour the new pose.
            // A coasting prediction can point in the opposite direction on
            // a short blind bend. Require agreement between surviving gyro
            // samples and both ray sets before relaxing the minimum lift.
            const double prior_yaw = (seed.rot_ * previous.rot_.inverse()).log().z();
            const bool counter_turn = gyro_turn && measures_.imu_.size() >= 12 &&
                prior_yaw * yaw_hint < 0. && std::abs(best.angle.z() - yaw_hint) < .10 &&
                std::min(best.score, check) > .11 * rays.size();
            const bool missed_bend = short_outage && !sparse && std::abs(prior_yaw) < .06 &&
                std::abs(best.angle.z()) > .14 && std::abs(best.angle.z()) < .35 &&
                std::abs(yaw_hint) < .1 && (best.pos-previous.pos_).norm() < 3.*span &&
                std::min(best.score,check) > .16*rays.size() &&
                std::min(best.score-base,check-held) > .075*rays.size();
            const bool verified_short = !short_outage || missed_bend ||
                (base < .16 * rays.size() && std::abs(best.angle.z()) > .35 &&
                 std::abs(best.angle.z()) <= 2. * span && yaw_disagreement > (gyro_turn ? .12 : .2) &&
                 (best.pos - previous.pos_).norm() <= 3. * span &&
                 std::min(best.score-base, check-held) > (counter_turn ? .025 : .04) * rays.size() &&
                 (best.angle.z() * yaw_hint > .08 || std::min(best.score, check) > .18 * rays.size()));
            const Vec3d tangent = previous.rot_ * Vec3d::UnitX();
            const bool reversal = long_joint_gap && previous.vel_.dot(tangent) > .5 && chord.dot(tangent) > .4 * span &&
                                  (best.pos-previous.pos_).dot(tangent) < 0. && std::abs(best.angle.z()) < .3;
            if (reversal) LOG(INFO) << "Rejected reverse chord";
            // A near right-angle match on one wall can beat the straight
            // prediction on both ray splits. They share the same scene.
            // Large heading jumps need a second source of information:
            // a compatible turn rate, or the independent arc search.
            const bool corroborated_turn = measures_.imu_.size() >= 12 &&
                std::abs(yaw_hint - best.angle.z()) < .25;
            const bool ambiguous_turn = long_joint_gap && !confirmed && !corroborated_turn &&
                std::abs(best.angle.z()) > 1.2 && yaw_disagreement > .6;
            if (ambiguous_turn) {
                LOG(WARNING) << "Unverified turn after outage " << best.angle.z()
                             << " yaw innovation " << yaw_disagreement << " imu hint " << yaw_hint
                             << " scan_end " << std::setprecision(15) << lidar_end_time_;
            }
            bool verified = false;
            const bool slow_start = std::abs(v0) < .35 && chord.norm() < .4 * span && span < 2.;
            // Reject an implausible change in velocity even when the return
            // resembles another surface in both the local and historical map.
            const Vec3d innovation = best.pos - seed.pos_;
            // Do not displace a plausible coast by less than one support
            // diameter just to correct tilt. For a larger displacement,
            // demand a usable live match or strong historical agreement.
            const bool coupled = span >= 3. && innovation.norm() <= .95 &&
                                 innovation.head<2>().norm() > .4 &&
                                 best.angle.head<2>().norm() > .035 &&
                                 std::min(best.score, check) > .18*rays.size();
            if (can_verify && !regular && !reversal && std::abs(best.angle.z()) < .25 &&
                innovation.norm() > (coupled ? .25 : slow_start ? .55 : (span >= 1.65 && span <= 2. ? .65 : .95)) &&
                innovation.norm() < 1.2 * span && std::abs(innovation.z()) < .45 * span + .15 &&
                (best.pos-previous.pos_).norm() > .20 * span &&
                (best.pos-previous.pos_).norm() < 2.8 * span) {
                const SE3 trial(rotation(best.angle) * previous.rot_, best.pos);
                const auto fit = CompareHistory(seed, trial, lidar_end_time_, 0., trial);
                const bool strong_start = slow_start && fit.score > .44 && fit.live > .40 &&
                                          std::min(best.score, check) > .27 * rays.size();
                // A stationary scan or an already well supported prediction
                // should not be replaced by a pose on a similar surface.
                const bool supported = span >= 3. && std::min(base, held) > .18 * rays.size();
                const double min_gain = coupled ? .055 : supported ? .2 : strong_start ? .015 :
                                         (!slow_start && innovation.norm() <= .95 ? .16 : .04);
                verified = fit.enough && fit.gain > min_gain && fit.score > .25 &&
                           (!coupled || fit.live > .20 || fit.score > .40) &&
                           std::min(best.score-base,check-held) > (slow_start ? .045 : .08)*rays.size() &&
                           std::min(best.score,check) > .20*rays.size();
                // A long coast can overrun a decelerating platform. Require
                // two independent ray sets, history gain and a forward chord.
                const Vec3d travel=best.pos-previous.pos_, prior=seed.pos_-previous.pos_;
                const double fraction=travel.dot(prior)/std::max(1.e-6,prior.squaredNorm());
                braking = !verified && span>=2. && prior.norm()>1.4*span && fraction>.45 && fraction<.84 &&
                    (travel-fraction*prior).norm()<.20*span && std::abs(best.angle.z())<.15 &&
                    std::max(base,held)<.10*rays.size() && std::min(best.score,check)>.17*rays.size() &&
                    std::min(best.score-base,check-held)>.095*rays.size() &&
                    fit.enough && fit.gain>.03 && fit.score>.14 && fit.score>2.*fit.live;
                LOG(INFO) << "GapFit " << std::setprecision(15) << lidar_end_time_ << " " << rays.size()
                          << " " << base << " " << held << " " << best.score << " " << check
                          << " delta " << (best.pos-seed.pos_).transpose() << " history " << fit.live
                          << " " << fit.score << " " << fit.gain << " " << fit.enough << " " << verified;
            }
            // After a blind interval the instantaneous vertical velocity can
            // be wrong by more than the local search can travel. Build a
            // separate family of 3-D chords from older positions. Keep the
            // measured grade and re-fit all six axes, including height.
            if (can_verify && !regular && !ambiguous_turn && !reversal && span >= 1.2 &&
                std::abs(best.angle.z()) < .35 && std::min(base, held) < .16 * rays.size()) {
                for (auto it = motion_.rbegin(); it != motion_.rend(); ++it) {
                    const double dt = previous.timestamp_ - it->timestamp_;
                    if (dt < 1.6) continue;
                    if (dt > 5.) break;
                    const Vec3d travel = (previous.pos_ - it->pos_) * (span / dt);
                    if (!(travel.norm() < 2.8*span && travel.norm() > .45*span &&
                          std::abs(travel.z()-chord.z()) > .38*span &&
                          (it->rot_.inverse()*previous.rot_).log().norm() < .45)) break;
                    // Repeating structures can gain score one bay farther
                    // away. Do not replace an already verified 3-D motion
                    // consistent with the longer velocity estimate.
                    if (verified && (best.pos-previous.pos_-travel).norm() < .15*span) break;
                    const auto before = best;
                    best.score = -1.;
                    for (double scale : {1., .75, 1.35})
                        explore(previous.pos_ + travel * scale);
                    const double val = test(best,1,.0625f);
                    const SE3 trial(rotation(best.angle) * previous.rot_, best.pos);
                    const auto hist = CompareHistory(seed, trial, lidar_end_time_, 0., trial);
                    // Both initialisations can converge to the same surface. In that
                    // case requiring a further score increase tests the order of
                    // optimisation, not agreement with the inertial prediction.
                    const Vec3d step = best.pos - previous.pos_;
                    const bool consensus = !verified && step.norm() < 2.8 * span &&
                        !(previous.vel_.dot(tangent) > .5 && chord.dot(tangent) > .4 * span && step.dot(tangent) < 0.) &&
                        hist.score > .39 && hist.gain > .24 &&
                        std::abs(step.z() - travel.z()) < .09 * span &&
                        std::abs(seed.pos_.z() - previous.pos_.z() - travel.z()) > .55 * span &&
                        (best.pos - before.pos).norm() < .05 &&
                        (best.angle - before.angle).norm() < .01;
                    const double margin = std::min(best.score - before.score, val - check) / rays.size();
                    const bool pass = hist.enough && hist.score > .26 && hist.gain > .05 &&
                        (best.pos-previous.pos_-travel).norm() < .9*span &&
                        std::abs(best.angle.z()) < .5 && std::min(best.score-base,val-held) > .055*rays.size() &&
                        (margin > .01 || (consensus && margin > -.01));
                    LOG(INFO) << "GapTrace " << std::setprecision(16) << lidar_end_time_ << " "
                              << std::setprecision(4) << travel.transpose() << " " << (best.pos-previous.pos_).transpose()
                              << " " << hist.score << " " << hist.gain << " " << std::min(best.score-before.score,val-check)/rays.size()
                              << " " << pass;
                    if (pass) { verified=true; check=val; }
                    else best=before;
                    break;
                }
            }
            if (!ambiguous_turn && !reversal && verified_short && (verified || regular || braking || missed_bend) && best.score > base + 10 && check > held + 8 &&
                std::min(best.score, check) > .08 * rays.size()) {
                seed.pos_ = best.pos;
                seed.rot_ = rotation(best.angle) * previous.rot_;
                seed.vel_ = (best.pos - previous.pos_) / span;
                LOG(INFO) << "Recovery selection " << std::setprecision(15) << lidar_end_time_
                          << " " << translation << " " << uncertain << " " << (best.pos - previous.pos_).norm();
                // A large inertial innovation and a supported interior yaw
                // solution make a single wide search ambiguous. Track the
                // local solution first and validate the other on new scans.
                if (!verified && !braking && severe_joint_gap && interior_heading && !confirmed) {
                    alternate = seed;
                    dual = true;
                } else {
                    chord_reseeded = verified;
                    kf_.ChangeX(seed);
                    LOG(INFO) << "Recovered interrupted turn " << best.angle.transpose();
                }
            }
        }
    }
    // A long simultaneous gap can hide tilt even with a small translation
    // innovation. Test narrower hypotheses unless propagation also disagrees.
    // Require support on independent rays and leave elevation unconstrained.
    bool short_tilt = false;
    if (field && health == InputHealth::JointGap && span < 1.) {
        const Vec3d change = (kf_.GetX().rot_ * previous.rot_.inverse()).log();
        short_tilt = change.head<2>().norm() > .12 && std::abs(change.z()) < .1;
    }
    if ((severe_joint_gap || long_joint_gap || short_tilt) && cur_pts >= 600) {
        auto seed = kf_.GetX();
        const Mat3f R = (seed.rot_ * seed.offset_R_lidar_).matrix().cast<float>();
        const Vec3f t = (seed.rot_ * seed.offset_t_lidar_).cast<float>();
        const Vec3f origin = seed.pos_.cast<float>();
        std::vector<Vec3f> support;
        support.reserve(768);
        for (int i = 0; i < cur_pts; i += (cur_pts + 767) / 768) {
            const Vec3f ray = R * scan_down_body_->points[i].getVector3fMap() + t;
            const float d = ray.head<2>().squaredNorm();
            if (d > 4.f && d < 400.f) support.push_back(ray);
        }
        auto evaluate = [&](const Vec3d &tilt, size_t split) {
            const Mat3f rot = Sophus::SO3d::exp(tilt).matrix().cast<float>();
            return SupportScore(support, origin, rot, split, .16f, QuarantinedLayer());
        };
        if (support.size() >= 160) {
            Vec3d tilt = Vec3d::Zero();
            const double base = evaluate(tilt, 0);
            double best = base;
            for (int i = -3; i <= 3; ++i) {
                for (int j = -3; j <= 3; ++j) {
                    if (i*i + j*j > 10 || (!i && !j)) continue;
                    const double spacing = severe_joint_gap || short_tilt ? .04 : .0175;
                    const Vec3d step(spacing * i, spacing * j, 0.);
                    const double score = evaluate(step, 0);
                    if (score > best) { best = score; tilt = step; }
                }
            }
            if (best >= 16 && best > base + (short_tilt ? 12 : 5) &&
                evaluate(tilt, 1) > evaluate(Vec3d::Zero(), 1) + (short_tilt ? 10 : 4)) {
                seed.rot_ = Sophus::SO3d::exp(tilt) * seed.rot_;
                kf_.ChangeX(seed);
                LOG(INFO) << "Recovered tilt " << tilt.transpose() << " score " << base << " -> " << best;
            }
        }
    }
    // A coasting front end can accumulate biased plane residuals. Only
    // reweight sustained IMU outages with continuous lidar in the entire
    // reference interval. Freeze the choice for every IEKF iteration.
    if (field && p_imu_->Coasted()) witness_.imu_gap = lidar_end_time_;
    if (span > .45) {
        last_lidar_gap_ = lidar_end_time_;
        lidar_gap_seconds_ += span;
    }
    if (field) {
        const bool interrupted = span > .45 || p_imu_->Coasted();
        if (span > 5.) tilt_evidence_ = {};
        const double elapsed = lidar_end_time_ - std::max(last_lidar_gap_, witness_.imu_gap);
        const bool before = tilt_evidence_.evaluated;
        const bool mature = elapsed >= 160. ||
            (lidar_end_time_ - first_lidar_time_ >= 165. && tilt_evidence_.distance >= 30. && elapsed >= .15);
        if (!interrupted) {
            // During prolonged IMU loss the first mature segment may be a
            // straight approach. Keep collecting observed travel until a
            // turn constrains tilt. Never reopen an already settled vote.
            // Interrupted scans rebase 'last' below without adding mileage.
            const bool sparse_imu = mature && !before && tilt_evidence_.distance >= 30. &&
                lidar_gap_seconds_ < .45 &&
                p_imu_->TotalCoastSeconds() > .18 * (lidar_end_time_ - first_lidar_time_);
            const bool straight = sparse_imu &&
                (tilt_evidence_.last - tilt_evidence_.first).head<2>().norm() > .75 * tilt_evidence_.distance;
            tilt_evidence_.Observe(previous.pos_, mature && !straight);
        }
        if (!before && tilt_evidence_.evaluated)
            LOG(INFO) << "Tilt evidence path " << tilt_evidence_.distance
                      << " chord " << (tilt_evidence_.last-tilt_evidence_.first).head<2>().norm()
                      << " allowed " << tilt_evidence_.allow;
    }
    robust_coast_ = false;
    if (field && p_imu_->Coasted() && lidar_end_time_ >= lidar_recovery_until_ &&
        lidar_end_time_ - last_lidar_gap_ >= 15.) {
        for (auto it = motion_.rbegin(); it != motion_.rend(); ++it) {
            const double start = it->timestamp_;
            const double dt = lidar_end_time_ - start;
            if (dt < 15.) continue;
            const double coast = p_imu_->TotalCoastSeconds() - it->coast;
            // A continuous outage needs earlier intervention. Intermittent
            // loss alone must exceed the heading search entry threshold.
            const double threshold = p_imu_->RecoveringLongCoast(lidar_end_time_) ? .50 : .60;
            robust_coast_ = start >= last_lidar_gap_ && dt <= 20. && coast > threshold * dt;
            break;
        }
    }
    // Evaluate an independent translation prior before iterating into a
    // wrong basin. Leave all ordinary scans and short coasts on the fast path.
    const bool reseeded = chord_reseeded || (!RelockPending() && long_joint_gap && span >= 2.0 && !near_field_ &&
                                             !dual && cur_pts >= 600 && all_keyframes_.size() >= 4 &&
                                             !witness_.Active() && ReacquireTranslation(previous, span));
    const bool anchored = field && !RelockPending() && !near_field_ && !dual && !reseeded && cur_pts >= 300 &&
                          all_keyframes_.size() >= 4 && ReacquireView(previous);
    if ((long_joint_gap || (short_outage && (kf_.GetX().pos_ - previous.pos_).norm() > 2.5 * span)) && !near_field_ &&
        cur_pts >= 600 && !reseeded && !anchored && !RelockPending() && all_keyframes_.size() >= 4) {
        const auto tic = std::chrono::steady_clock::now();
        auto seed = kf_.GetX();
        trust166::Surface grid;
        int used=0;
        for (auto it=std::make_reverse_iterator(all_keyframes_.begin() + HistorySize());it!=all_keyframes_.rend() && used<8;++it) {
            const auto &view=*it;
            const auto &past=view->GetState();
            if (past.timestamp_>previous.timestamp_+.001) continue;
            if (witness_.Active() && past.timestamp_>=witness_.since) continue;
            auto cloud=view->GetCloud();
            if (!cloud || cloud->empty()) continue;
            const SE3 base=view->GetLIOPose()*SE3(past.offset_R_lidar_,past.offset_t_lidar_);
            const Mat3f rot=base.so3().matrix().cast<float>();
            const Vec3f tr=(base.translation()-previous.pos_).cast<float>();
            if (tr.norm()>18.f) continue;
            for (size_t i=0;i<cloud->size();i+=(cloud->size()+5999)/6000)
                grid.Add(rot*cloud->points[i].getVector3fMap()+tr,used);
            ++used;
        }
        const int planes=grid.Seal();
        trust166::Points query;
        const Mat3f ext=seed.offset_R_lidar_.matrix().cast<float>();
        const Vec3f t=seed.offset_t_lidar_.cast<float>();
        for (int i=0;i<cur_pts;i+=(cur_pts+1799)/1800) {
            Vec3f p=ext*scan_down_body_->points[i].getVector3fMap()+t;
            if (p.squaredNorm()>=2.f && p.squaredNorm()<425.f) query.push_back(p);
        }
        const trust166::Pose prior{(seed.pos_-previous.pos_).cast<float>(),seed.rot_.matrix().cast<float>()};
        Vec3f chord=(previous.vel_*span).cast<float>();
        for (auto it=motion_.rbegin(); it!=motion_.rend(); ++it) {
            const double dt=previous.timestamp_-it->timestamp_;
            if (dt<1.4) continue;
            if (dt<4.) chord=((previous.pos_-it->pos_)*(span/dt)).cast<float>();
            break;
        }
        const Mat3f last=previous.rot_.matrix().cast<float>();
        const Vec3f axis=last.col(0);
        trust166::Fit live{prior,grid.Score(query,prior,0),grid.Score(query,prior,1)},best=live;
        float support = std::max(live.train, live.held);
        auto test_pose=[&](const trust166::Pose &p) {
            auto fit=grid.Refine(query,p);
            if (fit.pose.t.dot(chord)<(span>=2. ? .36f : .56f)*chord.squaredNorm() || fit.pose.t.norm()>2.6*span) return;
            support = std::max(support, std::max(fit.train, fit.held));
            if (fit.train>best.train) best=fit;
        };
        test_pose(prior);
        test_pose({chord,last});
        test_pose({prior.t,last});
        for (float step : {-.9f,-.45f,.45f,.9f}) test_pose({prior.t+axis*step,prior.r});
        for (float speed : {.45f,1.f,1.55f,2.f}) test_pose({axis*(speed*float(span)),last});
        const auto delta=best.pose.t-prior.t;
        const Vec3d tilt=(Sophus::SO3d(Eigen::Quaterniond(best.pose.r.cast<double>()).normalized())*
                          seed.rot_.inverse()).log();
        const Vec3f step=best.pose.t;
        const bool coupled=std::max(live.train,live.held)<.10f &&
            (std::abs(delta.z())>.27 || tilt.norm()>.055 ||
             (delta.norm()>.75 && std::min(best.train,best.held)>.25f));
        const bool along=std::max(live.train,live.held)<.22f && delta.dot(axis)>.5f && step.dot(axis)>span && std::abs(tilt.z())<.07 &&
            std::min(best.train,best.held)>.21f;
        const float seen=grid.Score(query,best.pose,1,true);
        const float old=grid.Score(query,prior,1,true);
        const bool overshoot=prior.t.norm()>3.*span && step.norm()<2.45*span && best.held>.13f &&
            std::abs(tilt.z())<.07 && (step-chord).norm()<span;
        bool pass=(coupled || along || overshoot) && std::abs(delta.z()) < .5*span && used>=3 && planes>=80 && query.size()>=300 &&
            seen>.04f && seen>old && std::min(best.train,best.held)>.12f &&
            std::min(best.train-live.train,best.held-live.held)>(overshoot?.045f:.075f) &&
            tilt.norm()<.19 && delta.norm()>.38f && delta.norm()<(overshoot?2.:1.15)*span &&
            step.norm()<2.6*span && step.dot(axis)>.20*span && (step-chord).norm()<(overshoot?1.:.85)*span;
        double velocity_gain=1.;
        // Compare with the converged fast path. A poor propagation
        // can already be repaired by the IEKF.
        if (pass) {
            scan_down_world_->resize(cur_pts);
            if (nearest_points_.size() < cur_pts) nearest_points_.resize(cur_pts);
            residuals_.resize(cur_pts, 0);
            point_selected_surf_.resize(cur_pts, 1);
            plane_coef_.resize(cur_pts, Vec4f::Zero());
            neighborhoods_.resize(cur_pts);
            plane_valid_.assign(cur_pts, 0);
            predicted_tilt_=seed;
            auto probe=kf_;
            probe.Update(ESKF::ObsType::LIDAR,1e-3);
            neighborhoods_.clear();
            auto local=probe.GetX();
            if (!dual && effect_feat_num_ < .12*cur_pts) local=seed;
            const trust166::Pose settled{(local.pos_-previous.pos_).cast<float>(),local.rot_.matrix().cast<float>()};
            const double distance=(best.pose.t-settled.t).norm();
            const float gain=best.held-grid.Score(query,settled,1);
            const float repeated=seen-grid.Score(query,settled,1,true);
            // A large simultaneous tilt and height innovation calls for a
            // matched velocity prior even when IEKF arrived at a similar pose.
            const bool vertical=!witness_.Active() && span>=1.25 && delta.norm()>.5 &&
                tilt.head<2>().norm()>.055 &&
                std::abs(delta.z())>.30;
            pass=(distance>.32 && gain>.025f && repeated>.020f) ||
                 (vertical && gain>-.01f && repeated>-.01f) ||
                 (along && distance>.24 && gain>.012f && repeated>.008f);
            // Ignore sub-voxel changes during quarantine. Weak support
            // along the travel direction is ambiguous at cruising speed.
            if (witness_.Active() && distance<.5 && !overshoot) pass=false;
            if (!witness_.Active() && !vertical && repeated<.020f && chord.norm()>=span) pass=false;
            // An uncertain chord measures average, not terminal velocity.
            if (witness_.Active() && along && repeated<.012f) velocity_gain=.5;
            LOG(INFO)<<"TrustCheck "<<std::setprecision(16)<<lidar_end_time_<<" "<<std::setprecision(4)
                     <<distance<<" "<<gain<<" "<<repeated<<" "<<pass;
        }
        if (pass) {
            dual=false;
            recovery_={};
            seed.pos_=previous.pos_+step.cast<double>();
            seed.rot_=Sophus::SO3d(Eigen::Quaterniond(best.pose.r.cast<double>()).normalized());
            if (velocity_gain==1.) seed.vel_=step.cast<double>()/span;
            else seed.vel_+=velocity_gain*(step.cast<double>()/span-seed.vel_);
            kf_.ChangeX(seed);
        }
        // In the absence of a supported match, reject an isolated vertical
        // velocity spike using the measured grade of a longer baseline. This
        // is a prediction only. The normal filter and write guards still run.
        if (!pass && !dual && !witness_.Active() && used >= 3 && planes >= 80 && query.size() >= 300 &&
            std::max(live.train, live.held) < .04f && support < .10f) {
            for (auto it = motion_.rbegin(); it != motion_.rend(); ++it) {
                const double dt = previous.timestamp_ - it->timestamp_;
                if (dt < 1.6) continue;
                if (dt > 5. || (it->rot_.inverse() * previous.rot_).log().norm() >= .45) break;
                const Vec3d mean = (previous.pos_ - it->pos_) / dt;
                // Weak returns that favour the original jump veto this prior.
                // A missing surface supplies no such vote. When one is seen,
                // require its vertical displacement to agree independently.
                const bool unseen = long_joint_gap && support <= 0.f;
                const bool corroborated = std::min(best.train, best.held) > .01f &&
                    std::abs(best.pose.t.z() - mean.z() * span) < .15 * span &&
                    std::min(best.train - live.train, best.held - live.held) > .005f;
                if ((unseen || corroborated) && mean.norm() > .45 && mean.norm() < 2.8 && std::abs(mean.z()) < .30 &&
                    std::abs(prior.t.z() / span - mean.z()) > .38) {
                    grade_changed = true;
                    seed.pos_.z() += .85 * (mean.z() * span - prior.t.z());
                    seed.vel_.z() += .85 * (mean.z() - seed.vel_.z());
                    kf_.ChangeX(seed);
                    LOG(INFO) << "GapGrade " << std::setprecision(16) << lidar_end_time_
                              << " " << dt << " " << prior.t.z() << " " << mean.z() * span;
                }
                break;
            }
        }
        LOG(INFO)<<"TrustFit "<<std::setprecision(16)<<lidar_end_time_<<" "<<std::setprecision(4)<<span<<" "
            <<used<<" "<<planes<<" "<<query.size()<<" "<<live.train<<" "<<live.held<<" "<<best.train<<" "
            <<best.held<<" "<<delta.transpose()<<" "<<tilt.transpose()<<" "<<prior.t.transpose()<<" "
            <<chord.transpose()<<" "<<best.pose.t.transpose()<<" "<<dual<<" "<<witness_.Active()<<" "
            <<reseeded<<" "<<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-tic).count()<<" "<<pass<<" "<<seen<<" "<<old;
    }
    scan_down_world_->resize(cur_pts);
    // Only [0,cur_pts) is read. Keep small neighbour buffers across
    // scan-size oscillations, releasing a large tail after a dense scan.
    if (nearest_points_.size() < cur_pts || nearest_points_.size() > 8192) nearest_points_.resize(cur_pts);

    Timer::Evaluate(
        [&, this]() {
            // 成员变量预分配
            residuals_.resize(cur_pts, 0);
            point_selected_surf_.resize(cur_pts, 1);
            plane_coef_.resize(cur_pts, Vec4f::Zero());

            auto old_state = kf_.GetX();

            if (recovery_.samples &&
                (dual || silence > 1. || lidar_end_time_ <= recovery_.start || lidar_end_time_ - recovery_.start > 2.)) {
                recovery_ = {};
            }
            if (recovery_.samples) {
                // Only pre-interruption keyframes may vote. Keep the rolling
                // map available for tracking without letting it vote for itself.
                auto bounded = ivox_options_;
                bounded.capacity_ = 8192;
                IVoxType reference(bounded);
                PointVector support;
                support.reserve(8192);
                int views = 0;
                for (auto it = std::make_reverse_iterator(all_keyframes_.begin() + HistorySize()); it != all_keyframes_.rend() && views < 4; ++it) {
                    const auto &view = *it;
                    if (view->GetState().timestamp_ >= recovery_.start) continue;
                    const auto scan = view->GetCloud();
                    if (!scan || scan->empty()) continue;
                    const SE3 pose = view->GetLIOPose();
                    const Mat3f rot = pose.so3().matrix().cast<float>();
                    const Vec3f center = pose.translation().cast<float>();
                    for (size_t i = 0; i < scan->size(); i += (scan->size()+2047)/2048) {
                        PointType pt = scan->points[i];
                        pt.getVector3fMap() = rot * scan->points[i].getVector3fMap() + center;
                        if (pt.getVector3fMap().allFinite()) support.push_back(pt);
                    }
                    ++views;
                }
                reference.AddPoints(support);
                const SE3 live = old_state.GetPose();
                const SE3 other = recovery_.other_from_live * live;
                std::vector<Vec3f> rays;
                rays.reserve(768);
                const Mat3f R = old_state.offset_R_lidar_.matrix().cast<float>();
                const Vec3f t = old_state.offset_t_lidar_.cast<float>();
                for (int i = 0; i < cur_pts; i += (cur_pts + 767) / 768) {
                    Vec3f ray = R * scan_down_body_->points[i].getVector3fMap() + t;
                    if (ray.squaredNorm() >= 1.f) rays.push_back(ray);
                }
                auto score = [&](const SE3 &pose, size_t split) {
                    const Vec3f p = pose.translation().cast<float>();
                    const Mat3f rot = pose.so3().matrix().cast<float>();
                    return PairedReferenceScore(rays, p, rot, split, .0625f, .25f, reference);
                };
                const double gain = std::min(score(other, 0) - score(live, 0),
                                             score(other, 1) - score(live, 1));
                const double correction = (other.translation() - live.translation()).norm();
                if (rays.size() >= 160 && gain > .015) ++recovery_.wins;
                recovery_.advantage += gain;
                LOG(INFO) << "Reacquire vote " << recovery_.samples << " gain " << gain << " distance " << correction;
                if (++recovery_.samples >= 3) {
                    if (recovery_.wins == 2 && recovery_.advantage > .05 && correction <= .20 &&
                        recovery_.other_from_live.so3().log().norm() < .12) {
                        old_state.rot_ = other.so3();
                        old_state.pos_ = other.translation();
                        old_state.vel_ = recovery_.other_from_live.so3() * old_state.vel_;
                        kf_.ChangeX(old_state);
                        LOG(INFO) << "Reacquire confirmed alternate";
                    }
                    recovery_ = {};
                }
            }
            // No cached cell address survives an insertion, eviction or map change.
            neighborhoods_.resize(cur_pts);
            if (dual) {
                auto shadow = kf_;
                shadow.ChangeX(alternate);
                plane_valid_.assign(cur_pts, 0);
                shadow.Update(ESKF::ObsType::LIDAR, 1e-3);
                alternate = shadow.GetX();
                neighborhoods_.clear();
                neighborhoods_.resize(cur_pts);
            }
            plane_valid_.assign(cur_pts, 0);
            predicted_tilt_ = kf_.GetX();
            const auto prior_cov = kf_.GetP();
            kf_.Update(ESKF::ObsType::LIDAR, 1e-3);
            neighborhoods_.clear();
            state_point_ = kf_.GetX();
            // A handful of accidental matches on a different floor can
            // corrupt attitude and velocity before the second vote arrives.
            if (field && !near_field_ && !dual && !reseeded && !anchored &&
                all_keyframes_.size() >= 4 && effect_feat_num_ < .12*cur_pts) {
                kf_.ChangeP(prior_cov);
                kf_.ChangeX(old_state);
                state_point_ = old_state;
            }

            if (keep_first_imu_estimation_ && all_keyframes_.size() < 5 &&
                (old_state.rot_.inverse() * state_point_.rot_).log().norm() > 0.3 * M_PI / 180) {
                kf_.ChangeX(old_state);
                state_point_ = old_state;

                LOG(INFO) << "set state as prediction";
            }

            SE3 delta = old_state.GetPose().inverse() * state_point_.GetPose();
            LOG(INFO) << "delta norm: " << delta.translation().norm() << ", " << delta.so3().log().norm() * 180 / M_PI;

            // LOG(INFO) << "old yaw: " << old_state.rot_.angleZ() << ", new: " << state_point_.rot_.angleZ();

            state_point_.timestamp_ = measures_.lidar_end_time_;
            euler_cur_ = state_point_.rot_;
            pos_lidar_ = state_point_.pos_ + state_point_.rot_ * state_point_.offset_t_lidar_;
        },
        "IEKF Solve and Update");

    if (dual) {
        recovery_ = {};
        const SE3 local = state_point_.GetPose();
        const SE3 wide = alternate.GetPose();
        if (wide.matrix().allFinite() && local.matrix().allFinite()) {
            const double delta = (wide.translation()-local.translation()).norm();
            const double angle = (wide.so3()*local.so3().inverse()).log().norm();
            // Keep the local velocity and covariance even when the two
            // fits agree in pose. A long secant can bias the next turn.
            if (delta > .03 || angle > .03) {
                recovery_.start = lidar_end_time_;
                recovery_.samples = 1;
                recovery_.other_from_live = wide * local.inverse();
            }
            LOG(INFO) << "Reacquire dual fit distance " << delta << " angle " << angle
                      << " pending " << recovery_.samples;
        }
    }
    const double match_fraction = double(effect_feat_num_) / std::max(1, int(cur_pts));
    bool history_jump = anchored;
    if (reseeded) witness_.Quarantine(lidar_end_time_);
    // A stale local map can still provide a high inlier fraction after a
    // joint interruption. A large change from the propagated state calls
    // for an independent check before any new point is inserted.
    const bool dislocated = field && !near_field_ && !dual && !witness_.Active() &&
        all_keyframes_.size() >= 4 && p_imu_->Coasted() &&
        silence >= .35 && silence < 1. &&
        ((state_point_.pos_-predicted_tilt_.pos_).norm() > .12 ||
         (state_point_.rot_.inverse()*predicted_tilt_.rot_).log().norm() > .04);
    if (dislocated) {
        LOG(INFO) << "Gap innovation " << std::setprecision(16) << lidar_end_time_
                  << " coverage " << match_fraction;
    }
    bool continuation = false;
    const bool protect =
        field && !near_field_ && all_keyframes_.size() >= 4 &&
        (GuardRelock(silence, match_fraction, history_jump, continuation) ||
         (!continuation && witness_.Begin(lidar_end_time_, silence, match_fraction, coverage, dislocated || grade_changed) &&
          CheckHistory(silence, match_fraction, history_jump)));
    if (field) {
        // A verified re-entry into the same map preserves a completed
        // gravity observability decision. Never count a jump as motion.
        if (history_jump && (!protect || !tilt_evidence_.evaluated)) tilt_evidence_ = {};
        else if ((span > .45 || p_imu_->Coasted()) && tilt_evidence_.started && !tilt_evidence_.evaluated)
            tilt_evidence_.last = state_point_.pos_;  // Do not count an unobserved chord as evidence.
        const bool was_valid = export_health_.valid;
        export_health_.Check(state_point_.pos_, previous.pos_, silence, history_jump || RelockPending());
        if (!state_point_.rot_.matrix().allFinite() || !state_point_.vel_.allFinite())
            export_health_.valid = false;
        if (was_valid && !export_health_.valid)
            LOG(ERROR) << "Unbounded motion, quarantining map until next mapping session";
        if (!export_health_.valid) return false;
    }
    coast_rate_time_ = lidar_end_time_;
    coast_yaw_rate_ = field && measures_.imu_.empty() && regular_coast && effect_feat_num_ >= 300
        ? (state_point_.rot_ * previous.rot_.inverse()).log().z() / silence : 0.;

    // One final trust decision gates the live pose and all durable map updates.
    // Publish before checking late returns, which can take a full scan period.
    // Keep the raw diagnostic trace even while navigation output is held.
    const bool trusted_output = !RelockPending() && !(field && (protect || recovery_.samples));
    console::Odometry(cur_pts, effect_feat_num_, state_point_.pos_.x(), state_point_.pos_.y(), state_point_.pos_.z());
    if (field && !trusted_output) gravity_pose_.Hold(state_point_.timestamp_);
    if (field && trusted_output && UpdateLevel(health == InputHealth::Nominal && effect_feat_num_ >= 300)) {
        if (odometry_callback_) odometry_callback_(gravity_pose_);
        LOG(INFO) << "Gravity odometry " << std::setprecision(16) << gravity_pose_.stamp << " "
                  << gravity_pose_.position.transpose() << " " << gravity_pose_.orientation.unit_quaternion().coeffs().transpose()
                  << " " << gravity_pose_.refreshed << " " << gravity_pose_.up.transpose();
    }

    if (adaptive_input_) {
        LOG(INFO) << "Odometry sample " << std::setprecision(16) << state_point_.timestamp_ << " "
                  << state_point_.pos_.transpose() << " " << state_point_.GetPose().so3().unit_quaternion().coeffs().transpose()
                  << " " << effect_feat_num_;
    }

    // The first deskewed cloud seeded iVox and the first solved pose
    // completes a real interpolation bracket. Attach delayed returns to KF0
    // before inserting this scan, so it cannot vote for its own support.
    const bool anchor_created = adaptive_input_ && !last_kf_;
    if (anchor_created && !ExportQuarantined()) MakeKF();
    if (adaptive_input_ && trusted_output && !ExportQuarantined()) CheckDelayedScans(previous);
    // During a short hold, keep scan-to-scan support in a disposable
    // overlay. Never promote it, even on successful recovery. All
    // independent votes and delayed scans read the trusted map alone.
    const bool provisional = protect && !RelockPending() && !recovery_.samples && !witness_.probation &&
                             witness_.candidate < 0 && !history_jump && effect_feat_num_ >= 100 &&
                             match_fraction >= .26;
    // Keep point-to-plane associations across close successive coasts.
    // A pose correction invalidates the local frame. Otherwise keep
    // the bounded overlay only inside the existing recovery window.
    const bool carry_overlay = QuarantinedLayer() && !history_jump && !RelockPending() &&
                               (protect || lidar_end_time_ < lidar_recovery_until_);
    auto *scratch = QuarantinedLayer(provisional || carry_overlay ||
                                     (ExportQuarantined() && !RecoveryLayer() && !RelockPending()));
    if (trusted_output && (!ExportQuarantined() || RecoveryLayer())) {
        Timer::Evaluate([&, this]() { MapIncremental(); }, "    Incremental Mapping");
    } else if (scratch && (provisional || trusted_output)) {
        MapIncremental(scratch);
    }

    LOG(INFO) << "[ mapping ]: In num: " << scan_undistort_->points.size() << " down " << cur_pts
              << " Map grid num: " << ivox_->NumValidGrids() << " effect num : " << effect_feat_num_;
    /// keyframes
    if (last_kf_ == nullptr) {
        if (!ExportQuarantined()) MakeKF();
    } else if (!anchor_created && trusted_output && !ExportQuarantined()) {
        SE3 last_pose = last_kf_->GetLIOPose();
        SE3 cur_pose = state_point_.GetPose();
        // In weak geometry a long stationary start followed by acceleration
        // is poorly represented by one long chord. Capture the first motion
        // using a real scan, without changing subsequent graph spacing.
        const double travel = (last_pose.translation() - cur_pose.translation()).norm();
        const bool onset = (walls_.active || (startup_.sparse >= 2 && !near_field_)) &&
                           all_keyframes_.size() == 1 &&
                           state_point_.timestamp_ - last_kf_->GetState().timestamp_ >= 1.5 &&
                           travel > std::max(.1, .1 * options_.kf_dis_th_);
        const double angle = (last_pose.so3().inverse() * cur_pose.so3()).log().norm();
        const bool weak_geometry = (startup_.sparse >= 2 || startup_.walls >= 2) && !near_field_;
        const bool bend = weak_geometry && sampling::TurningChord(travel, angle);
        bool accelerating = false;
        if (weak_geometry && options_.is_in_slam_mode_ && all_keyframes_.size() <= 4) {
            const auto anchor = last_kf_->GetState();
            accelerating = sampling::StartingChord(travel, state_point_.timestamp_ - anchor.timestamp_,
                                                    (state_point_.GetVel() - anchor.GetVel()).norm());
        }
        // Bound gaps in near-field motion without making graph nodes at rest.
        const double elapsed = state_point_.timestamp_ - last_kf_->GetState().timestamp_;
        const bool close_motion = near_field_ && options_.is_in_slam_mode_ &&
                                  elapsed >= .49 && (travel > .05 || angle > .04);
        if (onset || accelerating || bend || close_motion || travel > options_.kf_dis_th_ || angle > options_.kf_angle_th_) {
            MakeKF();
        } else if (adaptive_input_ && options_.is_in_slam_mode_) {
            // Bound memory even when stationary for minutes between two graph nodes.
            if (pending_scans_.size() == 64) pending_scans_.erase(pending_scans_.begin());
            auto candidate = std::make_shared<Keyframe>(0, scan_undistort_, state_point_);
            candidate->SetState(state_point_);
            pending_scans_.push_back(std::move(candidate));
        } else if (!options_.is_in_slam_mode_ && (state_point_.timestamp_ - last_kf_->GetState().timestamp_) > 2.0) {
            MakeKF();
        }
    }

    if (options_.is_in_slam_mode_ && adaptive_input_ && skip_lidar_num_ >= 2 && !RelockPending())
        UpdateMotion(history_jump);
    if (field) RememberFix(match_fraction);
    UpdateIMUPrediction();
    // Quarantined scans remain available for diagnostics and the
    // next matching attempt. Never publish an unconfirmed transform.
    if (!trusted_output) return false;

    if (ui_) {
        ui_->UpdateScan(scan_undistort_, state_point_.GetPose());
    }

    return true;
}

void LaserMapping::UpdateIMUPrediction() {
    // Seed prediction from an initialized scan state, including the first scan.
    kf_imu_ = kf_;
    // This pose is at scan end, which can lie between two IMU samples. Starting
    // from the preceding IMU timestamp would integrate that partial span twice.
    kf_imu_.SetTime(lidar_end_time_);
    for (const auto &imu : imu_buffer_) {
        const double dt = imu->timestamp - kf_imu_.GetX().timestamp_;
        if (dt > 0) {
            kf_imu_.Predict(dt, p_imu_->Q_, imu->angular_velocity, imu->linear_acceleration);
            kf_imu_.SetTime(imu->timestamp);
        }
    }
}

// Use only bracketed returns. Test against existing geometry before insertion;
// these observations must never update the filter, local map or loop graph.
void LaserMapping::CheckDelayedScans(const NavState &previous) {
    std::deque<DelayedScan> ready;
    {
        UL lock(mtx_buffer_);
        while (!delayed_scans_.empty() && delayed_scans_.front().end <= state_point_.timestamp_) {
            if (delayed_scans_.front().begin > witness_.last_safe)
                ready.push_back(std::move(delayed_scans_.front()));
            delayed_scans_.pop_front();
        }
    }
    if (state_point_.timestamp_ - support_time_ > .55 || state_point_.timestamp_ < support_time_) {
        delayed_support_.reset();
        support_scans_ = 0;
    }
    for (const auto &scan : ready) {
        // A packet can arrive just after its entire interval has been processed.
        // Only look back one completed segment. Do not extrapolate through gaps,
        // replay the filter, or add returns twice from overlapping segments.
        const bool history = scan.end <= previous.timestamp_;
        const double begin = history ? prior_scan_start_.timestamp_ : previous.timestamp_;
        const auto &endpoint = history ? previous : state_point_;
        const double dt = endpoint.timestamp_ - begin;
        if (!last_kf_ || !(dt > 0 && dt <= .55) || scan.end <= begin ||
            (history && (!late_history_ || begin <= 0 || state_point_.timestamp_ - begin > .55))) {
            LOG(WARNING) << "Late lidar unbracketed, lag_s " << state_point_.timestamp_ - scan.end;
            continue;
        }
        const SE3 start = history ? prior_scan_start_.pose_ : previous.GetPose();
        const SE3 finish = endpoint.GetPose();
        const auto delta = (start.so3().inverse() * finish.so3()).log().eval();
        const SE3 extrinsic(endpoint.offset_R_lidar_, endpoint.offset_t_lidar_);
        const SE3 anchor = last_kf_->GetLIOPose().inverse();
        // The voxel map is read-only until all blocks join. Merge in scan order so
        // the recovered cloud, support ratio and acceptance threshold stay identical.
        constexpr size_t block_size = 1024;
        std::vector<size_t> blocks((scan.points->size() + block_size - 1) / block_size);
        std::iota(blocks.begin(), blocks.end(), size_t{0});
        std::vector<size_t> counts(blocks.size()), votes(blocks.size());
        std::vector<PointVector> hits(blocks.size());
        // Every bracketed return gets an equal chance to contribute to the
        // follow-up map check, independent of parallel block scheduling.
        const size_t required = std::max<size_t>(60, (scan.points->size() + 4) / 5);
        std::for_each(std::execution::par, blocks.begin(), blocks.end(), [&](size_t g) {
            PointVector nearest;
            // Non-consecutive returns often touch the same stencil. Never
            // keep node pointers beyond this read-only block.
            std::vector<IVoxType::Neighborhood> cells(256);
            std::vector<IVoxType::DistPoint> candidates;
            size_t total = 0, good = 0;
            const size_t end = std::min(scan.points->size(), (g + 1) * block_size);
            for (size_t i = g * block_size; i < end; ++i) {
                const auto &raw = (*scan.points)[i];
                const double u = (scan.begin + raw.timestamp * .001 - begin) / dt;
                if (!(u > 0 && u <= 1.)) continue;
                const auto rotation = start.so3() * Sophus::SO3d::exp(u * delta);
                const Vec3d x = rotation * (extrinsic * raw.getVector3fMap().cast<double>().eval()) +
                                (1.-u)*start.translation() + u*finish.translation();
                PointType q = raw;
                q.getVector3fMap() = x.cast<float>();
                nearest.clear();
                auto &cell = cells[ivox_->NeighborhoodHash(q) % cells.size()];
                ivox_->GetClosestPoint(q, nearest, fasterlio::NUM_MATCH_POINTS, 5., candidates, &cell);
                ++total;
                Vec4f plane = Vec4f::Zero();
                if (nearest.size() < fasterlio::MIN_NUM_MATCH_POINTS ||
                    (q.getVector3fMap() - nearest.front().getVector3fMap()).squaredNorm() > .16f ||
                    !math::esti_plane(plane, nearest, .08f) ||
                    std::abs(plane.head<3>().dot(q.getVector3fMap()) + plane[3]) > .08f) continue;
                ++good;
                if (options_.is_in_slam_mode_) q.getVector3fMap() = (anchor * x).cast<float>();
                hits[g].push_back(q);
            }
            counts[g] = total;
            votes[g] = good;
        });
        const auto tested = std::accumulate(counts.begin(), counts.end(), size_t{0});
        const auto passed = std::accumulate(votes.begin(), votes.end(), size_t{0});
        const bool supported = passed >= 60 && passed * 5 >= tested;
        if (supported && options_.is_in_slam_mode_) {
            CloudPtr checked(new PointCloudType);
            checked->reserve(passed);
            for (const auto &chunk : hits)
                for (const auto &point : chunk) checked->push_back(point);
            // Keep anchor poses live for later graph corrections. Only pack the
            // immutable scan, using the same lossless fields as a timed keyframe.
            const auto storage = std::getenv("LF_EXPERIMENT_PACK_FRAMES") ? Keyframe::Storage::Deskewed
                                                                           : Keyframe::Storage::Native;
            recovered_map_.emplace_back(last_kf_, std::make_shared<Keyframe>(0, checked, last_kf_->GetState(), storage));
        }
        if (supported && !options_.is_in_slam_mode_) {
            // Keep a bounded, evenly spaced subset including weakly populated sectors.
            if (!delayed_support_) {
                delayed_support_.reset(new PointCloudType);
                support_time_ = state_point_.timestamp_;
            }
            if (delayed_support_->size() < 1536) ++support_scans_;
            size_t i = 0;
            const size_t stride = (passed + 383) / 384;
            for (const auto &chunk : hits)
                for (const auto &point : chunk)
                    if (i++ % stride == 0 && delayed_support_->size() < 1536) delayed_support_->push_back(point);
        }
        LOG(INFO) << "Late lidar checked " << tested << " supported " << passed
                  << " accepted " << supported << " bracket_s " << dt << " history " << history
                  << " input " << scan.points->size() << " guaranteed " << (!options_.is_in_slam_mode_ && passed >= required);
    }
    if (late_history_) prior_scan_start_ = TimedPose(previous.timestamp_, previous.GetPose());
}

void LaserMapping::MakeKF() {
    const bool pack = adaptive_input_ && options_.is_in_slam_mode_ && std::getenv("LF_EXPERIMENT_PACK_FRAMES");
    auto kf = std::make_shared<Keyframe>(kf_id_++, scan_undistort_, state_point_,
                                         pack ? Keyframe::Storage::Deskewed : Keyframe::Storage::Native,
                                         walls_.active);
    kf->lidar_gap_seconds_ = lidar_gap_seconds_;
    kf->imu_coast_seconds_ = p_imu_->TotalCoastSeconds();
    kf->view_origin_ = pending_view_origin_;
    pending_view_origin_ = -1;

    if (last_kf_) {
        // LOG(INFO) << "last kf lio: " << last_kf_->GetLIOPose().translation().transpose()
        //           << ", opt: " << last_kf_->GetOptPose().translation().transpose();

        /// opt pose 用之前的递推
        SE3 delta = last_kf_->GetLIOPose().inverse() * kf->GetLIOPose();
        kf->SetOptPose(last_kf_->GetOptPose() * delta);
    } else {
        kf->SetOptPose(kf->GetLIOPose());
    }

    kf->SetState(state_point_);
    console::Keyframe();

    const bool detail = adaptive_input_ && options_.is_in_slam_mode_;
    if (detail) SelectDetailScans(kf);
    LOG(INFO) << (detail ? "LIO: graph kf " : "LIO: create kf ") << kf->GetID() << ", state: " << state_point_.pos_.transpose()
              << ", kf opt pose: " << kf->GetOptPose().translation().transpose()
              << ", lio pose: " << kf->GetLIOPose().translation().transpose() << ", time: " << std::setprecision(14)
              << state_point_.timestamp_;

    if (options_.is_in_slam_mode_) {
        all_keyframes_.emplace_back(kf);
    }

    last_kf_ = kf;
}

bool LaserMapping::NormalizeRoboSenseClock(PointCloudType &cloud, double &begin, double &end) {
    constexpr double kHeaderToleranceMs = 350.0;
    constexpr double kTailMarginMs = 35.0;
    constexpr double kMinPointTimeSpanMs = 15.0;
    constexpr size_t kMinTimedPoints = 100;

    std::vector<double> offsets;
    offsets.reserve(cloud.size());
    for (const auto &point : cloud) {
        if (std::isfinite(point.timestamp) && std::abs(point.timestamp) <= kHeaderToleranceMs) {
            offsets.push_back(point.timestamp);
        }
    }
    // A cloud without a coherent clock must not move the IMU cursor.
    if (offsets.size() < kMinTimedPoints || offsets.size() < cloud.size() * 0.8) {
        return false;
    }
    const size_t tail = offsets.size() / 100;
    auto low = offsets.begin() + tail;
    auto high = offsets.end() - 1 - tail;
    std::nth_element(offsets.begin(), low, offsets.end());
    std::nth_element(low + 1, high, offsets.end());
    if (*high - *low < kMinPointTimeSpanMs) {
        return false;
    }
    const double min_offset = std::max(*low - kTailMarginMs, (last_point_clock_end_ - begin) * 1000.0);
    const double max_offset = *high + kTailMarginMs;

    double first_offset = std::numeric_limits<double>::infinity();
    double last_offset = -std::numeric_limits<double>::infinity();
    auto &points = cloud.points;
    points.erase(std::remove_if(points.begin(), points.end(), [&](const PointType &point) {
        const double offset = point.timestamp;
        if (!std::isfinite(offset) || offset <= min_offset || offset > max_offset ||
            !std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
            return true;
        }
        first_offset = std::min(first_offset, offset);
        last_offset = std::max(last_offset, offset);
        return false;
    }), points.end());
    if (points.size() < kMinTimedPoints || last_offset - first_offset < kMinPointTimeSpanMs) {
        return false;
    }

    end = begin + last_offset / 1000.0;
    if (end <= last_point_clock_end_) {
        return false;
    }
    begin += first_offset / 1000.0;
    for (auto &point : points) {
        point.timestamp -= first_offset;
    }
    cloud.width = points.size();
    last_point_clock_end_ = end;
    return true;
}


void LaserMapping::ProcessPointCloud2(const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    UL lock(mtx_buffer_);
    Timer::Evaluate(
        [&, this]() {
            scan_count_++;
            double timestamp = ToSec(msg->header.stamp);
            if (adaptive_input_ && !options_.is_in_slam_mode_) {
                preprocess_->PointFilterNum() = sampling::Stride(
                    configured_stride_, load_level_, static_cast<size_t>(msg->width) * msg->height);
            }
            static const bool use_point_clock = std::getenv("LF_EXPERIMENT_POINT_CLOCK") != nullptr;
            const bool normalize = use_point_clock && preprocess_->GetLidarType() == LidarType::ROBOSENSE;
            const bool header_regressed = timestamp < (normalize ? previous_raw_header_ : last_timestamp_lidar_);
            previous_raw_header_ = timestamp;
            if (!normalize && header_regressed) {
                if (adaptive_input_ && timestamp > last_timestamp_lidar_ - .05) {
                    CloudPtr late(new PointCloudType);
                    preprocess_->Process(msg, late);
                    const auto before = late->size();
                    double end = 0.;
                    if (delayed_scans_.size() >= 16 || !NormalizeRoboSenseClock(*late, timestamp, end)) {
                        LOG(WARNING) << "Late lidar rejected: no coherent fresh interval or queue full";
                        return;
                    }
                    LOG(INFO) << "Late lidar buffered " << before << " fresh " << late->size()
                              << " span_ms " << (end - timestamp) * 1000.;
                    delayed_scans_.push_back({timestamp, end, late});
                    return;
                }
                LOG(ERROR) << "lidar loop back, dt: " << timestamp - last_timestamp_lidar_;
                return;
            }

            CloudPtr cloud(new PointCloudType());
            preprocess_->Process(msg, cloud);
            if (probe_walls_ && flg_first_scan_ && !near_field_ && !header_regressed) {
                if (startup_.Update(cloud->size(), sampling::ParallelWalls(*cloud))) {
                    walls_.active = startup_.walls >= 2;
                    preprocess_->PointFilterNum() = 3;
                    // Keep the map index fixed. Preserve more scan detail when
                    // support is sparse and opposing walls are not yet established.
                    const float leaf = walls_.active ? .30f : .27f;
                    if (!walls_.active) {
                        // Before the first map insertion, avoid gyro filter phase
                        // lag when only sparse geometry can correct the prediction.
                        p_imu_->SetUseIMUFilter(false);
                        p_imu_->SetClockDeskew(true);
                    }
                    voxel_scan_.setLeafSize(leaf, leaf, leaf);
                    filter_size_map_min_ = .30f;
                    ivox_options_.resolution_ = .30f;
                    ivox_ = std::make_shared<IVoxType>(ivox_options_);
                    preprocess_->Process(msg, cloud);
                    LOG(INFO) << (walls_.active ? "Opposing walls" : "Low scan support")
                              << " confirmed before map insertion, stride=3 scan=" << leaf << " map=0.30";
                }
            }
            double end = 0.0;
            if (normalize) {
                if (!NormalizeRoboSenseClock(*cloud, timestamp, end)) {
                    LOG(WARNING) << "Discard RoboSense scan with inconsistent point time";
                    return;
                }
                if (header_regressed) {
                    LOG(INFO) << "Recovered RoboSense scan using point time";
                }
            }

            if (adaptive_input_ && !normalize && !cloud->empty()) {
                double high = last_point_clock_end_;
                for (const auto &p : *cloud) {
                    if (std::isfinite(p.timestamp) && std::abs(p.timestamp) <= 350.)
                        high = std::max(high, timestamp + p.timestamp * 1e-3);
                }
                last_point_clock_end_ = high;
            }
            LOG(INFO) << "get cloud at " << std::setprecision(14) << timestamp
                      << ", latest imu: " << last_timestamp_imu_;
            lidar_buffer_.push_back(cloud);
            time_buffer_.push_back({timestamp, end});
            last_timestamp_lidar_ = timestamp;
        },
        "Preprocess (Standard)");
}

void LaserMapping::ProcessPointCloud2(const livox_ros_driver2::msg::CustomMsg::SharedPtr &msg) {
    UL lock(mtx_buffer_);
    Timer::Evaluate(
        [&, this]() {
            scan_count_++;
            double timestamp = ToSec(msg->header.stamp);
            if (timestamp < last_timestamp_lidar_) {
                LOG(WARNING) << "Discard out-of-order LiDAR scan, dt: " << timestamp - last_timestamp_lidar_;
                return;
            }

            // LOG(INFO) << "get cloud at " << std::setprecision(14) << timestamp
            //           << ", latest imu: " << last_timestamp_imu_;

            CloudPtr cloud(new PointCloudType());
            preprocess_->Process(msg, cloud);

            lidar_buffer_.push_back(cloud);
            time_buffer_.push_back({timestamp});
            last_timestamp_lidar_ = timestamp;
        },
        "Preprocess (Standard)");
}

void LaserMapping::ProcessPointCloud2(CloudPtr cloud) {
    UL lock(mtx_buffer_);
    Timer::Evaluate(
        [&, this]() {
            scan_count_++;

            double timestamp = math::ToSec(cloud->header.stamp);
            if (timestamp < last_timestamp_lidar_) {
                // Match the raw PointCloud2 path: retaining an older scan can
                // integrate backwards and separate clouds from their time queue.
                LOG(WARNING) << "Discard out-of-order LiDAR scan, dt: " << timestamp - last_timestamp_lidar_;
                return;
            }

            lidar_buffer_.push_back(cloud);
            time_buffer_.push_back({timestamp});
            last_timestamp_lidar_ = timestamp;
        },
        "Preprocess (Standard)");
}

bool LaserMapping::SyncPackages() {
    // A missing/late IMU stream must not retain clouds indefinitely.
    while (lidar_buffer_.size() > 32) {
        lidar_buffer_.pop_front();
        time_buffer_.pop_front();
        lidar_pushed_ = false;
        LOG(ERROR) << "LiDAR synchronization queue overflow: check IMU input and timestamps";
    }
    // Allow two scans of reordering, then advance one real scan at a time.
    // Advance without an IMU group only if the initialized processor supports coasting.
    // Use the same latched decision as Process(), even if the environment later changes.
    const bool pending_gap = lidar_buffer_.size() >= 3 && adaptive_input_ && skip_lidar_num_ >= 2 &&
                             p_imu_->IsIMUInited() && !flg_first_scan_ && p_imu_->GapCoastEnabled();
    if (lidar_buffer_.empty() || (!pending_gap && imu_buffer_.empty())) {
        return false;
    }

    /*** push a lidar scan ***/
    if (!lidar_pushed_) {
        measures_.scan_ = lidar_buffer_.front();
        const auto timing = time_buffer_.front();
        measures_.lidar_begin_time_ = timing.begin;

        if (timing.end > timing.begin) {
            lidar_end_time_ = timing.end;
            ++scan_num_;
            lidar_mean_scantime_ += (timing.end - timing.begin - lidar_mean_scantime_) / scan_num_;
        } else {
            if (measures_.scan_->points.size() <= 1) {
                LOG(WARNING) << "Too few input point cloud!";
                lidar_end_time_ = measures_.lidar_begin_time_ + lidar_mean_scantime_;
            } else if (measures_.scan_->points.back().timestamp / double(1000) < 0.5 * lidar_mean_scantime_) {
                lidar_end_time_ = measures_.lidar_begin_time_ + lidar_mean_scantime_;
            } else {
                scan_num_++;
                lidar_end_time_ = measures_.lidar_begin_time_ + measures_.scan_->points.back().timestamp / double(1000);
                lidar_mean_scantime_ +=
                    (measures_.scan_->points.back().timestamp / double(1000) - lidar_mean_scantime_) / scan_num_;
            }
        }

        lo::lidar_time_interval = lidar_mean_scantime_;

        measures_.lidar_end_time_ = lidar_end_time_;
        lidar_pushed_ = true;
    }

    measures_.imu_covers_end_ = !imu_buffer_.empty() && last_timestamp_imu_ >= lidar_end_time_;
    if (!measures_.imu_covers_end_) {
        const double age = lidar_end_time_ - last_timestamp_imu_;
        const double step = lidar_end_time_ - last_sync_end_;
        // A short tail normally waits for a reordered IMU packet. The gap
        // at the queue head cannot grow while IMU is silent, so use the
        // newest lidar timestamp as a second clock. Do not waive the step,
        // initialization or maximum outage limits.
        const bool stalled = age > 0. && last_timestamp_lidar_ - lidar_end_time_ >= .25;
        if (!(pending_gap && (age > .025 || stalled) && age <= 5. && step > 0. && step <= .25)) {
            return false;
        }
        LOG(WARNING) << "Coasting pending scan on IMU timeout, age_s " << age;
    }

    if (adaptive_input_) {
        if (!std::isfinite(lidar_end_time_) || lidar_end_time_ <= last_sync_end_) {
            lidar_buffer_.pop_front();
            time_buffer_.pop_front();
            lidar_pushed_ = false;
            LOG(WARNING) << "Skipped lidar without a forward integration interval";
            return false;
        }
        last_sync_end_ = lidar_end_time_;
    }
    /*** push imu_ data, and pop from imu_ buffer ***/
    double imu_time = imu_buffer_.empty() ? lidar_end_time_ : imu_buffer_.front()->timestamp;
    measures_.imu_.clear();
    while ((!imu_buffer_.empty()) && (imu_time < lidar_end_time_)) {
        imu_time = imu_buffer_.front()->timestamp;
        if (imu_time > lidar_end_time_) {
            break;
        }

        measures_.imu_.push_back(imu_buffer_.front());

        imu_buffer_.pop_front();
    }

    lidar_buffer_.pop_front();
    time_buffer_.pop_front();
    lidar_pushed_ = false;

    // LOG(INFO) << "sync: " << std::setprecision(14) << measures_.lidar_begin_time_ << ", " <<
    // measures_.lidar_end_time_;

    return true;
}

void LaserMapping::MapIncremental(IVoxType *scratch) {
    // Sequential pass. Reuse bounded scratch per calling thread, also
    // clearing on entry in case an earlier insertion was interrupted.
    thread_local PointVector points_to_add, point_no_need_downsample;
    points_to_add.clear();
    point_no_need_downsample.clear();

    size_t cur_pts = scan_down_body_->size();
    points_to_add.reserve(cur_pts);
    point_no_need_downsample.reserve(cur_pts);

    const boost::counting_iterator<size_t> indices(0);
    std::for_each(indices, indices + cur_pts, [&](const size_t &i) {
        /* transform to world frame */
        PointBodyToWorld(scan_down_body_->points[i], scan_down_world_->points[i]);

        /* decide if need add to map */
        PointType &point_world = scan_down_world_->points[i];
        if (!nearest_points_[i].empty() && flg_EKF_inited_) {
            const PointVector &points_near = nearest_points_[i];

            Eigen::Vector3f center =
                ((point_world.getVector3fMap() / filter_size_map_min_).array().floor() + 0.5) * filter_size_map_min_;

            Eigen::Vector3f dis_2_center = points_near[0].getVector3fMap() - center;

            if (fabs(dis_2_center.x()) > 0.5 * filter_size_map_min_ &&
                fabs(dis_2_center.y()) > 0.5 * filter_size_map_min_ &&
                fabs(dis_2_center.z()) > 0.5 * filter_size_map_min_) {
                point_no_need_downsample.emplace_back(point_world);
                return;
            }

            bool need_add = true;
            float dist = math::calc_dist(point_world.getVector3fMap(), center);
            if (points_near.size() >= fasterlio::NUM_MATCH_POINTS) {
                for (int readd_i = 0; readd_i < fasterlio::NUM_MATCH_POINTS; readd_i++) {
                    if (math::calc_dist(points_near[readd_i].getVector3fMap(), center) < dist + 1e-6) {
                        need_add = false;
                        break;
                    }
                }
            }

            if (need_add) {
                points_to_add.emplace_back(point_world);
            }
        } else {
            points_to_add.emplace_back(point_world);
        }
    });

    Timer::Evaluate(
        [&, this]() {
            if (!scratch && QuarantinedLayer()) {
                QuarantinedLayer()->FollowTrusted(points_to_add);
                QuarantinedLayer()->FollowTrusted(point_no_need_downsample);
            }
            auto *const grid = scratch ? scratch : (RecoveryLayer() ? RecoveryLayer() : ivox_.get());
            auto *const parent = grid != ivox_.get() ? ivox_.get() : nullptr;
            grid->AddPoints(points_to_add, parent);
            grid->AddPoints(point_no_need_downsample, parent);
        },
        "    IVox Add Points");
    for (auto *buffer : {&points_to_add, &point_no_need_downsample}) {
        buffer->clear();
        if (buffer->capacity() > 8192) PointVector{}.swap(*buffer);
    }
}

/**
 * Lidar point cloud registration
 * will be called by the eskf custom observation model
 * compute point-to-plane residual here
 * @param s kf state
 * @param ekfom_data H matrix
 */
double LaserMapping::SupportScore(const std::vector<Vec3f> &rays, const Vec3f &origin,
                                  const Mat3f &rotation, size_t split, float radius_sq, IVoxType *fixed) const {
    double sum = 0.;
    for (size_t k = split; k < rays.size(); k += 2) {
        PointType pt{};
        pt.getVector3fMap() = rotation * rays[k] + origin;
        const float d = (fixed ? fixed : ivox_.get())->CappedSquaredDistance(
            pt, radius_sq, fixed && fixed == QuarantinedLayer() ? ivox_.get() : nullptr);
        sum += std::max(0.f, 1.f - d / radius_sq);
    }
    return sum;
}

// Quarantining a scan must not lengthen the velocity chords used during
// the next outage. Keep a bounded trace in the current odometry frame.
// Sampling is independent of the durable graph after the startup chords.
void LaserMapping::UpdateMotion(bool jumped) {
    if (jumped) {
        motion_.clear();  // never differentiate across the change of frame
        motion_.emplace_back(state_point_, p_imu_->TotalCoastSeconds());
        return;
    }
    if (recovery_.samples || !last_kf_) return;
    if (motion_.empty() || (all_keyframes_.size() <= 4 && motion_.back().timestamp_ <= last_kf_->GetState().timestamp_)) {
        motion_.clear();
        const auto begin = all_keyframes_.size() > 224 ? all_keyframes_.size() - 224 : 0;
        for (size_t i = begin; i < all_keyframes_.size(); ++i) {
            const auto &k = all_keyframes_[i];
            motion_.emplace_back(k->GetState(), k->imu_coast_seconds_);
        }
        return;
    }
    const auto &ref = motion_.back();
    const double travel = (ref.pos_ - state_point_.pos_).norm();
    const double angle = (ref.rot_.inverse() * state_point_.rot_).log().norm();
    const double elapsed = state_point_.timestamp_ - ref.timestamp_;
    const bool weak = (startup_.sparse >= 2 || startup_.walls >= 2) && !near_field_;
    if (travel > options_.kf_dis_th_ || angle > options_.kf_angle_th_ ||
        (weak && sampling::TurningChord(travel, angle)) ||
        (near_field_ && elapsed >= .49 && (travel > .05 || angle > .04))) {
        motion_.emplace_back(state_point_, p_imu_->TotalCoastSeconds());
        if (motion_.size() > 224) motion_.pop_front();
    }
}

// Hold durable writes while testing a frozen submap. The rolling map
// remains available for tracking. It cannot vote on the correction.
LaserMapping::HistoryEvidence LaserMapping::CompareHistory(const NavState &state, const SE3 &center,
                                                           double cutoff, double radius, const SE3 &fallback) {
    const int cur_pts = static_cast<int>(scan_down_body_->size());
    auto bounded = ivox_options_;
    bounded.capacity_ = 16000;
    IVoxType reference(bounded);
    PointVector support;
    support.reserve(15360);
    int views = 0;
    const SE3 pose = state.GetPose();
    const Vec3f origin = center.translation().cast<float>();
    for (auto it=std::make_reverse_iterator(all_keyframes_.begin() + HistorySize()); it!=all_keyframes_.rend() && views<5; ++it) {
        const auto &view = *it;
        const auto &past = view->GetState();
        if (past.timestamp_ >= cutoff) continue;
        const auto scan=view->GetCloud();
        if (!scan || scan->empty()) continue;
        const SE3 base = view->GetLIOPose() * SE3(past.offset_R_lidar_, past.offset_t_lidar_);
        const Mat3f rot = base.so3().matrix().cast<float>();
        const Vec3f center = base.translation().cast<float>();
        for (size_t i=0; i<scan->size(); i+=(scan->size()+3071)/3072) {
            PointType pt=scan->points[i];
            pt.getVector3fMap() = rot * scan->points[i].getVector3fMap() + center;
            if (pt.getVector3fMap().allFinite()) support.push_back(pt);
        }
        ++views;
    }
    reference.AddPoints(support);
    std::vector<Vec3f> rays;
    const Mat3f R=state.offset_R_lidar_.matrix().cast<float>();
    const Vec3f t=state.offset_t_lidar_.cast<float>();
    for (int i=0; i<cur_pts; i+=(cur_pts+511)/512) {
        Vec3f ray=R * scan_down_body_->points[i].getVector3fMap()+t;
        if (ray.squaredNorm()>=1.f && ray.squaredNorm()<=400.f) rays.push_back(ray);
    }
    auto score = [&](const SE3 &trial, size_t split) {
        const Vec3f p=trial.translation().cast<float>();
        const Mat3f rot=trial.so3().matrix().cast<float>();
        return PairedReferenceScore(rays, p, rot, split, .09f, .36f, reference);
    };
    SE3 other = fallback;
    if (radius > 0.) {
        HistoryMatch seed;
        for (const auto &pt : support) seed.Add(pt.getVector3fMap()-origin);
        other=seed.Search(rays,center,radius,score);
    }
    const double even=score(other,0), odd=score(other,1);
    const double a=score(pose,0), b=score(pose,1);
    return {other, std::min(a,b), std::min(even,odd), std::min(even-a,odd-b), rays.size()>=120 && views>=3};
}

// Score an archived scan in its own lidar frame. Pair each proposal with
// disjoint held-out rays. Bound both memory and the number of points read.
double LaserMapping::ViewSupport(const Keyframe::Ptr &view, const SE3 &relative) const {
    const auto cloud = view->GetCloud();
    if (!cloud || cloud->size() < 300 || scan_down_body_->size() < 300) return 0.;
    auto opts = ivox_options_;
    opts.capacity_ = 20000;
    IVoxType reference(opts);
    PointVector buffer;
    buffer.reserve(std::min<size_t>(cloud->size(),20000));
    for (size_t i=0; i<cloud->size(); i+=(cloud->size()+19999)/20000) {
        if (cloud->points[i].getVector3fMap().allFinite()) buffer.push_back(cloud->points[i]);
    }
    reference.AddPoints(buffer);
    // A query near the frontier may only see the very edge of the
    // anchor. Accumulate older views in the anchor LiDAR frame. Never
    // extend the time range towards the lost scan or the pending buffer.
    const size_t index = view->GetID();
    if (relative.translation().squaredNorm() > 25. && index < all_keyframes_.size() &&
        view == all_keyframes_[index] && witness_.Active()) {
        const auto &state = view->GetState();
        const SE3 anchor = view->GetLIOPose() * SE3(state.offset_R_lidar_,state.offset_t_lidar_);

        for (size_t j=1; j<=4 && j<=index; ++j) {
            const auto &other = all_keyframes_[index-j];
            const auto &old = other->GetState();
            if (old.timestamp_ >= state.timestamp_ || state.timestamp_-old.timestamp_ > 6.) continue;
            const auto past = other->GetCloud();
            if (!past || past->size() < 300) continue;
            const SE3 tf = anchor.inverse() * other->GetLIOPose() * SE3(old.offset_R_lidar_,old.offset_t_lidar_);
            const Mat3f r = tf.so3().matrix().cast<float>();
            const Vec3f t = tf.translation().cast<float>();
            buffer.clear();
            for (size_t k=0; k<past->size(); k+=(past->size()+7999)/8000) {
                auto point = past->points[k];
                const Vec3f p = r*point.getVector3fMap()+t;
                if (p.allFinite()) {
                    point.getVector3fMap()=p;
                    buffer.push_back(point);
                }
            }
            reference.AddPoints(buffer);
        }
    }
    std::vector<Vec3f> rays;
    rays.reserve(768);
    const size_t count = scan_down_body_->size();
    for (size_t i=0; i<count; i+=(count+767)/768) {
        const Vec3f q = scan_down_body_->points[i].getVector3fMap();
        if (q.squaredNorm()>4.f && q.squaredNorm()<625.f) rays.push_back(q);
    }
    if (rays.size()<240) return 0.;
    const Vec3f origin=relative.translation().cast<float>();
    const Mat3f rot=relative.so3().matrix().cast<float>();
    double fit=1.;
    for (size_t split=0; split<2; ++split) {
        const double sum=SupportScore(rays,origin,rot,split,.0625f,&reference);
        const double n=(rays.size()+1-split)/2;
        double value=sum/n;
        if (origin.squaredNorm()>25.f && witness_.Active()) {
            // A partial view should cover the surfaces that are still visible.
            // Keep absolute support in the product and cap the coverage gain.
            const double visible=SupportScore(rays,origin,rot,split,.36f,&reference)/n;
            value/=std::sqrt(std::clamp(visible,.25,1.));
        }
        fit=std::min(fit,value);
    }
    return fit;
}

// A collapsed local fit calls for retrieval independent of the predicted
// position and heading. Use the inertial vertical, then check against the
// original 3-D measurements with both sensor offsets. No proposal writes
// the map. A later scan must reproduce its correction before reseeding.
bool LaserMapping::ReacquireView(const NavState &previous) {
    if (!witness_.Active() || witness_.probation || witness_.wins) return false;
    if (witness_.candidate >= int(HistorySize()) &&
        (!witness_.weak || pending_scans_.empty())) witness_.candidate = -1;
    if (witness_.weak >= 2 || (witness_.weak && lidar_end_time_ == witness_.since) ||
        (witness_.candidate >= 0 && witness_.weak)) {
        const auto start = std::chrono::steady_clock::now();
        auto state = kf_.GetX();
        const SE3 sensor(state.offset_R_lidar_, state.offset_t_lidar_);
        const double elapsed = lidar_end_time_ - witness_.candidate_time;
        const int pending = witness_.candidate;
        const int archived = int(HistorySize());
        const int count = archived + int(!RecoveryLayer() && !pending_scans_.empty());
        // The last verified intermediate scan is frozen during a hold. It can
        // compete with the archive but must never become a pose graph index.
        auto view_at = [&](int id) {
            return id == archived ? pending_scans_.back() : all_keyframes_.at(id);
        };
        auto check = [&](int id, const SE3 &pose) {
            const auto view = view_at(id);
            const auto &past = view->GetState();
            const auto target = view->GetLIOPose() * SE3(past.offset_R_lidar_, past.offset_t_lidar_);
            return ViewSupport(view, target.inverse() * pose * sensor);
        };
        auto local_check = [&](const SE3 &pose) {
            const SE3 tf = pose * sensor;
            const Vec3f pos = tf.translation().cast<float>();
            const Mat3f rot = tf.so3().matrix().cast<float>();
            place165::Points support;
            for (size_t i=0; i<scan_down_body_->size(); i+=(scan_down_body_->size()+767)/768) {
                const Vec3f q = scan_down_body_->points[i].getVector3fMap();
                if (q.squaredNorm()>4.f && q.squaredNorm()<625.f) support.push_back(q);
            }
            if (support.size()<180) return 0.;
            double score=1.;
            for (int i=0; i<2; ++i)
                score=std::min(score, SupportScore(support,pos,rot,i,.16f)/((support.size()+1-i)/2));
            return score;
        };
        int id = -1;
        double fit = 0., rival = 0., evidence = 0., local = 0.;
        auto combine = [](double view, double map) {
            return view > .12 && map > .49 ? std::max(view, .7*map+.3*view) : view;
        };
        SE3 pose;
        if (pending >= 0 && elapsed > 0. && elapsed <= .36) {
            id = pending;
            pose = witness_.correction * state.GetPose();
            fit = check(id, pose);
            local = local_check(pose);
            if (fit < .16 && local < .58) fit = 0.;
        } else {
            witness_.candidate = -1;
            if (witness_.candidate_time >= witness_.since && elapsed < .95) return false;
            witness_.candidate_time = lidar_end_time_;
            auto sample = [](const auto &cloud, const SE3 &transform, size_t limit, place165::Points &out) {
                if (!cloud || cloud->size() < 300) return;
                const Mat3f rot = transform.so3().matrix().template cast<float>();
                const Vec3f off = transform.translation().template cast<float>();
                const size_t n = std::min(limit, cloud->size());
                out.reserve(n);
                for (size_t k=0; k<n; ++k) {
                    Vec3f p = rot * cloud->points[k*cloud->size()/n].getVector3fMap() + off;
                    if (p.allFinite()) out.push_back(p);
                }
            };
            place165::Points rays;
            sample(scan_down_body_, SE3(state.rot_,Vec3d::Zero()) * sensor, 1024, rays);
            auto fetch = [&](int i, size_t limit, place165::Points &out) {
                const auto view = view_at(i);
                const auto &past = view->GetState();
                if (past.timestamp_ >= witness_.since) return;
                const SE3 level(view->GetLIOPose().so3(), Vec3d::Zero());
                sample(view->GetCloud(), level * SE3(past.offset_R_lidar_,past.offset_t_lidar_), limit, out);
            };
            place165::Peak seed;
            if (count > 0) {
                const auto last = view_at(count-1);
                const auto &past = last->GetState();
                const double dt = lidar_end_time_ - past.timestamp_;
                if (dt > 0 && dt < .8 && past.timestamp_ < witness_.since) {
                    seed.id = count-1;
                    seed.offset = (dt*past.vel_).cast<float>();
                    const auto dr = (last->GetLIOPose().so3()*state.rot_.inverse()).matrix();
                    seed.yaw = std::atan2(-dr(0,1),dr(0,0));
                    seed.tilt.x() = std::atan2(-dr(1,2),dr(2,2));
                    seed.tilt.y() = std::asin(std::clamp(dr(0,2),-1.,1.));
                }
            }
            auto peaks = place165::Search(rays, count, fetch, seed.id < 0 ? nullptr : &seed);
            if (seed.id < 0) {
                auto centre = [&](int id) -> Vec3f {
                    return view_at(id)->GetLIOPose().translation().cast<float>();
                };
                place165::RefineNeighbourhood(rays, archived, fetch, centre, peaks);
                place165::SearchSubmaps(rays, archived, fetch, centre, peaks);
            }
            auto refine_map = [&](const place165::Points &train, const Vec3f &base,
                                  place165::Peak &peak, int turns) {
                IVoxType::ScoreCache lookup(*ivox_);
                double best = 0.;
                auto test = [&](place165::Peak p) {
                    const Mat3f rot = p.Rotation();
                    double score = 0.;
                    for (size_t i=0;i<train.size();i+=2)
                        score += .16f-lookup.Distance(rot*train[i]+base+p.offset,.16f);
                    if (score>best) { best=score; peak=p; }
                };
                test(peak);
                for (float step : {.2f,.1f,.05f}) {
                    const auto centre = peak;
                    for (int i=-1;i<=1;++i)
                        for (int j=-1;j<=1;++j)
                            for (int k=-1;k<=1;++k) {
                                auto trial = centre;
                                trial.offset += step*Vec3f(i,j,k);
                                test(trial);
                            }
                    const auto fixed = peak;
                    for (int i=-turns; i<=turns; ++i) {
                        if (!i) continue;
                        auto trial = fixed;
                        trial.yaw += i*step*.125f;
                        test(trial);
                    }
                }
            };
            // Weak polar overlap at a corner can put all of the headings in
            // the wrong basin. Use a bounded snapshot of committed cells,
            // independent of the live pose, for one additional proposal.
            // Only its keyframe support competes with the archive scores.
            if (seed.id < 0 && !peaks.empty() && peaks.front().support < .46f &&
                std::any_of(peaks.begin(), peaks.end(), [&](const auto &p) {
                    return p.id == count-1 && (p.rank < .30f || p.support < .36f);
                })) {
                const Vec3f base = view_at(count-1)->GetLIOPose().translation().cast<float>();
                place165::Points cloud, train, check_rays;
                ivox_->RecentSamples(base,cloud);
                place165::Split(rays,train,check_rays);
                place165::Field field;
                field.Build(cloud);
                auto wide = field.Sweep(train,count-1);
                if (wide.id >= 0) {
                    field.Align(train,wide);
                    // Remove quantisation bias before the held-out test.
                    // Only train on half of the rays, against actual points.
                    refine_map(train,base,wide,1);
                    cloud.clear();
                    fetch(wide.id,6144,cloud);
                    field.Build(cloud);
                    wide.support=field.Score(check_rays,wide);
                    peaks.insert(std::upper_bound(peaks.begin(), peaks.end(), wide,
                        [](const auto &a, const auto &b){return a.support > b.support;}),wide);
                }
            }
            // Verify a likely place in the denser local map as well. Only
            // use the training split for this search. Keep the original
            // hypotheses in contention, including the runner-up location.
            if (!peaks.empty() && peaks.front().support < .4f) {
                auto high = std::max_element(peaks.begin(), peaks.end(),
                    [](const auto &a,const auto &b){return a.rank < b.rank;});
                auto probe = *high;
                const Mat3f R = probe.Rotation();
                const Vec3f base = view_at(probe.id)->GetLIOPose().translation().cast<float>();
                place165::Points train;
                for (int i=0; i<640 && i<int(rays.size()); i+=2) {
                    const auto &q = rays[i*rays.size()/std::min<size_t>(640,rays.size())];
                    if (q.squaredNorm()>4.f && q.squaredNorm()<324.f) train.push_back(R*q+base);
                }
                IVoxType::ScoreCache lookup(*ivox_);
                double best = 0.;
                auto test = [&](const Vec3f &p) {
                    double sum=0.;
                    for (const auto& q : train) sum+=std::max(0.f,1.f-lookup.Distance(q+p,.16f)/.16f);
                    if (sum>best) { best=sum; probe.offset=p; }
                };
                for (int i=-5;i<=5;++i)
                    for (int j=-5;j<=5;++j) test(.4f*Vec3f(i,j,0));
                for (float step : {.2f,.1f,.05f}) {
                    const auto centre = probe.offset;
                    for (int i=-1;i<=1;++i)
                        for (int j=-1;j<=1;++j)
                            for (int k=-1;k<=1;++k) test(centre+step*Vec3f(i,j,k));
                }
                if ((probe.offset-high->offset).norm()>.05f) {
                    place165::Points cloud, check_rays;
                    fetch(probe.id, 6144, cloud);
                    place165::Field field;
                    field.Build(cloud);
                    for (int i=1; i<640 && i<int(rays.size()); i+=2) {
                        const auto &q = rays[i*rays.size()/std::min<size_t>(640,rays.size())];
                        if (q.squaredNorm()>4.f && q.squaredNorm()<324.f) check_rays.push_back(q);
                    }
                    probe.support = field.Score(check_rays, probe);
                    peaks.insert(std::upper_bound(peaks.begin(), peaks.end(), probe,
                        [](const auto &a, const auto &b){return a.support > b.support;}),probe);
                }
            }
            auto world = [&](const place165::Peak &p) {
                return SE3(Sophus::SO3d(Eigen::Quaterniond(p.Rotation().cast<double>()).normalized()) * state.rot_,
                           view_at(p.id)->GetLIOPose().translation() + p.offset.cast<double>());
            };
            if (!peaks.empty() || (seed.id < 0 && archived >= 4)) {
                // A repeated facade can pass multiple local refinements. Check
                // weak matches against the last observable, committed motion,
                // never the failed pose. Strong archive matches may still relocalize
                // after transport. Do not extrapolate a stale speed indefinitely.
                int end = -1;
                if (seed.id < 0 && archived >= 4) {
                    place165::Points sample_points;
                    for (int i = archived - 1; i >= std::max(2, archived-24); --i) {
                        fetch(i,64,sample_points);
                        if (!sample_points.empty()) { end = i; break; }
                    }
                }
                auto at = [&](int i) { return view_at(i)->GetState().timestamp_; };
                const double dt = end >= 0 ? lidar_end_time_-at(end) : 0.;
                auto reachable = [&](const SE3 &trial, double support) {
                    if (end < 0 || dt <= 0. || dt >= 25. || support >= .50) return true;
                    const auto &anchor = view_at(end);
                    const double speed = std::max(3.5, 1.5 * anchor->GetState().vel_.norm() + 1.);
                    return (trial.translation()-anchor->GetLIOPose().translation()).norm() <= 2. + speed*dt;
                };
                std::vector<std::pair<SE3,double>> scores;
                for (const auto &peak : peaks) {
                    if (peak.support < .20 || peak.support < peaks.front().support - .18f) break;
                    const SE3 trial = world(peak);
                    const double v = check(peak.id, trial);
                    if (!reachable(trial,v)) continue;
                    const double m = v > .12 ? local_check(trial) : 0.;
                    const double score = combine(v, m);
                    scores.emplace_back(trial, score);
                    if (score > combine(fit,local) && peak.support >= .22) {
                        pose=trial; id=peak.id; evidence=peak.support; fit=v; local=m;
                    }
                }
                // When the query has moved past the archive, predict just the
                // centres of at most two bounded sweeps from past motion.
                // Do not trust the current translation or yaw. A new hypothesis
                // must still compete with remote places and pass temporal checks.
                auto try_frontier = [&]() {
                    if (end < 0 || (!peaks.empty() && peaks.front().support >= .46f)) return;
                    const double span = at(end)-at(end-2);
                    if (!(dt > .8 && dt < 10. && span > .1 && span < 7.)) return;
                    const auto &last = view_at(end)->GetLIOPose();
                    const Vec3f base = last.translation().cast<float>();
                    Vec3f shift = ((last.translation()-view_at(end-2)->GetLIOPose().translation())
                                   * (dt/span)).cast<float>();
                    if (shift.norm()>10.f) shift *= .86f;
                    if (!shift.allFinite() || shift.norm() >= 19.f) return;
                    place165::Points cloud, train, hold;
                    place165::Split(rays,train,hold);
                    if (train.size() < 64 || hold.size() < 64) return;
                    auto consider = [&](const Vec3f& offset) {
                        cloud.clear();
                        ivox_->RecentSamples(base+offset,cloud);
                        place165::Field field;
                        field.Build(cloud);
                        auto p = field.Sweep(train,end);
                        if (p.id < 0) return;
                        field.Align(train,p);
                        p.offset += offset;
                        refine_map(train,base,p,2);
                        auto probe = p;
                        probe.offset -= offset;
                        const double h = field.Score(hold,probe);
                        const SE3 trial = world(p);
                        const double v = check(end,trial);
                        if (!reachable(trial,v)) return;
                        const double m = local_check(trial);
                        const double joint = combine(v,m);
                        scores.emplace_back(trial,joint);
                        if (h > .35 && joint > combine(fit,local)) {
                            pose=trial; id=end; evidence=h; fit=v; local=m;
                        }
                    };
                    consider(shift);
                    if (evidence < .45 && shift.norm() > 2.f && shift.norm() < 9.f) {
                        const Vec3f fast = view_at(end)->GetState().vel_.cast<float>() * float(dt);
                        if ((fast-shift).norm() > 1.5f && fast.norm() < 15.f)
                            consider(fast);
                        else
                            consider(1.6f * shift);
                    }
                };
                try_frontier();
                if (id >= 0) {
                    for (const auto &other : scores) {
                        const SE3 delta = pose.inverse() * other.first;
                        if (delta.translation().norm() >= .55 || delta.so3().log().norm() >= .10)
                            rival = std::max(rival, other.second);
                    }
                    const SE3 delta = state.GetPose().inverse() * pose;
                    if (delta.translation().norm() < 2.6 && delta.so3().log().norm() < .2) id = -1;
                }
            }
        }
        // A departing scan can see little of the original keyframe. It may
        // confirm an existing hypothesis only with strong map agreement.
        const bool departing = id >= 0 && pending == id && elapsed > 0. && elapsed <= .36 &&
            witness_.candidate_score > .55 && local > .65 && fit > .055;
        const double joint = departing ? std::max(fit,.7*local+.3*fit) : combine(fit,local);
        const bool accepted = witness_.ConfirmView(id,lidar_end_time_,joint,rival,.36);
        if (witness_.candidate >= 0) witness_.correction = pose * state.GetPose().inverse();
        LOG(INFO) << "GapPlace " << std::setprecision(16) << lidar_end_time_ << " " << id << " "
                  << std::setprecision(5) << evidence << " " << fit << " " << rival << " " << accepted << " "
                  << std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count()
                  << " " << local << " " << archived;
        if (!accepted) return false;
        state.vel_ = (pose.so3()*state.rot_.inverse()) * state.vel_;
        state.rot_ = pose.so3();
        state.pos_ = pose.translation();
        kf_.ChangeX(state);
        return true;
    }
    if (measures_.imu_.size()<8) return false;
    int samples=0;
    for (const auto &m: measures_.imu_) {
        if (!m || m->timestamp < lidar_end_time_-.13 || m->timestamp > lidar_end_time_+.002) continue;
        if (!(m->angular_velocity.norm()<.025 && std::abs(m->linear_acceleration.norm()-9.81)<.12))
            return false;
        ++samples;
    }
    if (samples<8) return false;
    int best=-1, checked=0;
    double score=0., rival=0.;
    std::vector<std::pair<int,double>> matches;
    for (int i=0; i<int(HistorySize()) && checked<12; ++i) {
        const auto& view=all_keyframes_[i];
        const auto& past=view->GetState();
        if (past.timestamp_ > witness_.since-10. || past.vel_.norm()>.2 ||
            (past.pos_-previous.pos_).norm()>6. ||
            (past.rot_.inverse()*Vec3d::UnitZ()-previous.rot_.inverse()*Vec3d::UnitZ()).norm()>.16) continue;
        ++checked;
        const double fit=ViewSupport(view, SE3());
        matches.emplace_back(i,fit);
        if (fit>score) { score=fit; best=i; }
    }
    if (best<0) return false;
    // On revisits, two near-identical views of the same place can trade
    // rank. Re-score the *original* proposal on this scan. Do not transfer
    // votes or use the better score of a different keyframe.
    const int pending=witness_.candidate;
    if (pending>=0 && best!=pending && lidar_end_time_>witness_.candidate_time &&
        lidar_end_time_-witness_.candidate_time<=.25) {
        for (const auto &item: matches) {
            if (item.first!=pending || !(item.second>.42 && score-item.second<.05)) continue;
            const SE3 delta=all_keyframes_[pending]->GetLIOPose().inverse()*all_keyframes_[best]->GetLIOPose();
            if (delta.translation().norm()<.15 && delta.so3().log().norm()<.035) {
                LOG(INFO) << "View retained " << std::setprecision(16) << lidar_end_time_
                          << " index " << pending << " fit " << item.second
                          << " alternate " << best << " fit " << score;
                best=pending;
                score=item.second;
            }
            break;
        }
    }
    const SE3 pose=all_keyframes_[best]->GetLIOPose();
    for (const auto &item: matches) {
        const SE3 diff=pose.inverse()*all_keyframes_[item.first]->GetLIOPose();
        if (diff.translation().norm()>.5 || diff.so3().log().norm()>.10)
            rival=std::max(rival,item.second);
    }
    const bool accepted=witness_.ConfirmView(best,lidar_end_time_,score,rival);
    if (witness_.candidate>=0) witness_.correction = pose * kf_.GetX().GetPose().inverse();
    LOG(INFO) << "View vote " << std::setprecision(16) << lidar_end_time_
              << " index " << best << " fit " << score << " rival " << rival << " applied " << accepted;
    if (!accepted) return false;
    auto seed=kf_.GetX();
    seed.rot_=pose.so3();
    seed.pos_=pose.translation();
    seed.vel_.setZero();
    kf_.ChangeX(seed);
    return true;
}

// Recover a bounded horizontal displacement only when the independent
// velocity extrapolation and old scan geometry agree. Preserve the vertical
// prior and inertial state. A weak or ambiguous match leaves the filter alone.
bool LaserMapping::ReacquireTranslation(const NavState &previous, double span) {
    auto prior = kf_.GetX();
    Vec3d trace = previous.pos_ + previous.vel_ * span;
    trace.z() = prior.pos_.z();
    const double conflict = (trace-prior.pos_).norm();
    if (!(conflict > .9 && conflict < 3.)) return false;
    const SE3 anchor(prior.rot_,trace);
    const auto fit = CompareHistory(prior, anchor, lidar_end_time_, 2.6, anchor);
    const double step = (fit.trial.translation()-prior.pos_).norm();
    const double discrepancy = (fit.trial.translation()-trace).norm();
    const bool accept = fit.enough && fit.gain > .045 && fit.score > .21 &&
                        step > .65 && step < 3. && discrepancy < .7;
    LOG(INFO) << "History relocalization " << std::setprecision(16) << lidar_end_time_
              << " conflict " << conflict << " gain " << fit.gain << " support " << fit.score
              << " discrepancy " << discrepancy << " distance " << step << " applied " << accept;
    if (!accept) return false;
    prior.pos_=fit.trial.translation();
    prior.rot_=fit.trial.so3();
    kf_.ChangeX(prior);
    return true;
}

bool LaserMapping::CheckHistory(double silence, double match_fraction, bool &history_jump) {
    if (witness_.since == lidar_end_time_) {
        if (match_fraction < .12 && !witness_.probation && scan_down_body_->size() >= 300)
            ReacquireView(state_point_);
        LOG(WARNING) << "History hold " << std::setprecision(16) << lidar_end_time_
                     << " gap " << silence << " coverage " << match_fraction;
    }
    recovery_ = {};
    const bool propose = match_fraction >= .12 && !witness_.wins && witness_.candidate < 0 && lidar_end_time_ >= witness_.search_after &&
                         (witness_.since == lidar_end_time_ || match_fraction < .66);
    bool independent = false, corrected = false;
    if (witness_.anchor >= 0) {
        // Use the actual post-update lidar pose, including extrinsics. The
        // pre-gap tail can face away from this view and is not a witness.
        const auto view = witness_.anchor == int(HistorySize()) && !pending_scans_.empty()
                          ? pending_scans_.back() : all_keyframes_.at(witness_.anchor);
        const auto &past=view->GetState();
        const SE3 target=view->GetLIOPose()*SE3(past.offset_R_lidar_,past.offset_t_lidar_);
        const SE3 live=state_point_.GetPose()*SE3(state_point_.offset_R_lidar_,state_point_.offset_t_lidar_);
        const double support=ViewSupport(view,target.inverse()*live);
        independent=support>.32 || (support>.10 && match_fraction>.62);
        LOG(INFO) << "View verify " << std::setprecision(16) << lidar_end_time_ << " fit " << support << " match " << match_fraction;
    } else if (propose || witness_.wins || witness_.probation || witness_.requires_history) {
        const SE3 pose = state_point_.GetPose();
        const auto fit = CompareHistory(state_point_, pose, witness_.since,
            propose ? std::clamp(silence*2.+.8,2.,3.1) : 0., witness_.wins ? witness_.correction * pose : pose);
        if (propose) witness_.search_after=lidar_end_time_+.8;
        const SE3 &other = fit.trial;
        independent = fit.enough && fit.live > .21 &&
                      (match_fraction >= .50 || (match_fraction >= .4 && fit.live >= .24));
        const double gain=fit.gain;
        const double distance=(other.translation()-pose.translation()).norm();
        const double angle=(other.so3()*pose.so3().inverse()).log().norm();
        const int step = witness_.wins;
        const bool accepted = witness_.Vote(pose, other, fit.enough, fit.score, gain);
        LOG(INFO) << "History vote " << std::setprecision(16) << lidar_end_time_ << " step " << step
                  << " gain " << gain << " score " << fit.score << " distance " << distance
                  << " angle " << angle << " live " << fit.live << " pass " << (accepted || witness_.wins > 0);
        if (accepted) {
            corrected=history_jump=true;
            // A three-scan correction retains the existing write hold.
            state_point_.rot_=other.so3();
            state_point_.pos_=other.translation();
            state_point_.vel_=witness_.correction.so3()*state_point_.vel_;
            kf_.ChangeX(state_point_);
            euler_cur_=state_point_.rot_;
            pos_lidar_=state_point_.pos_+state_point_.rot_*state_point_.offset_t_lidar_;
            LOG(WARNING) << "History recovered " << std::setprecision(16) << lidar_end_time_;
        }
    }
    const double held = lidar_end_time_ - witness_.since;
    if (independent && !witness_.probation && !witness_.requires_history && !witness_.wins && !corrected && held == 0. &&
        lidar_end_time_ >= witness_.release_after) {
        witness_.since=-1.;
        witness_.weak=0;
        LOG(INFO) << "History verified live";
        return false;
    } else {
        if (pending_scans_.size() > 1)
            pending_scans_.erase(pending_scans_.begin(), pending_scans_.end()-1);
        UL lock(mtx_buffer_);
        while (!delayed_scans_.empty() && delayed_scans_.front().end <= lidar_end_time_)
            delayed_scans_.pop_front();
        const int origin = witness_.anchor;
        if (witness_.Ready(lidar_end_time_, match_fraction, !witness_.wins && !corrected &&
                            effect_feat_num_>=100 && (witness_.probation ? independent && held>0. : independent || silence<.6),
                            independent && held>0.)) {
            pending_scans_.clear();
            if (origin>=0) pending_view_origin_=std::min(origin,int(all_keyframes_.size())-1);
            LOG(INFO) << "History resume after " << held;
        }
    }
    return true;
}

// The gravity observation is computed only from the preceding filtered
// states. Recheck inertial consistency before resuming after a short coast.
// Constrain tilt in the IEKF tangent space. There is no height, heading,
// flat-ground or end-of-trajectory measurement here.
bool LaserMapping::PrepareGravityRows(NavState &s, ESKF::CustomObservationModel &obs) {
    if (!options_.is_in_slam_mode_ || !adaptive_input_ || skip_lidar_num_ < 2 ||
        near_field_ || gravity_pose_.stamp <= 0. || !std::getenv("LF_EXPERIMENT_GAP_COAST") ||
        all_keyframes_.empty() || effect_feat_num_ < 300 || witness_.Active()) return false;
    const double stable = measures_.lidar_end_time_ - std::max(last_lidar_gap_, witness_.imu_gap);
    const auto& ref = predicted_tilt_;
    const double dt = ref.timestamp_ - gravity_pose_.BasisTime();
    // A short IMU coast interrupts the normal continuity gate. A recent
    // gravity basis is still usable if LiDAR stayed continuous and the
    // path already provided heading diversity. Never constrain elevation.
    const double age = ref.timestamp_ - gravity_pose_.stamp;
    const bool bridge = p_imu_->Coasted() && !p_imu_->RecoveringLongCoast(lidar_end_time_) &&
        !robust_coast_ && lidar_gap_seconds_ < .45 && coast_streak_ >= 1 &&
        !recovery_.samples && !RelockPending() && dt >= 0. && dt < .25 && age >= -.001 && age < .25 &&
        tilt_evidence_.distance >= 30. &&
        (tilt_evidence_.last - tilt_evidence_.first).head<2>().norm() <= .75 * tilt_evidence_.distance;
    if (!bridge && (!tilt_evidence_.allow || dt < 0. || dt >= .6)) return false;
    const Vec3d home = -all_keyframes_.front()->GetState().grav_.vec_.normalized();
    Vec3d up = gravity_pose_.up;
    double trust = 1.;
    double walls = 0.;
    // During extended IMU outages the propagated gravity can follow the
    // tilted submap. Use independent geometry only after a change of heading.
    if (!bridge && !recovery_.samples && dt <= .4 &&
        p_imu_->TotalCoastSeconds() > .18 * (ref.timestamp_ - first_lidar_time_)) {
        WallVertical fit;
        for (int i = 0; i < effect_feat_num_; ++i) {
            const auto& n = corr_norm_[i];
            fit.Add(n[0], n[1], n[2], corr_pts_[i][3]);
        }
        double u, v;
        if (home.z() > .98) walls = fit.Estimate(home.x()/home.z(), home.y()/home.z(), u, v);
        if (walls > 0.) {
            up = Vec3d(u, v, 1.).normalized();
            trust = .8;
        }
    }
    if (bridge) {
        if (coast_streak_ > 24 || ref.ba_.norm() > .8) return false;
        const Vec3d sensed = ref.rot_ * ref.ba_ - ref.grav_.vec_;
        if (!(sensed.norm() > 8. && sensed.norm() < 12.)) return false;
        const double disagreement = (sensed.normalized() - up).norm();
        if (!(disagreement < .045)) return false;
        trust = .40 * (1. - disagreement / .045);
    } else if (!walls && stable < .15) return false;
    if (!bridge && !walls && stable < 160.) {
        if (!gravity_pose_.refreshed || dt > .35 || ref.ba_.norm() > .8) return false;
        const Vec3d sensed = ref.rot_ * ref.ba_ - ref.grav_.vec_;
        if (!(sensed.norm() > 8. && sensed.norm() < 12.)) return false;
        const double disagreement = (sensed.normalized() - up).norm();
        if (!(disagreement < .035)) return false;
        trust = std::clamp(stable / .6, 0., 1.) * (1. - disagreement / .035);
    }
    Vec3d err = up.cross(home);
    const double conf = std::clamp((effect_feat_num_ / double(scan_down_body_->size()) - .25) / .35, 0., 1.);
    const double e = err.norm();
    if (!(e > 0. && e < .09 && home.dot(up) > 0. && conf > 0.)) return false;
    const Vec3d delta = (s.rot_ * ref.rot_.inverse()).log();
    Vec3d axis = ref.vel_.cross(home);
    const double speed = axis.norm();
    if (speed > .05) axis /= speed;
    else axis.setZero();
    err *= walls > 0. ? walls * std::min(.10, .0015 / e) : std::min(1., .0010 / e);
    // A tilt about the transverse axis couples directly to vertical drift.
    // Scale with speed, with a weaker isotropic prior at rest.
    const double transverse = .75 - .4 * walls;
    const Mat3d basis = (1. - transverse) * (Mat3d::Identity() - home * home.transpose()) +
                        transverse * axis * axis.transpose() * std::min(speed, 1.);
    // Soften the tilt command near gravity noise without weakening the
    // normal matrix or amplifying uncertain measurements after an outage.
    if (!walls && stable >= 160.) {
        err *= e / std::hypot(e,.001);
        // Only amplify a fresh accepted observation under sustained continuity.
        if (gravity_pose_.refreshed) {
            const Vec3d sensed = ref.rot_ * ref.ba_ - ref.grav_.vec_;
            const double agree = (sensed.normalized() - up).norm();
            err *= 1.25 + std::clamp(1. - agree / .015, 0., 1.) * std::min(1., speed);
        }
    }
    // A brief IMU interruption can use the last stable gravity estimate.
    // Once the propagation is stale, keep the normal LiDAR plane weight
    // unless the geometry stream itself is also interrupted.
    const double coast_seconds = p_imu_->TotalCoastSeconds();
    const bool brief_coast = coast_seconds > .3 && !p_imu_->RecoveringLongCoast(lidar_end_time_) &&
                             coast_seconds < .18 * std::max(1., ref.timestamp_ - first_lidar_time_);
    if (!bridge && !walls && stable < 160. && (brief_coast || lidar_gap_seconds_ > .45)) {
        // A short outage can be bridged by a stable gravity estimate.
        // With sustained IMU coasting the same estimate is less reliable.
        const double coast = p_imu_->TotalCoastSeconds() / std::max(1.,ref.timestamp_-first_lidar_time_);
        const double strength = std::clamp((coast-.12)/.10,0.,1.);
        // When the independent gravity integration has diverged, avoid
        // continuing to attenuate the tilt observation.
        const Vec3d travel = ref.pos_ - all_keyframes_.front()->GetState().pos_;
        const double lag = travel.dot(home) - gravity_pose_.position.z();
        const double drift = std::clamp((std::abs(lag) - 2.65)/.75,0.,1.);
        err *= 1. + (1.2 - 1.8*strength*(1.-drift)) * std::min(1.,speed);
    }
    // Compare the same increments in fixed and local gravity frames.
    // A genuine rise contributes to both. Never command a target height.
    if (!walls && speed > .4 && gravity_pose_.refreshed && lidar_gap_seconds_ > .45 && dt <= .35 &&
        !motion_.empty() && std::abs(motion_.back().timestamp_ - gravity_pose_.stamp) < .001) {
        const Vec3d travel = motion_.back().pos_ - all_keyframes_.front()->GetState().pos_;
        const double leak = travel.dot(home) - gravity_pose_.position.z();
        const double tilt = err.dot(axis);
        if (leak * tilt < 0.) {
            const double interval = std::max(1., ref.timestamp_ - first_lidar_time_);
            if (coast_seconds < .3) {
                // Missing scans with continuous IMU. Scale down the extra
                // correction when the interruptions are only occasional.
                const double excess = std::clamp((std::abs(leak) - .8) / 1.2, 0., 1.);
                const double weight = std::min(1., lidar_gap_seconds_ / (.18 * interval));
                err += weight * excess * std::clamp(tilt, -.001, .001) * axis;
            } else {
                // After IMU interruptions require sustained disagreement.
                // Only reinforce a fresh, already accepted tilt observation
                // in the direction which reduces the integrated discrepancy.
                const double excess = std::clamp((std::abs(leak) - 2.0) / 1.5, 0., 1.);
                err += 1.5 * excess * std::clamp(tilt, -.001, .001) * axis;
            }
        }
    }
    // Sparse scans make the lidar plane constraints less reliable. Only
    // increase tilt feedback under sustained loss and continuous IMU.
    // Reuse the coast transition band; short interruptions get no boost.
    if (!walls && lidar_gap_seconds_ > 0. && coast_seconds < 2.) {
        const double interval = std::max(1., ref.timestamp_ - first_lidar_time_);
        const double scans = std::clamp((lidar_gap_seconds_ / interval - .12) / .06, 0., 1.);
        const double coast = std::clamp(coast_seconds / 2., 0., 1.);
        err *= 1. + .75 * scans * (1. - coast);
    }
    const double lever = 15. * std::sqrt(effect_feat_num_) * conf * trust;
    const int n = effect_feat_num_;
    obs.h_x_.resize(n + 3, 12);
    obs.residual_.resize(n + 3);
    obs.h_x_.bottomRows(3).setZero();
    obs.h_x_.block<3,3>(n,3) = lever * basis * s.rot_.matrix();
    obs.residual_.tail(3) = lever * basis * (err - delta);
    return true;
}

void LaserMapping::ObsModel(NavState &s, ESKF::CustomObservationModel &obs) {
    // In a passage, repeated parallel surfaces also give weak longitudinal
    // constraints. Use the same centered fit and robust weights as sparse scenes.
    const bool robust = (startup_.sparse >= 2 || startup_.walls >= 2) && !near_field_;
    int cnt_pts = scan_down_body_->size();
    auto *const target = TrackingTarget();
    auto *const frozen = (target == QuarantinedLayer() || target == RecoveryLayer()) ? ivox_.get() : nullptr;

    const boost::counting_iterator<size_t> indices(0);

    Timer::Evaluate(
        [&, this]() {
            Mat3f R_wl = (s.rot_ * s.offset_R_lidar_).matrix().cast<float>();
            Vec3f t_wl = (s.rot_ * s.offset_t_lidar_ + s.pos_).cast<float>();

            // Keep point order and the exact KNN search. Avoid a heap allocation
            // per return and per IEKF iteration. No scratch is shared by workers.
            constexpr size_t block = 32;
            const size_t blocks = (size_t(cnt_pts) + block - 1) / block;
            std::for_each(std::execution::par, indices, indices + blocks, [&](size_t group) {
                // This loop has no nested parallel work. Retain only bounded
                // scratch on each worker, never pointers into the previous scan.
                thread_local std::vector<IVoxType::DistPoint> candidates;
                IVoxType::NeighborhoodBatch batch{};
                const size_t end = std::min(size_t(cnt_pts), (group + 1) * block);
                for (size_t i = group * block; i < end; ++i) {
                    PointType &point_body = scan_down_body_->points[i];
                    PointType &point_world = scan_down_world_->points[i];

                    /* transform to world frame */
                    Vec3f p_body = point_body.getVector3fMap();
                    point_world.getVector3fMap() = R_wl * p_body + t_wl;
                    point_world.intensity = point_body.intensity;

                    auto &points_near = nearest_points_[i];
                    auto &cells = neighborhoods_[i];
                    const bool first = cells.count < 0;
                    bool unchanged = false;
                    target->GetClosestPoint(point_world, points_near, fasterlio::NUM_MATCH_POINTS, 5., candidates,
                                            &cells, &unchanged, frozen, &batch);
                    if (first || !unchanged) {
                        const bool centered = adaptive_input_ && options_.is_in_slam_mode_ && skip_lidar_num_ >= 2;
                        const float limit = near_field_ ? .04f : fasterlio::ESTI_PLANE_THRESHOLD;
                        plane_valid_[i] = points_near.size() >= fasterlio::MIN_NUM_MATCH_POINTS &&
                            (robust ? FitSparsePlane(plane_coef_[i], points_near)
                                    : ((centered && FitSparsePlane(plane_coef_[i], points_near, limit)) ||
                                       math::esti_plane(plane_coef_[i], points_near, limit)));
                    }
                    point_selected_surf_[i] = plane_valid_[i];
                    if (point_selected_surf_[i]) {
                        auto temp = point_world.getVector4fMap();
                        temp[3] = 1.0;
                        float pd2 = plane_coef_[i].dot(temp);

                        bool valid_corr = p_body.norm() > 81 * pd2 * pd2;
                        if (valid_corr) {
                            point_selected_surf_[i] = true;
                            residuals_[i] = pd2;
                        } else {
                            point_selected_surf_[i] = false;
                        }
                    }
                }
                candidates.clear();
                if (candidates.capacity() > 1024) decltype(candidates){}.swap(candidates);
            });
        },
        "    ObsModel (Lidar Match)");

    effect_feat_num_ = 0;

    corr_pts_.resize(cnt_pts);
    corr_norm_.resize(cnt_pts);
    for (int i = 0; i < cnt_pts; i++) {
        if (point_selected_surf_[i]) {
            corr_norm_[effect_feat_num_] = plane_coef_[i];
            corr_pts_[effect_feat_num_] = scan_down_body_->points[i].getVector4fMap();
            corr_pts_[effect_feat_num_][3] = residuals_[i];

            effect_feat_num_++;
        }
    }
    corr_pts_.resize(effect_feat_num_);
    corr_norm_.resize(effect_feat_num_);

    if (effect_feat_num_ < 1) {
        obs.valid_ = false;
        LOG(WARNING) << "No Effective Points!";
        return;
    }

    Timer::Evaluate(
        [&, this]() {
            /*** Computation of Measurement Jacobian matrix H and measurements vector ***/
            // Allocate once. Gravity uses the compacted correspondences
            // and prior state only. Parallel LiDAR writes stop before its rows.
            if (!PrepareGravityRows(s, obs)) {
                obs.h_x_.resize(effect_feat_num_, 12);
                obs.residual_.resize(effect_feat_num_);
            }

            const Mat3f off_R = s.offset_R_lidar_.matrix().cast<float>();
            const Vec3f off_t = s.offset_t_lidar_.cast<float>();
            const bool floor_support = options_.is_in_slam_mode_ && adaptive_input_ &&
                skip_lidar_num_ >= 2 && std::getenv("LF_EXPERIMENT_GAP_COAST") &&
                !p_imu_->Coasted() && effect_feat_num_ >= 300 && !std::getenv("LF_DISABLE_FLOOR");
            const Vec3f up = -s.grav_.vec_.normalized().cast<float>();
            const Vec3f body_up = s.rot_.matrix().transpose().cast<float>() * up;
            const Mat3f Rt = s.rot_.matrix().transpose().cast<float>();

            std::for_each(std::execution::par_unseq, indices, indices + effect_feat_num_, [&](const size_t &i) {
                Vec3f point_this_be = corr_pts_[i].head<3>();
                Vec3f point_this = off_R * point_this_be + off_t;

                /*** get the normal vector of closest surface/corner ***/
                Vec3f norm_vec = corr_norm_[i].head<3>();

                /*** calculate the Measurement Jacobian matrix H ***/
                Vec3f C(Rt * norm_vec);
                Vec3f A(point_this.cross(C));

                if (extrinsic_est_en_) {
                    Mat3f point_be_crossmat = math::SKEW_SYM_MATRIX(point_this_be);
                    Vec3f B(point_be_crossmat * off_R.transpose() * C);
                    obs.h_x_.block<1, 12>(i, 0) << norm_vec[0], norm_vec[1], norm_vec[2], A[0], A[1], A[2], B[0], B[1],
                        B[2], C[0], C[1], C[2];
                } else {
                    obs.h_x_.block<1, 12>(i, 0) << norm_vec[0], norm_vec[1], norm_vec[2], A[0], A[1], A[2], 0.0, 0.0,
                        0.0, 0.0, 0.0, 0.0;
                }

                /// 增加了cauchy's robust kernel
                float res = -corr_pts_[i][3];
                // Strengthen only low-residual, near-horizontal surfaces below the sensor.
                // No absolute elevation prior. Scale residual and Jacobian together.
                float weight = 1.f;
                if (floor_support && std::abs(res) < .04f && point_this.dot(body_up) < -.25f &&
                    point_this.squaredNorm() < 36.f) {
                    const float cosine = std::abs(norm_vec.dot(up));
                    if (cosine > .995f)
                        weight += .04f * std::min(1.f, (cosine - .995f) * 200.f) * (1.f - std::abs(res) * 25.f);
                }
                if (robust || robust_coast_) {
                    // Cauchy IRLS. Apply the same square-root weight
                    // to the signed distance and its full Jacobian row.
                    // Keep the tighter passage kernel and original plane fit.
                    const float u = res / (robust ? .015f : .175f);
                    const float w = weight / std::sqrt(1.f + u * u);
                    obs.residual_(i) = res * w;
                    obs.h_x_.row(i) *= w;
                    return;
                }
                float rho, drho;

                const float delta = 2.0;
                const float dsqr = delta * delta;
                const float dsqr_inv = 1.0 / dsqr;

                if (res >= 0) {
                    rho = dsqr * std::log(1 + res * dsqr_inv);
                    drho = 1.0 / (1 + res * dsqr_inv);
                } else {
                    rho = -dsqr * std::log(1 - res * dsqr_inv);
                    drho = 1.0 / (1 - res * dsqr_inv);
                }

                obs.residual_(i) = rho * weight;
                obs.h_x_.block<1, 12>(i, 0) = obs.h_x_.block<1, 12>(i, 0).eval() * (drho * weight);

                // obs.residual_(i) = res;
            });
        },
        "    ObsModel (IEKF Build Jacobian)");

    // Same upper median and maximum, using the already compacted inliers.
    std::vector<double> squared;
    squared.reserve(corr_pts_.size());
    for (const auto &p : corr_pts_) {
        const double r = p[3];
        squared.push_back(r * r);
    }
    auto middle = squared.begin() + squared.size() / 2;
    std::nth_element(squared.begin(), middle, squared.end());
    obs.lidar_residual_mean_ = *middle;
    obs.lidar_residual_max_ = *std::max_element(middle, squared.end());
}

///////////////////////////  private method /////////////////////////////////////////////////////////////////////

namespace {
// Interpolation is local to one graph interval (up to 64 pending scans).
// Find the least expensive chain of *real* poses under a hard tilt bound.
// Adjacent valid poses are always feasible. No map coordinates are used.
std::vector<size_t> DetailChain(const std::vector<Keyframe::Ptr> &samples, bool bounded, bool sparse) {
    constexpr size_t kMaxSpan = 24;
    // At 15 m, 3 mrad of tilt accounts for about 45 mm of vertical
    // interpolation error. Budget another 15 mm for translation when
    // downsampling an already decimated stream. Preserve real scan poses.
    const double kMaxTilt = sparse ? .003 : .007;  // rad
    constexpr double kViewCost = 1.;
    const size_t n = samples.size();
    if (n < 3) return {};
    std::vector<double> cost(n, std::numeric_limits<double>::infinity());
    std::vector<size_t> previous(n);
    cost[0] = 0.;
    for (size_t h = 1; h < n; ++h) {
        const double t1 = samples[h]->GetState().timestamp_;
        if (!(t1 > samples[h - 1]->GetState().timestamp_)) return {};
        const auto r1 = samples[h]->GetLIOPose().so3();
        for (size_t span = 1; span <= std::min(kMaxSpan, h); ++span) {
            const size_t l = h - span;
            double candidate = cost[l] + kViewCost;
            if (candidate >= cost[h]) continue;
            const double t0 = samples[l]->GetState().timestamp_;
            const auto r0 = samples[l]->GetLIOPose().so3();
            const Vec3d dr = (r0.inverse() * r1).log();
            for (size_t j = l + 1; j < h; ++j) {
                const double u = (samples[j]->GetState().timestamp_ - t0) / (t1 - t0);
                const auto interp = r0 * Sophus::SO3d::exp(u * dr);
                const auto actual = samples[j]->GetLIOPose().so3();
                const Vec3d residual = (interp * actual.inverse()).log();
                const double err2 = residual.head<2>().squaredNorm();
                if (sparse) {
                    const double height = (1. - u) * samples[l]->GetLIOPose().translation().z() +
                                          u * samples[h]->GetLIOPose().translation().z();
                    if (!(std::abs(height - samples[j]->GetLIOPose().translation().z()) <= .015)) {
                        candidate = std::numeric_limits<double>::infinity();
                        break;
                    }
                }
                if (bounded) {
                    const Vec3d predicted = (1. - u) * samples[l]->GetLIOPose().translation() +
                                            u * samples[h]->GetLIOPose().translation();
                    if (!(std::abs(residual.z()) <= .025) ||
                        !((predicted - samples[j]->GetLIOPose().translation()).squaredNorm() <= .10 * .10)) {
                        candidate = std::numeric_limits<double>::infinity();
                        break;
                    }
                }
                if (!(err2 <= kMaxTilt * kMaxTilt)) {
                    candidate = std::numeric_limits<double>::infinity();
                    break;
                }
                candidate += err2;
            }
            if (candidate < cost[h]) {
                previous[h] = l;
                cost[h] = candidate;
            }
        }
    }
    std::vector<size_t> chain;
    for (size_t j = previous.back(); j > 0; j = previous[j]) chain.push_back(j);
    std::reverse(chain.begin(), chain.end());
    return chain;
}

// Apply the same trajectory correction to indexed views and spare scans.
// Neither stream changes the graph or the odometry used for interpolation.
template <class Visitor>
void ProjectInterval(const Keyframe::Ptr& a, const Keyframe::Ptr& b,
                     const std::vector<Keyframe::Ptr>& scans, Visitor visit) {
    if (scans.empty()) return;
    const SE3 la = a->GetLIOPose(), lb = b->GetLIOPose();
    const SE3 oa = a->GetOptPose(), ob = b->GetOptPose();
    const auto ra = oa.so3() * la.so3().inverse();
    const auto rb = ob.so3() * lb.so3().inverse();
    const Vec3d dr = (ra.inverse() * rb).log();
    const double t0 = a->GetState().timestamp_;
    const double dt = b->GetState().timestamp_ - t0;
    if (!(dt > 0.)) return;
    for (const auto &p : scans) {
        const double u = (p->GetState().timestamp_ - t0) / dt;
        if (!(u > 0. && u < 1.)) continue;
        const auto rc = ra * Sophus::SO3d::exp(u * dr);
        const SE3 q = p->GetLIOPose();
        const Vec3d local = q.translation() - (1.-u)*la.translation() - u*lb.translation();
        const Vec3d pos = (1.-u)*oa.translation() + u*ob.translation() + rc*local;
        visit(p, SE3(rc*q.so3(), pos));
    }
}

Vec3d SweepTilt(const Keyframe::Ptr& a, const Keyframe::Ptr& b) {
    const auto from = a->GetState(), to = b->GetState();
    const double dt = to.timestamp_ - from.timestamp_;
    if (!(dt > 0. && dt <= .16)) return Vec3d::Zero();
    Vec3d inc = (to.rot_ * from.rot_.inverse()).log();
    inc.z() = 0.;
    return inc;
}

}  // namespace


// Detail poses never form new graph nodes. The optional motion gate also
// checks yaw and translation when there are enough intermediate scans.
void LaserMapping::SelectDetailScans(const Keyframe::Ptr &next) {
    detail_scans_.emplace_back();
    const bool pack = std::getenv("LF_EXPERIMENT_PACK_FRAMES") != nullptr;
    const bool reserve = !near_field_ && std::getenv("LF_EXPERIMENT_RESERVE") &&
                         std::getenv("LF_EXPERIMENT_COMPACT_DETAIL") &&
                         std::getenv("LF_EXPERIMENT_MOTION_DETAIL") && skip_lidar_num_ < 2 &&
                         !std::getenv("LF_EXPERIMENT_SPARSE_INPUT");
    if (reserve) {
        upper_scans_.emplace_back();
        export_tilt_.emplace_back(Vec3d::Zero());
    }
    if (!last_kf_ || (!reserve && pending_scans_.empty())) return;
    std::vector<Keyframe::Ptr> samples{last_kf_};
    samples.insert(samples.end(), pending_scans_.begin(), pending_scans_.end());
    pending_scans_.clear();
    samples.emplace_back(next);
    if (!near_field_ && std::getenv("LF_EXPERIMENT_COMPACT_DETAIL")) {
        const bool bounded = std::getenv("LF_EXPERIMENT_MOTION_DETAIL") && skip_lidar_num_ < 2 &&
                             !std::getenv("LF_EXPERIMENT_SPARSE_INPUT");
        const auto selected = DetailChain(samples, bounded, skip_lidar_num_ >= 2);
        if (reserve) {
            // Small symmetric second difference for the exported graph poses.
            // Receive each half once, when that interval has closed.
            const size_t i = export_tilt_.size() - 1;
            if (i) export_tilt_[i-1] += .04 * SweepTilt(samples[0], samples[1]);
            export_tilt_[i] -= .04 * SweepTilt(samples[samples.size()-2], next);
            // Graph and detail frames already contribute to the base. Do not
            // count them again. Retain real, previously unused upper returns.
            for (size_t j = 1; j + 1 < samples.size(); ++j) {
                if (std::find(selected.begin(), selected.end(), j) != selected.end()) continue;
                const auto &view = samples[j];
                const auto up = view->GetLIOPose().so3().matrix().row(2).cast<float>().eval();
                CloudPtr retained(new PointCloudType);
                const auto source = view->GetCloud();
                for (const auto &p : *source) {
                    if (up.dot(p.getVector3fMap()) > 2.5f) retained->push_back(p);
                }
                if (retained->empty()) continue;
                if (!pack) retained->points.shrink_to_fit();
                upper_scans_.back().push_back(std::make_shared<Keyframe>(
                    0, retained, view->GetState(), pack ? Keyframe::Storage::Deskewed : Keyframe::Storage::Native));
            }
        }
        for (size_t j : selected) {
            const auto &view = samples[j];
            // The full graph keyframes retain their original range and resolution.
            auto cloud = VoxelGrid(view->GetCloud(), bounded ? .45f : .30f);
            // Denser pose sampling should not double the weight of detail
            // returns. Thin voxel centroids across the full range, leaving
            // graph scans untouched. Keep one centroid even for a tiny view.
            if (skip_lidar_num_ >= 2) {
                const size_t keep = (cloud->size() + 1) / 2;
                for (size_t k = 1; k < keep; ++k) (*cloud)[k] = (*cloud)[2 * k];
                cloud->resize(keep);
            }
            if (bounded) {
                cloud->erase(std::remove_if(cloud->begin(), cloud->end(), [](const auto &point) {
                    return point.getVector3fMap().squaredNorm() > 30.f * 30.f;
                }), cloud->end());
                if (cloud->empty()) continue;
            }
            if (!pack) cloud->points.shrink_to_fit();
            auto state = view->GetState();
            if (reserve) {
                // Attenuate the estimate at reversals and clip the angular step.
                const Vec3d ahead = SweepTilt(view, samples[j+1]);
                const Vec3d behind = SweepTilt(samples[j-1], view);
                const double ratio = (ahead - behind).norm() / (4. * ((ahead + behind).norm() + 1.e-6));
                Vec3d step = .72 * ahead - .10 * behind;
                if (step.norm() > .04) step *= .04 / step.norm();
                step *= std::max(0., 1. - ratio * ratio);
                state.rot_ = SO3::exp(step) * state.rot_;
            } else if (bounded && std::getenv("LF_EXPERIMENT_DETAIL_TILT")) {
                const auto newer = samples[j + 1]->GetState();
                const double dt = newer.timestamp_ - state.timestamp_;
                if (dt > 0. && dt <= .16) {
                    Vec3d step = (newer.rot_ * state.rot_.inverse()).log();
                    step.z() = 0.;
                    step *= .5;
                    if (step.norm() > .02) step *= .02 / step.norm();
                    state.rot_ = SO3::exp(step) * state.rot_;
                }
            }
            detail_scans_.back().push_back(std::make_shared<Keyframe>(
                0, cloud, state, pack ? Keyframe::Storage::Centroid : Keyframe::Storage::Native));
        }
        return;
    }
    auto split = [&](auto &self, size_t l, size_t h) -> void {
        if (h <= l + 1) return;
        const double t0 = samples[l]->GetState().timestamp_;
        const double dt = samples[h]->GetState().timestamp_ - t0;
        if (dt <= 0.) return;
        const auto r0 = samples[l]->GetLIOPose().so3();
        const Vec3d dr = (r0.inverse() * samples[h]->GetLIOPose().so3()).log();
        double worst = .015;  // rad, about 0.86 degrees
        size_t pivot = l;
        for (size_t j = l+1; j < h; ++j) {
            const double u = (samples[j]->GetState().timestamp_ - t0) / dt;
            if (!(u > 0. && u < 1.)) continue;
            const auto interp = r0 * Sophus::SO3d::exp(u * dr);
            const double tilt = (interp * samples[j]->GetLIOPose().so3().inverse()).log().head<2>().norm();
            if (tilt > worst) { worst = tilt; pivot = j; }
        }
        // Quiet pitch does not imply that translation stopped. Use an
        // actual deskewed scan to subdivide, never an interpolated state.
        if (near_field_ && pivot == l && dt > .25) pivot = l + (h - l) / 2;
        if (pivot == l) return;
        self(self, l, pivot);
        detail_scans_.back().push_back(samples[pivot]);
        self(self, pivot, h);
    };
    split(split, 0, samples.size()-1);
}

std::vector<Keyframe::Ptr> LaserMapping::ExportKeyframes() {
    if (!adaptive_input_ || detail_scans_.size() != all_keyframes_.size()) return all_keyframes_;
    std::vector<Keyframe::Ptr> frames;
    auto append = [&](const Keyframe::Ptr &source, const SE3 &opt) {
        auto node = source->ExportView(frames.size());
        node->SetOptPose(opt);
        if (frames.size() >= logged_frames_) {
            LOG(INFO) << "LIO: create kf " << frames.size() << ", export time: " << std::setprecision(16)
                      << source->GetState().timestamp_;
            ++logged_frames_;
        }
        frames.emplace_back(std::move(node));
    };
    for (size_t i = 0; i < all_keyframes_.size(); ++i) {
        const auto &b = all_keyframes_[i];
        if (i) ProjectInterval(all_keyframes_[i-1], b, detail_scans_[i], append);
        SE3 opt = b->GetOptPose();
        if (export_tilt_.size() == all_keyframes_.size()) {
            Vec3d step = export_tilt_[i];
            if (step.norm() > .004) step *= .004 / step.norm();
            const auto raw = b->GetLIOPose().so3();
            opt = SE3(opt.so3() * raw.inverse() * SO3::exp(step) * raw, opt.translation());
        }
        append(b, opt);
    }
    // Saving during an unfinished keyframe interval must retain actual motion.
    // Project the last corrected scans through the last graph anchor without
    // changing its pose or consuming pending scans needed by subsequent saves.
    if (skip_lidar_num_ >= 2 && std::getenv("LF_EXPERIMENT_GAP_COAST") &&
        !all_keyframes_.empty() && !pending_scans_.empty()) {
        const auto& anchor = all_keyframes_.back();
        const SE3 correction = anchor->GetOptPose() * anchor->GetLIOPose().inverse();
        std::vector<Keyframe::Ptr> tail{anchor};
        for (const auto& scan : pending_scans_) {
            if (scan && scan->GetState().timestamp_ > tail.back()->GetState().timestamp_ &&
                scan->GetLIOPose().matrix().allFinite() && scan->GetCloud() && !scan->GetCloud()->empty())
                tail.push_back(scan);
        }
        if (tail.size() > 1) {
            auto selected = DetailChain(tail, true, true);
            selected.push_back(tail.size() - 1);
            for (const auto i : selected) append(tail[i], correction * tail[i]->GetLIOPose());
            LOG(INFO) << "Map export tail: scans " << selected.size() << " seconds "
                      << tail.back()->GetState().timestamp_ - anchor->GetState().timestamp_;
        }
    }
    LOG(INFO) << "Map export: graph " << all_keyframes_.size() << " indexed scans " << frames.size();
    return frames;
}

namespace {
// Exact voxel boundaries. Stable sorting preserves acquisition order inside
// each voxel. Only one Z slice needs sorting scratch. No global XYZIT copy.
class SliceGrid {
    struct Sample { float x, y, z, intensity; };
    // Accumulate in bounded blocks. Only the slice currently being
    // reduced needs contiguous input and sorting workspace.
    struct Slice {
        size_t count = 0;
        std::vector<std::vector<Sample>> chunks;
        std::vector<Sample> reduced;
        void Append(Sample p) {
            if (chunks.empty() || chunks.back().size() == chunks.back().capacity()) {
                const size_t n = chunks.empty() ? 64 : std::min<size_t>(4096, 2 * chunks.back().capacity());
                chunks.emplace_back();
                chunks.back().reserve(n);
            }
            chunks.back().push_back(p);
            ++count;
        }
        void Flatten() {
            reduced.reserve(count);
            for (const auto& block : chunks) reduced.insert(reduced.end(), block.begin(), block.end());
            chunks.clear();
        }
    };
    std::map<float, Slice> slices_;
    const float inverse_;

    float Cell(float x) const {
        const float v = std::floor(x * inverse_);
        if (!std::isfinite(v) || v < -0x1p63f || v >= 0x1p63f)
            throw std::overflow_error("SliceGrid coordinate out of range");
        return v;
    }

    // Stable X then Y passes retain input order inside each voxel. Bound
    // workspace by falling back to comparison sort for widely spaced data.
    bool SortDense(std::vector<Sample> &row) const {
        if (row.size() < 4096) return false;
        float xmin = row.front().x, xmax = xmin, ymin = row.front().y, ymax = ymin;
        for (const auto &p : row) {
            xmin = std::min(xmin, p.x);
            xmax = std::max(xmax, p.x);
            ymin = std::min(ymin, p.y);
            ymax = std::max(ymax, p.y);
        }
        const float x0 = Cell(xmin), y0 = Cell(ymin);
        const double nx = double(Cell(xmax)) - x0 + 1;
        const double ny = double(Cell(ymax)) - y0 + 1;
        if (nx > 65536 || ny > 65536) return false;
        std::vector<size_t> offsets(static_cast<size_t>(std::max(nx, ny)));
        std::vector<Sample> scratch(row.size());
        auto scatter = [&](const auto &from, auto &to, auto field, float base) {
            const auto index = [&](const Sample &p) {
                return static_cast<size_t>(double(std::floor(p.*field * inverse_)) - base);
            };
            std::fill(offsets.begin(), offsets.end(), 0);
            for (const auto &p : from) ++offsets[index(p)];
            size_t start = 0;
            for (auto &offset : offsets) {
                const size_t count = offset;
                offset = start;
                start += count;
            }
            for (const auto &p : from) to[offsets[index(p)]++] = p;
        };
        scatter(row, scratch, &Sample::x, x0);
        scatter(scratch, row, &Sample::y, y0);
        return true;
    }

   public:
    explicit SliceGrid(float res) : inverse_(1.f / res) {
        if (!(res > 0.f) || !std::isfinite(res) || !std::isfinite(inverse_))
            throw std::invalid_argument("SliceGrid needs a finite positive resolution");
    }
    void Add(const PointCloudType &cloud) {
        size_t rejected = 0;
        for (const auto &p : cloud) {
            if (!p.getVector3fMap().allFinite()) {
                ++rejected;
                continue;
            }
            Cell(p.x);
            Cell(p.y);
            slices_[Cell(p.z)].Append({p.x, p.y, p.z, p.intensity});
        }
        if (rejected) LOG(WARNING) << "SliceGrid rejected " << rejected << " non-finite points";
    }

    void Finish(PointCloudType &out) {
        BackgroundBudget budget;
        size_t total = 0;
        const auto key = [this](const Sample &p) {
            return std::make_pair(std::floor(p.y * inverse_), std::floor(p.x * inverse_));
        };
        for (auto &[z, slice] : slices_) {
            budget.Checkpoint();
            slice.Flatten();
            auto &row = slice.reduced;
            if (!SortDense(row)) {
                std::stable_sort(row.begin(), row.end(), [&](const auto &a, const auto &b) {
                    return key(a) < key(b);
                });
            }
            size_t written = 0;
            for (size_t first = 0; first < row.size();) {
                const auto cell = key(row[first]);
                Sample sum{};
                size_t end = first;
                do {
                    const auto &p = row[end++];
                    sum.x += p.x;
                    sum.y += p.y;
                    sum.z += p.z;
                    sum.intensity += p.intensity;
                } while (end < row.size() && key(row[end]) == cell);
                const float n = static_cast<float>(end - first);
                row[written++] = {sum.x / n, sum.y / n, sum.z / n, sum.intensity / n};
                first = end;
            }
            row.resize(written);
            row.shrink_to_fit();
            total += written;
        }
        // Leave room for upper returns. Extra capacity does not construct
        // points. This avoids keeping two full maps alive during append.
        const bool append_upper = std::getenv("LF_EXPERIMENT_RESERVE") != nullptr;
#if defined(__GLIBC__)
        // Sorting temporarily expands the heap. Drop free pages before the
        // exported point records begin to occupy physical memory.
        if (append_upper) ::malloc_trim(0);
#endif
        out.reserve(total + (append_upper ? total / 5 : 0));
        for (auto &[z, slice] : slices_) {
            budget.Checkpoint();
            auto &row = slice.reduced;
            for (const auto &s : row) {
                PointType p{};
                p.getVector4fMap() << s.x, s.y, s.z, 1.f;
                p.intensity = s.intensity;
                p.timestamp = 0;
                out.push_back(p);
            }
            std::vector<Sample>().swap(row);
        }
        slices_.clear();
    }
};
}  // namespace


CloudPtr LaserMapping::GetGlobalMap(bool use_lio_pose, bool use_voxel, float res,
                                     const std::vector<Keyframe::Ptr> *frames) {
    CloudPtr global_map(new PointCloudType);
    const bool sliced = frames && adaptive_input_ && !near_field_ && use_voxel &&
                        std::getenv("LF_EXPERIMENT_COMPACT_DETAIL");
    SliceGrid grid(sliced ? res : 1.f);
    const auto collect = [&](const PointCloudType &cloud) {
        if (sliced) grid.Add(cloud);
        else *global_map += cloud;
    };

    BackgroundBudget budget;
    // Both collectors consume their input synchronously. Reuse the PCL
    // buffer within this export and free it before sorting the slices.
    CloudPtr cloud_trans(new PointCloudType);
    for (const auto &kf : (frames ? *frames : all_keyframes_)) {
        budget.Checkpoint();
        CloudPtr cloud = kf->GetCloud();

        const CloudPtr cloud_filter = use_voxel ? VoxelGrid(cloud, res) : cloud;
        cloud_trans->clear();

        if (use_lio_pose) {
            pcl::transformPointCloud(*cloud_filter, *cloud_trans, kf->GetLIOPose().matrix());
        } else {
            pcl::transformPointCloud(*cloud_filter, *cloud_trans, kf->GetOptPose().matrix());
        }

        collect(*cloud_trans);

        LOG(INFO) << "kf " << kf->GetID() << ", pose: " << kf->GetOptPose().translation().transpose();
    }

    if (!use_lio_pose && frames && !recovered_map_.empty()) {
        LOG(INFO) << "Late lidar fused scans " << recovered_map_.size();
        for (const auto &entry : recovered_map_) {
            cloud_trans->clear();
            pcl::transformPointCloud(*entry.second->GetCloud(), *cloud_trans, entry.first->GetOptPose().matrix());
            collect(*cloud_trans);
        }
    }
    cloud_trans.reset();
    CloudPtr global_map_filtered(new PointCloudType);
    if (sliced) {
#if defined(__GLIBC__)
        // Drop superseded slice allocations before allocating the sort buffers.
        if (std::getenv("LF_EXPERIMENT_STRUCTURE")) ::malloc_trim(0);
#endif
        grid.Finish(*global_map_filtered);
#if defined(__GLIBC__)
        // Release unused tile workspace before PCL allocates its serialization buffers.
        if (std::getenv("LF_EXPERIMENT_STRUCTURE")) ::malloc_trim(0);
#endif
        if (const char* dense = std::getenv("LF_EXPERIMENT_STRUCTURE")) {
            if (skip_lidar_num_ < 2 && !std::getenv("LF_EXPERIMENT_SPARSE_INPUT") &&
                !use_lio_pose && !global_map_filtered->empty()) {
                global_map_filtered->height = 1;
                global_map_filtered->width = global_map_filtered->size();
                global_map_filtered->is_dense = false;
                const char* uniform = std::getenv("LF_EXPERIMENT_RESERVE");
                if (!structure::SaveCompactPCD(uniform ? uniform : dense, *global_map_filtered)) {
                    throw std::runtime_error("Cannot save uniform map");
                }
                std::vector<Vec3d> path;
                for (const auto& kf : all_keyframes_) path.push_back(kf->GetOptPose().translation());
                const auto before = global_map_filtered->size();
                if (uniform) {
                    if (upper_scans_.size() != all_keyframes_.size()) {
                        throw std::runtime_error("Missing upper scan intervals");
                    }
                    size_t extra_count = 0;
                    const auto visit = [&](const auto& consume) {
                        auto collect_upper = [&](const Keyframe::Ptr& p, const SE3& pose) {
                            PointCloudType aligned;
                            pcl::transformPointCloud(*p->GetCloud(), aligned, pose.matrix());
                            extra_count += aligned.size();
                            for (const auto& point : aligned) consume(point);
                        };
                        for (size_t i = 1; i < upper_scans_.size(); ++i) {
                            ProjectInterval(all_keyframes_[i-1], all_keyframes_[i], upper_scans_[i], collect_upper);
                        }
                    };
                    const auto save_full = [&](const PointCloudType& full) {
#if defined(__GLIBC__)
                        ::malloc_trim(0);
#endif
                        if (!structure::SaveCompactPCD(dense, full)) {
                            throw std::runtime_error("Cannot save multiresolution map");
                        }
                        LOG(INFO) << "Upper returns: " << extra_count << " retained " << full.size() - before;
                    };
                    structure::CompactStream(*global_map_filtered, path, visit, true, save_full);
                    global_map_filtered->points.shrink_to_fit();
                } else {
                    structure::Compact(*global_map_filtered, path);
                }
                LOG(INFO) << "Structure export: " << before << " -> " << global_map_filtered->size();
            }
        }
        LOG(INFO) << "Map export: compact views and slice grid";
    } else if (use_voxel) {
        global_map_filtered = VoxelGrid(global_map, res);
        // A fused voxel has no unique firing time. PCL's centroid does not set
        // this custom field. Match SliceGrid without touching any input scan.
        for (auto& point : *global_map_filtered) point.timestamp = 0.0;
    } else {
        global_map_filtered = global_map;
    }

    global_map_filtered->is_dense = false;
    global_map_filtered->height = 1;
    global_map_filtered->width = global_map_filtered->size();

    LOG(INFO) << "global map: " << global_map_filtered->size();

    return global_map_filtered;
}

void LaserMapping::SaveMap() {
    if (!CanExport()) {
        LOG(ERROR) << "Skipping LIO map export during unresolved or invalid tracking";
        return;
    }
    /// 保存地图
    auto global_map = GetGlobalMap(true);

    pcl::io::savePCDFileBinaryCompressed("./data/lio.pcd", *global_map);

    LOG(INFO) << "lio map is saved to ./data/lio.pcd";
}

CloudPtr LaserMapping::GetRecentCloud() {
    if (lidar_buffer_.empty()) {
        return nullptr;
    }

    return lidar_buffer_.front();
}

}  // namespace lightning
