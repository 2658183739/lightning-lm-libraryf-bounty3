#if defined(__GLIBC__) || defined(__linux__)
#include <malloc.h>
#endif
#include <pcl/common/transforms.h>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <map>
#include <cmath>
#include <stdexcept>

#include "common/options.h"
#include "core/lightning_math.hpp"
#include "laser_mapping.h"
#include "structure_grid.h"
#include <pcl/io/pcd_io.h>
#include <stdexcept>
#include "core/lio/imu_processing.hpp"
#include "ui/pangolin_window.h"
#include "wrapper/ros_utils.h"
#include "utils/console.h"
#include "utils/pointcloud_utils.h"

namespace lightning {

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
        late_history_ = adaptive_input_ && std::getenv("LF_EXPERIMENT_LATE_HISTORY");
        if (adaptive_input_ && (skip_lidar_num_ >= 2 || std::getenv("LF_EXPERIMENT_SPARSE_INPUT"))) {
            // A causal multi-stage gyro filter adds phase lag between sparse corrections.
            p_imu_->SetUseIMUFilter(false);
            p_imu_->SetClockDeskew(true);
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
    p_imu_->SetGyrCov(Vec3d(gyr_cov, gyr_cov, gyr_cov));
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
    if (imu_buffer_.size() > 2000) {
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
    p_imu_->Process(measures_, kf_, scan_undistort_);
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

        if (skip_lidar_cnt_ != 0) {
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
    scan_down_body_ = VoxelGrid(scan_undistort_, voxel_scan_.getLeafSize()[0]);

    int cur_pts = scan_down_body_->size();
    if (cur_pts < 5) {
        LOG(WARNING) << "Too few points, skip this scan!" << scan_undistort_->size() << ", " << scan_down_body_->size();
        return false;
    }

    if (cur_pts < (scan_undistort_->size() * 0.1)) {
        /// 降采样太狠了,有效点数不够，用

        scan_down_body_ = VoxelGrid(scan_undistort_, 0.1f);
        cur_pts = scan_down_body_->size();
    }

    scan_down_world_->resize(cur_pts);
    nearest_points_.resize(cur_pts);

    Timer::Evaluate(
        [&, this]() {
            // 成员变量预分配
            residuals_.resize(cur_pts, 0);
            point_selected_surf_.resize(cur_pts, 1);
            plane_coef_.resize(cur_pts, Vec4f::Zero());

            auto old_state = kf_.GetX();

            kf_.Update(ESKF::ObsType::LIDAR, 1e-3);
            state_point_ = kf_.GetX();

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

    if (adaptive_input_) CheckDelayedScans(previous);
    // update local map
    Timer::Evaluate([&, this]() { MapIncremental(); }, "    Incremental Mapping");

    LOG(INFO) << "[ mapping ]: In num: " << scan_undistort_->points.size() << " down " << cur_pts
              << " Map grid num: " << ivox_->NumValidGrids() << " effect num : " << effect_feat_num_;
    console::Odometry(cur_pts, effect_feat_num_, state_point_.pos_.x(), state_point_.pos_.y(), state_point_.pos_.z());

    if (adaptive_input_) {
        LOG(INFO) << "Odometry sample " << std::setprecision(16) << state_point_.timestamp_ << " "
                  << state_point_.pos_.transpose() << " " << state_point_.GetPose().so3().unit_quaternion().coeffs().transpose()
                  << " " << effect_feat_num_;
    }
    /// keyframes
    if (last_kf_ == nullptr) {
        MakeKF();
    } else {
        SE3 last_pose = last_kf_->GetLIOPose();
        SE3 cur_pose = state_point_.GetPose();
        if ((last_pose.translation() - cur_pose.translation()).norm() > options_.kf_dis_th_ ||
            (last_pose.so3().inverse() * cur_pose.so3()).log().norm() > options_.kf_angle_th_) {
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

    UpdateIMUPrediction();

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
            ready.push_back(std::move(delayed_scans_.front()));
            delayed_scans_.pop_front();
        }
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
        CloudPtr checked(new PointCloudType);
        size_t tested = 0;
        for (const auto &raw : *scan.points) {
            const double u = (scan.begin + raw.timestamp * .001 - begin) / dt;
            if (!(u > 0 && u <= 1.)) continue;
            const auto rotation = start.so3() * Sophus::SO3d::exp(u * delta);
            const Vec3d x = rotation * (extrinsic * raw.getVector3fMap().cast<double>().eval()) +
                            (1.-u)*start.translation() + u*finish.translation();
            PointType q = raw;
            q.getVector3fMap() = x.cast<float>();
            PointVector nearest;
            ivox_->GetClosestPoint(q, nearest, fasterlio::NUM_MATCH_POINTS);
            ++tested;
            Vec4f plane = Vec4f::Zero();
            if (nearest.size() < fasterlio::MIN_NUM_MATCH_POINTS ||
                (q.getVector3fMap() - nearest.front().getVector3fMap()).squaredNorm() > .16f ||
                !math::esti_plane(plane, nearest, .08f) ||
                std::abs(plane.head<3>().dot(q.getVector3fMap()) + plane[3]) > .08f) continue;
            q.getVector3fMap() = (anchor * x).cast<float>();
            checked->push_back(q);
        }
        const bool supported = checked->size() >= 60 && checked->size() * 5 >= tested;
        if (supported && options_.is_in_slam_mode_) recovered_map_.emplace_back(last_kf_, checked);
        LOG(INFO) << "Late lidar checked " << tested << " supported " << checked->size()
                  << " accepted " << supported << " bracket_s " << dt << " history " << history;
    }
    if (late_history_) prior_scan_start_ = TimedPose(previous.timestamp_, previous.GetPose());
}

void LaserMapping::MakeKF() {
    Keyframe::Ptr kf = std::make_shared<Keyframe>(kf_id_++, scan_undistort_, state_point_);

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
    if (lidar_buffer_.empty() || imu_buffer_.empty()) {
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

    if (last_timestamp_imu_ < lidar_end_time_) {
        return false;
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
    double imu_time = imu_buffer_.front()->timestamp;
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

void LaserMapping::MapIncremental() {
    PointVector points_to_add;
    PointVector point_no_need_downsample;

    size_t cur_pts = scan_down_body_->size();
    points_to_add.reserve(cur_pts);
    point_no_need_downsample.reserve(cur_pts);

    std::vector<size_t> index(cur_pts);
    for (size_t i = 0; i < cur_pts; ++i) {
        index[i] = i;
    }

    std::for_each(index.begin(), index.end(), [&](const size_t &i) {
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
                points_to_add.emplace_back(point_world);  // FIXME 这并发可能有点问题
            }
        } else {
            points_to_add.emplace_back(point_world);
        }
    });

    Timer::Evaluate(
        [&, this]() {
            ivox_->AddPoints(points_to_add);
            ivox_->AddPoints(point_no_need_downsample);
        },
        "    IVox Add Points");
}

/**
 * Lidar point cloud registration
 * will be called by the eskf custom observation model
 * compute point-to-plane residual here
 * @param s kf state
 * @param ekfom_data H matrix
 */
void LaserMapping::ObsModel(NavState &s, ESKF::CustomObservationModel &obs) {
    int cnt_pts = scan_down_body_->size();

    std::vector<size_t> index(cnt_pts);
    for (size_t i = 0; i < index.size(); ++i) {
        index[i] = i;
    }

    Timer::Evaluate(
        [&, this]() {
            Mat3f R_wl = (s.rot_ * s.offset_R_lidar_).matrix().cast<float>();
            Vec3f t_wl = (s.rot_ * s.offset_t_lidar_ + s.pos_).cast<float>();

            std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const size_t &i) {
                PointType &point_body = scan_down_body_->points[i];
                PointType &point_world = scan_down_world_->points[i];

                /* transform to world frame */
                Vec3f p_body = point_body.getVector3fMap();
                point_world.getVector3fMap() = R_wl * p_body + t_wl;
                point_world.intensity = point_body.intensity;

                auto &points_near = nearest_points_[i];
                points_near.clear();

                /** Find the closest surfaces in the map **/
                // if (obs.converge_) {
                ivox_->GetClosestPoint(point_world, points_near, fasterlio::NUM_MATCH_POINTS);
                point_selected_surf_[i] = points_near.size() >= fasterlio::MIN_NUM_MATCH_POINTS;
                if (point_selected_surf_[i]) {
                    point_selected_surf_[i] =
                        math::esti_plane(plane_coef_[i], points_near, near_field_ ? .04f : fasterlio::ESTI_PLANE_THRESHOLD);
                }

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
            obs.h_x_ = Eigen::MatrixXd::Zero(effect_feat_num_, 12);  // 23
            obs.residual_.resize(effect_feat_num_);

            index.resize(effect_feat_num_);
            const Mat3f off_R = s.offset_R_lidar_.matrix().cast<float>();
            const Vec3f off_t = s.offset_t_lidar_.cast<float>();
            const Mat3f Rt = s.rot_.matrix().transpose().cast<float>();

            std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const size_t &i) {
                Vec3f point_this_be = corr_pts_[i].head<3>();
                Mat3f point_be_crossmat = math::SKEW_SYM_MATRIX(point_this_be);
                Vec3f point_this = off_R * point_this_be + off_t;
                Mat3f point_crossmat = math::SKEW_SYM_MATRIX(point_this);

                /*** get the normal vector of closest surface/corner ***/
                Vec3f norm_vec = corr_norm_[i].head<3>();

                /*** calculate the Measurement Jacobian matrix H ***/
                Vec3f C(Rt * norm_vec);
                Vec3f A(point_crossmat * C);

                if (extrinsic_est_en_) {
                    Vec3f B(point_be_crossmat * off_R.transpose() * C);
                    obs.h_x_.block<1, 12>(i, 0) << norm_vec[0], norm_vec[1], norm_vec[2], A[0], A[1], A[2], B[0], B[1],
                        B[2], C[0], C[1], C[2];
                } else {
                    obs.h_x_.block<1, 12>(i, 0) << norm_vec[0], norm_vec[1], norm_vec[2], A[0], A[1], A[2], 0.0, 0.0,
                        0.0, 0.0, 0.0, 0.0;
                }

                /// 增加了cauchy's robust kernel
                float res = -corr_pts_[i][3];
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

                obs.residual_(i) = rho;
                obs.h_x_.block<1, 12>(i, 0) = obs.h_x_.block<1, 12>(i, 0).eval() * drho;

                // obs.residual_(i) = res;
            });
        },
        "    ObsModel (IEKF Build Jacobian)");

    /// 填入中位数平方误差
    std::vector<double> res_sq2;
    for (size_t i = 0; i < cnt_pts; ++i) {
        if (point_selected_surf_[i]) {
            double r = residuals_[i];
            res_sq2.emplace_back(r * r);
        }
    }

    if (!res_sq2.empty()) {
        std::sort(res_sq2.begin(), res_sq2.end());
        obs.lidar_residual_mean_ = res_sq2[res_sq2.size() / 2];
        obs.lidar_residual_max_ = res_sq2[res_sq2.size() - 1];
        // LOG(INFO) << "residual mean: " << obs.lidar_residual_mean_ << ", max: " << obs.lidar_residual_max_
        //           << ", 85%: " << res_sq2[res_sq2.size() * 0.85];
    }
}

///////////////////////////  private method /////////////////////////////////////////////////////////////////////

namespace {
// Interpolation is local to one graph interval (up to 64 pending scans).
// Find the least expensive chain of *real* poses under a hard tilt bound.
// Adjacent valid poses are always feasible. No map coordinates are used.
std::vector<size_t> DetailChain(const std::vector<Keyframe::Ptr> &samples, bool bounded) {
    constexpr size_t kMaxSpan = 24;
    constexpr double kMaxTilt = .007;  // rad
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
        const auto selected = DetailChain(samples, bounded);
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
                for (const auto &p : *view->GetCloud()) {
                    if (up.dot(p.getVector3fMap()) > 2.5f) retained->push_back(p);
                }
                if (retained->empty()) continue;
                retained->points.shrink_to_fit();
                upper_scans_.back().push_back(std::make_shared<Keyframe>(0, retained, view->GetState()));
            }
        }
        for (size_t j : selected) {
            const auto &view = samples[j];
            // The full graph keyframes retain their original range and resolution.
            auto cloud = VoxelGrid(view->GetCloud(), bounded ? .45f : .30f);
            if (bounded) {
                cloud->erase(std::remove_if(cloud->begin(), cloud->end(), [](const auto &point) {
                    return point.getVector3fMap().squaredNorm() > 30.f * 30.f;
                }), cloud->end());
                if (cloud->empty()) continue;
            }
            cloud->points.shrink_to_fit();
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
            detail_scans_.back().push_back(std::make_shared<Keyframe>(0, cloud, state));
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
        auto node = std::make_shared<Keyframe>(frames.size(), source->GetCloud(), source->GetState());
        node->SetState(source->GetState());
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
    LOG(INFO) << "Map export: graph " << all_keyframes_.size() << " indexed scans " << frames.size();
    return frames;
}

namespace {
// Exact voxel boundaries. Stable sorting preserves acquisition order inside
// each voxel. Only one Z slice needs sorting scratch. No global XYZIT copy.
class SliceGrid {
    struct Sample { float x, y, z, intensity; };
    std::map<float, std::vector<Sample>> slices_;
    const float inverse_;

    float Cell(float x) const {
        const float v = std::floor(x * inverse_);
        if (!std::isfinite(v) || v < -0x1p63f || v >= 0x1p63f)
            throw std::overflow_error("SliceGrid coordinate out of range");
        return v;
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
            slices_[Cell(p.z)].push_back({p.x, p.y, p.z, p.intensity});
        }
        if (rejected) LOG(WARNING) << "SliceGrid rejected " << rejected << " non-finite points";
    }

    void Finish(PointCloudType &out) {
        size_t total = 0;
        const auto key = [this](const Sample &p) {
            return std::make_pair(std::floor(p.y * inverse_), std::floor(p.x * inverse_));
        };
        for (auto &[z, row] : slices_) {
            std::stable_sort(row.begin(), row.end(), [&](const auto &a, const auto &b) {
                return key(a) < key(b);
            });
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
        out.reserve(total);
        for (auto &[z, row] : slices_) {
            for (const auto &s : row) {
                PointType p{};
                p.getVector4fMap() << s.x, s.y, s.z, 1.f;
                p.intensity = s.intensity;
                p.timestamp = 0;
                out.push_back(p);
            }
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

    for (const auto &kf : (frames ? *frames : all_keyframes_)) {
        CloudPtr cloud = kf->GetCloud();

        CloudPtr cloud_filter(new PointCloudType);

        if (use_voxel) {
            cloud_filter = VoxelGrid(cloud, res);

        } else {
            cloud_filter = cloud;
        }

        CloudPtr cloud_trans(new PointCloudType);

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
            PointCloudType transformed;
            pcl::transformPointCloud(*entry.second, transformed, entry.first->GetOptPose().matrix());
            collect(transformed);
        }
    }
    CloudPtr global_map_filtered(new PointCloudType);
    if (sliced) {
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
                if (pcl::io::savePCDFileBinaryCompressed(uniform ? uniform : dense, *global_map_filtered) < 0) {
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
                        if (pcl::io::savePCDFileBinaryCompressed(dense, full) < 0) {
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
