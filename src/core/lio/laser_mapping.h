#ifndef FASTER_LIO_LASER_MAPPING_H
#define FASTER_LIO_LASER_MAPPING_H

#include <pcl/filters/voxel_grid.h>
#include <condition_variable>
#include <deque>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <thread>

#include "common/eigen_types.h"
#include "common/imu.h"
#include "common/keyframe.h"
#include "common/measure_group.h"
#include "common/options.h"
#include "common/timed_pose.h"
#include "core/ivox3d/ivox3d.h"
#include "core/lio/eskf.hpp"
#include "core/lio/scan_budget.h"
#include "core/lio/gravity_odometry.h"
#include "core/lio/history162.h"
#include "pointcloud_preprocess.h"

#include "livox_ros_driver2/msg/custom_msg.hpp"

namespace lightning {

class ImuProcess;

namespace ui {
class PangolinWindow;
}

/**
 * laser mapping
 * 目前有个问题：点云在缓存之后，实际处理的并不是最新的那个点云（通常是buffer里的前一个），这是因为bag里的点云用的开始时间戳，导致
 * 点云的结束时间要比IMU多0.1s左右。为了同步最近的IMU，就只能处理缓冲队列里的那个点云，而不是最新的点云
 */
class LaserMapping {
   public:
    struct Options {
        Options() {}

        bool is_in_slam_mode_ = true;  // 是否在slam模式下

        /// 关键帧阈值
        double kf_dis_th_ = 2.0;
        double kf_angle_th_ = 15 * M_PI / 180.0;
    };

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    using IVoxType = IVox<3, IVoxNodeType::XYZ, PointType>;

    LaserMapping(Options options = Options());
    ~LaserMapping() {
        scan_down_body_ = nullptr;
        scan_undistort_ = nullptr;
        scan_down_world_ = nullptr;
        LOG(INFO) << "laser mapping deconstruct";
    }

    /// init without ros
    bool Init(const std::string &config_yaml);

    bool Run(bool quiet_sync = false);
    // Internal debug replay bypasses sensor filtering/synchronization exactly once.
    bool RunSynchronized(const MeasureGroup& input);
    using OdometryCallback = std::function<void(const GravityOdometry &)>;
    void SetOdometryCallback(OdometryCallback callback) { odometry_callback_ = std::move(callback); }

    using InputCallback = std::function<void(const MeasureGroup&)>;
    void SetInputCallback(InputCallback callback) { input_callback_ = std::move(callback); }

    // callbacks of lidar and imu
    /// 处理ROS2的点云
    void ProcessPointCloud2(const sensor_msgs::msg::PointCloud2::SharedPtr &msg);

    /// 处理livox的点云
    void ProcessPointCloud2(const livox_ros_driver2::msg::CustomMsg::SharedPtr &msg);

    /// 如果已经做了预处理，也可以直接处理点云
    void ProcessPointCloud2(CloudPtr cloud);

    void ProcessIMU(const lightning::IMUPtr &msg_in);

    /// 保存前端的地图
    void SaveMap();

    void SetUI(std::shared_ptr<ui::PangolinWindow> ui) { ui_ = ui; }

    /// 获取关键帧
    void SetTrackingValid(bool valid) { tracking_valid_ = valid; }
    void SetLoadLevel(int level) { load_level_ = level; }
    Keyframe::Ptr GetKeyframe() const;

    /// 获取激光的状态
    NavState GetState() const { return state_point_; }
    void QuarantineExport();
    bool ExportQuarantined() const;
    bool RecoveryReady() const;
    bool AlignRecoveredFrames();
    size_t TrustedPrefixSize() const { return HistorySize(); }
    bool CanExport() const {
        return !ExportQuarantined() && RecoveryReady() && export_health_.CanSave(witness_.Active() || recovery_.samples != 0 || RelockPending());
    }
    const GravityOdometry& GravityPose() const { return gravity_pose_; }
    double MaxLevelTilt() const;
    bool LevelHeight(double stamp, double& height, Vec3d& body_up, unsigned& segment) const;

    /// 获取IMU状态
    NavState GetIMUState() const;

    // Supported delayed returns in the local odometry frame, consumed once.
    std::pair<CloudPtr, size_t> TakeDelayedSupport() {
        auto result = std::make_pair(std::move(delayed_support_), support_scans_);
        support_scans_ = 0;
        return result;
    }
    CloudPtr GetScanUndist() const { return scan_undistort_; }

    /// 获取最新的点云
    CloudPtr GetRecentCloud();

    std::vector<Keyframe::Ptr> GetAllKeyframes() { return all_keyframes_; }

    /**
     * 计算全局地图
     * @param use_lio_pose
     * @return
     */
    // Only a drained, terminal mapping session may discard the live matching index.
    // Keyframes, detail views and delayed returns remain available for save retries.
    void ReleaseTrackingIndex() {
        ReleaseRecoveryLayer();
        ivox_.reset();
        decltype(nearest_points_){}.swap(nearest_points_);
        decltype(neighborhoods_){}.swap(neighborhoods_);
        decltype(plane_valid_){}.swap(plane_valid_);
    }
    std::vector<Keyframe::Ptr> ExportKeyframes();
    CloudPtr GetGlobalMap(bool use_lio_pose, bool use_voxel = true, float res = 0.1,
                          const std::vector<Keyframe::Ptr> *frames = nullptr);

   private:
    // sync lidar with imu
    bool SyncPackages();
    bool NormalizeRoboSenseClock(PointCloudType &cloud, double &begin, double &end);

    double SupportScore(const std::vector<Vec3f> &rays, const Vec3f &origin,
                        const Mat3f &rotation, size_t split, float radius_sq, IVoxType *fixed = nullptr) const;
    struct HistoryEvidence {
        SE3 trial;
        double live, score, gain;
        bool enough;
    };
    HistoryEvidence CompareHistory(const NavState &state, const SE3 &center, double cutoff,
                                   double radius, const SE3 &fallback);
    double ViewSupport(const Keyframe::Ptr &view, const SE3 &relative) const;
    bool ReacquireView(const NavState &previous);
    bool ReacquireTranslation(const NavState &previous, double span);
    bool CheckHistory(double silence, double match_fraction, bool &history_jump);
    bool PrepareGravityRows(NavState &s, ESKF::CustomObservationModel &obs);
    void ObsModel(NavState &s, ESKF::CustomObservationModel &obs);

    inline void PointBodyToWorld(const PointType &pi, PointType &po) {
        Vec3d p_global(state_point_.rot_ * (state_point_.offset_R_lidar_ * pi.getVector3fMap().cast<double>() +
                                            state_point_.offset_t_lidar_) +
                       state_point_.pos_);

        po.x = p_global(0);
        po.y = p_global(1);
        po.z = p_global(2);
        po.intensity = pi.intensity;
    }

    void MapIncremental(IVoxType *scratch = nullptr);
    IVoxType *QuarantinedLayer(bool keep);
    IVoxType *QuarantinedLayer() const;

    bool LoadParamsFromYAML(const std::string &yaml);

    /// 创建关键帧
    void MakeKF();
    void UpdateIMUPrediction();

   private:
    Options options_;
    InputCallback input_callback_;
    OdometryCallback odometry_callback_;

    /// modules
    IVoxType::Options ivox_options_;
    std::shared_ptr<IVoxType> ivox_ = nullptr;                    // localmap in ivox
    std::shared_ptr<PointCloudPreprocess> preprocess_ = nullptr;  // point cloud preprocess
    std::shared_ptr<ImuProcess> p_imu_ = nullptr;                 // imu process

    /// local map related
    double filter_size_map_min_ = 0;

    /// params
    std::vector<double> extrinT_{3, 0.0};  // lidar-imu translation
    std::vector<double> extrinR_{9, 0.0};  // lidar-imu rotation
    std::string map_file_path_;

    std::vector<Keyframe::Ptr> all_keyframes_;
    Keyframe::Ptr last_kf_ = nullptr;
    int kf_id_ = 0;

    /// point clouds data
    CloudPtr scan_undistort_{new PointCloudType()};   // scan after undistortion
    CloudPtr scan_down_body_{new PointCloudType()};   // downsampled scan in body
    CloudPtr scan_down_world_{new PointCloudType()};  // downsampled scan in world
    std::vector<IVoxType::Neighborhood> neighborhoods_;
    std::vector<char> plane_valid_;  // Plane fit, independent of the residual at a given pose.
    std::vector<PointVector> nearest_points_;         // nearest points of current scan
    std::vector<Vec4f> corr_pts_;                     // inlier pts
    std::vector<Vec4f> corr_norm_;                    // inlier plane norms
    pcl::VoxelGrid<PointType> voxel_scan_;            // voxel filter for current scan

    std::vector<float> residuals_;           // point-to-plane residuals
    std::vector<char> point_selected_surf_;  // selected points
    std::vector<Vec4f> plane_coef_;          // plane coeffs

    std::mutex mtx_buffer_;
    struct ScanTiming { double begin; double end = 0.0; };
    std::deque<ScanTiming> time_buffer_;
    // Regressed packets never share the inertial integration cursor.
    struct DelayedScan { double begin, end; CloudPtr points; };
    std::deque<DelayedScan> delayed_scans_;
    TimedPose prior_scan_start_;
    CloudPtr delayed_support_;
    double support_time_ = -1;
    size_t support_scans_ = 0;
    bool late_history_ = false;
    std::vector<std::pair<Keyframe::Ptr, Keyframe::Ptr>> recovered_map_;
    void CheckDelayedScans(const NavState &previous);
    // Preserve original graph nodes. Select extra real scans only for map/index export.
    bool near_field_ = false;
    std::vector<Keyframe::Ptr> pending_scans_;
    std::vector<std::vector<Keyframe::Ptr>> detail_scans_;
    size_t logged_frames_ = 0;
    // Export-only observations and small tilt increments. One entry per graph node.
    std::vector<std::vector<Keyframe::Ptr>> upper_scans_;
    std::vector<Vec3d> export_tilt_;
    void SelectDetailScans(const Keyframe::Ptr &next);
    int configured_stride_ = 1, load_level_ = 0;
    sampling::StartupSupport startup_;
    bool probe_walls_ = false, tracking_valid_ = false;
    sampling::WallTracker walls_;
    bool adaptive_input_ = false;
    double last_sync_end_ = 0.;
    double last_point_clock_end_ = 0.0;
    double previous_raw_header_ = 0.0;

    std::deque<PointCloudType::Ptr> lidar_buffer_;
    std::deque<lightning::IMUPtr> imu_buffer_;

    /// options
    bool keep_first_imu_estimation_ = false;    // 在没有建立地图前，是否要使用前几帧的IMU状态
    double timediff_lidar_wrt_imu_ = 0.0;
    double last_timestamp_lidar_ = 0;
    double lidar_end_time_ = 0;
    double last_timestamp_imu_ = -1.0;
    double first_lidar_time_ = 0.0;
    bool lidar_pushed_ = false;

    bool enable_skip_lidar_ = true;  // 雷达是否需要跳帧
    int skip_lidar_num_ = 5;         // 每隔多少帧跳一个雷达
    int skip_lidar_cnt_ = 0;

    /// statistics and flags ///
    int scan_count_ = 0;
    int publish_count_ = 0;
    bool flg_first_scan_ = true;
    bool flg_EKF_inited_ = false;
    bool sustained_coast_ = false;
    double lidar_recovery_until_ = 0.;
    double sparse_returns_until_ = 0.;
    double last_lidar_gap_ = 0.;
    double lidar_gap_seconds_ = 0.;
    bool robust_coast_ = false;
    // Only a relative hypothesis and counters survive a return. No point
    // pointers, solver scratch, or submap copy are retained across scans.
    struct Reacquisition {
        int samples = 0, wins = 0;
        double start = 0., advantage = 0.;
        SE3 other_from_live;
    } recovery_;
    double coast_rate_time_ = -1.;
    double coast_yaw_rate_ = 0.;
    unsigned char coast_streak_ = 0;  // debounce intermittent lidar returns
    double lidar_mean_scantime_ = 0.0;
    int scan_num_ = 0;
    int effect_feat_num_ = 0, frame_num_ = 0;

    double last_lidar_time_ = 0;
    sampling::OutageDetector outages_;

    ///////////////////////// EKF inputs and output ///////////////////////////////////////////////////////
    MeasureGroup measures_;  // sync IMU and lidar scan

    ESKF kf_;      // 点云时刻的IMU状态
    ESKF kf_imu_;  // imu 最新时刻的eskf状态

    NavState state_point_;  // ekf current state
    GravityOdometry gravity_pose_;
    MapWitness witness_;
    // Lifespan is one mapping session. Candidates never own map points.
    struct RelockState;
    std::shared_ptr<RelockState> relock_;
    bool ProbeRelock(const NavState &previous, double span, double coverage);
    bool GuardRelock(double span, double support, bool &jumped, bool &continuation);
    bool RelockPending() const;
    void ObserveIslandIMU(bool coasted);
    IVoxType *TrackingTarget() const;
    void ReleaseRecoveryLayer();
    IVoxType *RecoveryLayer() const;
    size_t HistorySize() const;
    void RememberFix(double support);
    bool UpdateLevel(bool trusted);

    int pending_view_origin_ = -1;
    TiltEvidence tilt_evidence_;
    ExportHealth export_health_;
    // Transient odometry only. No scan, keyframe pointer or graph ownership.
    struct MotionAnchor {
        double timestamp_;
        SO3 rot_;
        Vec3d pos_;
        double coast;
        MotionAnchor(const NavState &s, double duration)
            : timestamp_(s.timestamp_), rot_(s.rot_), pos_(s.pos_), coast(duration) {}
    };
    std::deque<MotionAnchor> motion_;
    void UpdateMotion(bool jumped);
    NavState predicted_tilt_;

    Vec3d pos_lidar_;  // lidar position after eskf update
    SO3 euler_cur_;    // rotation in euler angles
    bool extrinsic_est_en_ = true;
    bool use_aa_ = false;  // use anderson acceleration?

    std::shared_ptr<ui::PangolinWindow> ui_ = nullptr;
};

}  // namespace lightning

#endif  // FASTER_LIO_LASER_MAPPING_H
