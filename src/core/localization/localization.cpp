#include <cstdlib>
#include <pcl/common/transforms.h>
#include <pcl_conversions/pcl_conversions.h>
#include <future>
#include "core/localization/initialization_window.h"
#include "core/localization/continuity.h"
#include "core/lio/scan_budget.h"

#include "core/localization/lidar_loc/lidar_loc.h"
#include "core/localization/localization.h"
#include "core/localization/global_localization.h"
#include "core/lio/laser_mapping.h"
#include "core/localization/pose_graph/pgo.h"
#include "io/yaml_io.h"
#include "ui/pangolin_window.h"
#include "utils/console.h"

namespace lightning::loc {

struct Localization::GlobalState {
    std::unique_ptr<GlobalLocalization> search;
    std::future<GlobalLocalization::Result> pending;
    SE3 query_lio;
    InitializationWindow votes;
    double last_query_stamp = -1, last_scan = -1;
    double retry_until = -1;
    bool discard_pending = false;
    bool fast_followup = false;
    bool manual = false, initialized = false;
    std::string config, directory;
    int misses = 0;
    double last_lio = -1.;
    bool recovering = false, guarded = false;
    OutputContinuity scan_output, tf_output;
};

// ！ 构造函数
Localization::Localization(Options options) { options_ = options; }
Localization::~Localization() { Finish(); }

// ！初始化函数
bool Localization::Init(const std::string& yaml_path, const std::string& global_map_path) {
    UL lock(global_mutex_);
    if (lidar_loc_ != nullptr) {
        // 若已经启动，则变为初始化
        Finish();
    }

    YAML_IO yaml(yaml_path);
    options_.with_ui_ = yaml.GetValue<bool>("system", "with_ui");

    /// lidar odom前端
    LaserMapping::Options opt_lio;
    opt_lio.is_in_slam_mode_ = false;

    lio_ = std::make_shared<LaserMapping>(opt_lio);
    if (!lio_->Init(yaml_path)) {
        LOG(ERROR) << "failed to init lio";
        return false;
    }

    /// 激光定位
    LidarLoc::Options lidar_loc_options;
    lidar_loc_options.update_dynamic_cloud_ = yaml.GetValue<bool>("lidar_loc", "update_dynamic_cloud");
    lidar_loc_options.force_2d_ = yaml.GetValue<bool>("lidar_loc", "force_2d");
    lidar_loc_options.map_option_.enable_dynamic_polygon_ = false;
    lidar_loc_options.map_option_.map_path_ = global_map_path;
    lidar_loc_options.allow_default_initialization_ = !options_.global_init_;
    lidar_loc_ = std::make_shared<LidarLoc>(lidar_loc_options);

    if (options_.with_ui_) {
        ui_ = std::make_shared<ui::PangolinWindow>();
        ui_->SetCurrentScanSize(10);
        ui_->Init();

        lidar_loc_->SetUI(ui_);

        // lio_->SetUI(ui_);
    }

    if (!lidar_loc_->Init(yaml_path)) return false;
    if (options_.global_init_) {
        global_.reset(new GlobalState);
        global_->config = yaml_path;
        global_->directory = global_map_path;
        global_->guarded = std::getenv("LF_EXPERIMENT_LOAD_BUDGET") &&
                           !lidar_loc_options.force_2d_ && !lidar_loc_options.update_dynamic_cloud_;
        global_->search.reset(new GlobalLocalization);
        if (!global_->search->Init(yaml_path, global_map_path)) return false;
    }
    if (!options_.trajectory_path_.empty()) {
        trajectory_.open(options_.trajectory_path_);
        if (!trajectory_) { LOG(ERROR) << "Cannot open trajectory file"; return false; }
        trajectory_ << std::setprecision(17);
    }

    CreatePoseGraph();

    ///  各模块的异步调用
    options_.loc_on_kf_ = yaml.GetValue<bool>("lidar_loc", "loc_on_kf");
    options_.max_frequency_ = YAML::LoadFile(yaml_path)["lidar_loc"]["max_frequency"].as<double>(5.0);
    if (!std::isfinite(options_.max_frequency_) || options_.max_frequency_ <= 0) {
        LOG(ERROR) << "lidar_loc.max_frequency must be positive";
        return false;
    }

    console::State(options_.global_init_ ? "searching map" : "initializing localization");
    return true;
}

// A reset must also discard incremental solver state, extrapolation queues
// and smoothing history. Called only on initial setup or with the global lock.
void Localization::CreatePoseGraph() {
    loc_result_ = LocalizationResult{};
    pgo_ = std::make_shared<PGO>();
    pgo_->SetDebug(false);
    pgo_->SetHighFrequencyGlobalOutputHandleFunction([this](const LocalizationResult& res) {
        if (global_ && global_->guarded && !global_->manual &&
            (global_->recovering || OutputContinuity::Stale(res.timestamp_, global_->last_lio))) {
            if (loc_result_.valid_) LOG(WARNING) << "Pausing stale global pose until LiDAR returns";
            loc_result_.valid_ = false;
            return;
        }
        loc_result_ = res;
        if (global_ && !global_->manual && global_->guarded && loc_result_.valid_) {
            global_->tf_output.Apply(res.timestamp_, loc_result_.pose_);
        }

        if (tf_callback_ && loc_result_.valid_) {
            tf_callback_(loc_result_.ToGeoMsg());
        }

        if (ui_) {
            ui_->UpdateNavState(loc_result_.ToNavState());
            ui_->UpdateRecentPose(loc_result_.pose_);
        }
    });
}

void Localization::SetBacklog(size_t count, size_t bytes) {
    if (!options_.online_mode_) return;
    const int next = sampling::StablePressure(load_level_, count, bytes, quiet_scans_, last_match_valid_);
    lio_->SetTrackingValid(last_match_valid_);
    if (next == load_level_) return;
    load_level_ = next;
    lio_->SetLoadLevel(next);
    LOG(INFO) << "Localization budget level=" << next << " messages=" << count << " bytes=" << bytes;
}

void Localization::ProcessLidarMsg(const sensor_msgs::msg::PointCloud2::SharedPtr cloud) {
    UL lock(global_mutex_);
    if (lidar_loc_ == nullptr || lio_ == nullptr || pgo_ == nullptr) {
        return;
    }

    ++lidar_messages_;
    if (!options_.online_mode_) console::ReceivedLidar();
    // Use exactly the same preprocessing and time buffering as mapping.
    lio_->ProcessPointCloud2(cloud);
    ProcessBufferedLidar();
}

void Localization::ProcessLivoxLidarMsg(const livox_ros_driver2::msg::CustomMsg::SharedPtr cloud) {
    UL lock(global_mutex_);
    if (lidar_loc_ == nullptr || lio_ == nullptr || pgo_ == nullptr) {
        return;
    }

    ++lidar_messages_;
    if (!options_.online_mode_) console::ReceivedLidar();
    lio_->ProcessPointCloud2(cloud);
    ProcessBufferedLidar();
}

// Called under global_mutex_, with no recognition worker in flight.
// Never use an old graph constraint to validate a new map hypothesis.
void Localization::RequestRelocalization(double stamp) {
    LOG(WARNING) << "Automatic relocalization requested " << std::setprecision(16) << stamp;
    global_->recovering = true;
    global_->initialized = global_->fast_followup = global_->discard_pending = false;
    global_->last_query_stamp = global_->last_scan = global_->retry_until = -1.;
    global_->votes.Reset();
    global_->search.reset();
    last_match_valid_ = false;
    lidar_loc_->SetViews(nullptr);
    CreatePoseGraph();
}

void Localization::ProcessBufferedLidar(bool quiet_sync) {
    if (!lio_->Run(quiet_sync)) {
        return;
    }

    auto lo_state = lio_->GetState();
    if (global_ && global_->guarded && !global_->manual) {
        // Detect loss at the odometry boundary, independent of the load
        // controller's NDT cadence. Even a locally converged match can be in
        // the wrong corridor after the synchronized IMU history runs out.
        if (global_->initialized && !global_->pending.valid() && global_->last_lio >= 0. &&
            lo_state.timestamp_ - global_->last_lio > 2.) {
            RequestRelocalization(lo_state.timestamp_);
        }
        global_->last_lio = lo_state.timestamp_;
    }

    // The IMU predictor is first anchored by this scan. Supply that exact anchor
    // before matching; later IMU callbacks provide the prediction history.
    if (last_match_time_ < 0 || (global_ && global_->recovering && global_->last_scan < 0.)) {
        lidar_loc_->ProcessDR(lo_state);
        pgo_->ProcessDR(lo_state);
    }

    lidar_loc_->ProcessLO(lo_state);
    pgo_->ProcessLidarOdom(lo_state);

    // Keep odometry at sensor rate; bound only the more expensive map match.
    const double rate = last_match_valid_ && load_level_
                            ? std::min(options_.max_frequency_, load_level_ == 1 ? 10. / 3. : 2.)
                            : options_.max_frequency_;
    // Drain a completed final vote on the next real scan. Never increase
    // tracking frequency or wait on an unfinished recognition worker.
    const bool ready = global_ && !global_->initialized && !global_->manual &&
                       global_->fast_followup && global_->votes.Count() == 2 &&
                       global_->pending.valid() &&
                       global_->pending.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
    if (!ready && last_match_time_ >= 0 && lo_state.timestamp_ >= last_match_time_ &&
        lo_state.timestamp_ - last_match_time_ < 1.0 / rate - 1e-3) {
        if (last_match_valid_ && !load_level_)
            lidar_loc_->RememberView(lio_->GetScanUndist(), lo_state);
        return;
    }

    // LOG(INFO) << "LO pose: " << std::setprecision(12) << lo_state.timestamp_ << " "
    //           << lo_state.GetPose().translation().transpose();

    /// 获得lio的关键帧
    if (options_.loc_on_kf_) {
        auto kf = lio_->GetKeyframe();
        if (kf == lio_kf_) {
            /// 关键帧未更新，那就只更新IMU状态

            // auto dr_state = lio_->GetState();
            // lidar_loc_->ProcessDR(dr_state);
            // pgo_->ProcessDR(dr_state);
            return;
        }

        lio_kf_ = kf;

        auto scan = lio_->GetScanUndist();

        LidarLocProcCloud(scan);
    } else {
        auto scan = lio_->GetScanUndist();

        LidarLocProcCloud(scan);
    }
}

void Localization::LidarLocProcCloud(CloudPtr scan_undist) {
    last_match_time_ = lio_->GetState().timestamp_;
    if (!TryGlobalInitialization(scan_undist)) {
        ++match_count_;
        console::State("searching map: waiting for confirmation");
        LOG(INFO) << "Global initialization waiting for an unambiguous, repeatable match";
        return;
    }
    lidar_loc_->SetDelayedSupport(lio_->TakeDelayedSupport());
    lidar_loc_->ProcessCloud(scan_undist, lio_->GetState().timestamp_);

    auto res = lidar_loc_->GetLocalizationResult();
    last_match_valid_ = res.lidar_loc_valid_;
    if (global_ && !global_->manual && !global_->initialized) {
        global_->initialized = res.lidar_loc_valid_;
        if (!global_->initialized) global_->votes.Reset();
        else if (global_->recovering) {
            LOG(INFO) << "Automatic relocalization confirmed " << std::setprecision(16) << res.timestamp_;
            global_->recovering = false;
            global_->misses = 0;
        }
    }
    LOG(INFO) << "Localization match: valid=" << res.lidar_loc_valid_ << ", confidence=" << res.confidence_;
    ++match_count_;
    const auto graph_match = res;
    if (global_ && global_->guarded && !global_->manual && global_->initialized) {
        if (res.lidar_loc_valid_) {
            global_->misses = 0;
            if (global_->scan_output.Apply(res.timestamp_, res.pose_)) {
                LOG(INFO) << "Bounded map output " << std::setprecision(17) << res.timestamp_
                          << " " << graph_match.pose_.translation().transpose() << " "
                          << graph_match.pose_.unit_quaternion().coeffs().transpose();
            }
        } else if (++global_->misses >= 4 && !global_->pending.valid()) {
            RequestRelocalization(last_match_time_);
            return;
        }
    }
    const auto position = res.pose_.translation();
    console::Match(res.lidar_loc_valid_, res.confidence_, position.x(), position.y(), position.z());
    if (res.lidar_loc_valid_) {
        ++valid_match_count_;
        // NDT returns map_T_lidar for this deskewed scan, at its scan-end time.
        if (visualization_callback_) visualization_callback_(res.timestamp_, res.pose_, scan_undist);
        if (trajectory_) {
            const auto t = res.pose_.translation();
            const auto q = res.pose_.unit_quaternion();
            trajectory_ << res.timestamp_ << ' ' << t.x() << ' ' << t.y() << ' ' << t.z()
                        << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
        }
    }
    pgo_->ProcessLidarLoc(graph_match);

    if (ui_) {
        // Twi with Til, here pose means Twl, thus Til=I
        ui_->UpdateScan(scan_undist, res.pose_);
    }

    if (loc_state_callback_) {
        auto loc_state = std::make_shared<std_msgs::msg::Int32>();
        loc_state->data = static_cast<int>(res.status_);
        LOG(INFO) << "loc_state: " << loc_state->data;
        loc_state_callback_(*loc_state);
    }
}

bool Localization::TryGlobalInitialization(const CloudPtr& scan) {
    if (!global_) return true;
    if (global_->manual || global_->initialized) {
        // Release the initial search map and index. Keep only place descriptors
        // for automatic tracking, once the owned worker has finished.
        if ((!global_->pending.valid() ||
            global_->pending.wait_for(std::chrono::seconds(0)) == std::future_status::ready) && global_->search) {
            global_->pending = std::future<GlobalLocalization::Result>();
            if (global_->initialized && !global_->manual) {
                global_->search->FinishSearch();
                lidar_loc_->SetViews(std::move(global_->search));
            } else global_->search.reset();
        }
        return true;
    }
    auto& state = *global_;
    const auto lo = lio_->GetState();
    // Both the query pose and propagation use LiDAR coordinates at scan end.
    const SE3 local_lidar = lo.GetPose() * SE3(lo.offset_R_lidar_, lo.offset_t_lidar_);
    const double now = lo.timestamp_;
    if (!std::isfinite(now) || !local_lidar.matrix().allFinite() || now < state.last_scan) {
        state.votes.Reset();
        state.discard_pending = state.pending.valid();
        state.last_query_stamp = state.last_scan = state.retry_until = -1;
        LOG(WARNING) << "Global initialization reset on invalid odometry or time regression";
        return false;
    }
    state.last_scan = now;
    auto consume = [&]() {
        const auto candidate = state.pending.get();
        state.fast_followup = false;
        if (state.discard_pending || !candidate.valid) {
            state.votes.Reset();
            // One bounded burst after rejection, followed by a cooldown if
            // the scene remains ambiguous. Never retain a rejected vote.
            if (!state.discard_pending && (state.retry_until < 0 || now >= state.retry_until + 2.0))
                state.retry_until = now + 1.6;
        } else {
            state.votes.Observe(state.last_query_stamp, now, state.query_lio, candidate.pose, candidate.clear_lead);
            // Confidence only schedules another view, never accepts a pose.
            // Keep the third exhaustive search, anchor and live scan recheck.
            state.fast_followup = options_.online_mode_ && std::getenv("LF_EXPERIMENT_LOAD_BUDGET") &&
                                  state.votes.Count() > 0 && candidate.confidence >= 2.4;
            LOG(INFO) << "Global initialization confirmation " << state.votes.Count() << "/3";
        }
        state.discard_pending = false;
    };
    // Drain first, so the current scan can be the next independent view.
    // A clock reset invalidates the outstanding result without blocking the IMU.
    if (state.pending.valid() &&
        state.pending.wait_for(std::chrono::seconds(0)) == std::future_status::ready) consume();
    const bool early = state.votes.EarlyThirdView();
    const double interval = (early || (state.fast_followup && state.votes.Count()) || now < state.retry_until) ? .18 : (state.votes.Count() ? .35 : .5);
    if (state.votes.Count() < 3 && !state.pending.valid() &&
        (state.last_query_stamp < 0 || now - state.last_query_stamp >= interval)) {
        if (early) LOG(INFO) << "Global initialization requesting early third view";
        state.last_query_stamp = now;
        state.query_lio = local_lidar;
        CloudPtr owned(new PointCloudType(*scan));
        // During cooldown restore the full search even for provisional
        // votes: a real match may repeatedly lie outside the descriptor head.
        const bool cooldown = state.retry_until >= 0 && now >= state.retry_until;
        const bool exhaustive = state.votes.Count() >= 2 || cooldown ||
                                std::getenv("LF_EXPERIMENT_FULL_PROPOSALS");
        state.pending = std::async(options_.online_mode_ ? std::launch::async : std::launch::deferred,
                                   [&state, owned, exhaustive]() {
            // The worker owns the only write while a search is pending.
            // A missing map returns an invalid vote and may be retried later.
            if (!state.search) {
                auto next = std::make_unique<GlobalLocalization>();
                if (!next->Init(state.config, state.directory)) return GlobalLocalization::Result{};
                state.search = std::move(next);
            }
            return state.search->Search(owned, exhaustive);
        });
        if (!options_.online_mode_) consume();
    }
    if (state.votes.Count() < 3) return false;
    // Revalidate on the latest scan. Never publish the older worker result as
    // though it belonged to a newer scan, and never use the map-start fallback.
    lidar_loc_->SetInitialPose(state.votes.Predict(local_lidar), state.votes.Anchor(local_lidar));
    return true;
}

void Localization::ProcessIMUMsg(IMUPtr imu) {
    UL lock(global_mutex_);

    if (lidar_loc_ == nullptr || lio_ == nullptr || pgo_ == nullptr) {
        return;
    }

    double this_imu_time = imu->timestamp;
    if (last_imu_time_ > 0 && this_imu_time < last_imu_time_) {
        LOG(WARNING) << "IMU 时间异常：" << this_imu_time << ", last: " << last_imu_time_;
    }
    last_imu_time_ = this_imu_time;

    /// 里程计处理IMU
    ++imu_messages_;
    if (!options_.online_mode_) console::ReceivedImu();
    lio_->ProcessIMU(imu);
    if (options_.online_mode_) ProcessBufferedLidar(true);

    /// 这里需要 IMU predict，否则没法process DR了
    auto dr_state = lio_->GetIMUState();

    if (!dr_state.pose_is_ok_) {
        return;
    }

    // /// 停车判定
    // constexpr auto kThVbrbStill = 0.05;  // 0.08;
    // constexpr auto kThOmegaStill = 0.05;

    // if (dr_state.GetVel().norm() < kThVbrbStill && imu->angular_velocity.norm() < kThOmegaStill) {
    //     dr_state.is_parking_ = true;
    //     dr_state.SetVel(Vec3d::Zero());
    // }

    /// 如果没有odm, 用lio替代DR

    // LOG(INFO) << "dr state: " << std::setprecision(12) << dr_state.timestamp_ << " "
    //           << dr_state.GetPose().translation().transpose()
    //           << ", q=" << dr_state.GetPose().unit_quaternion().coeffs().transpose();

    lidar_loc_->ProcessDR(dr_state);
    pgo_->ProcessDR(dr_state);
}

// void Localization::ProcessOdomMsg(const nav_msgs::msg::Odometry::SharedPtr odom_msg) {
//     UL lock(global_mutex_);
//
//     if (lidar_loc_ == nullptr || lio_ == nullptr || pgo_ == nullptr) {
//         return;
//     }
//     double this_odom_time = ToSec(odom_msg->header.stamp);
//     if (last_odom_time_ > 0 && this_odom_time < last_odom_time_) {
//         LOG(WARNING) << "Odom Time Abnormal:" << this_odom_time << ", last: " << last_odom_time_;
//     }
//     last_odom_time_ = this_odom_time;
//
//     lio_->ProcessOdometry(odom_msg);
//
//     if (!lio_->GetbOdomHF()) {
//         return;
//     }
//
//     auto dr_state = lio_->GetStateHF(mapping::FasterLioMapping::kHFStateOdomFiltered);
//
//     constexpr auto kThVbrbStill = 0.03;  // 0.08;
//     constexpr auto kThOmegaStill = 0.03;
//     if (dr_state.Getvwi().norm() < kThVbrbStill && dr_state.Getwii().norm() < kThOmegaStill) {
//         dr_state.is_parking_ = true;
//         dr_state.Setvwi(Vec3d::Zero());
//         dr_state.Setwii(Vec3d::Zero());
//     }
//
//     lidar_loc_->ProcessDR(dr_state);
//     pgo_->ProcessDR(dr_state);
// }

void Localization::Finish() {
    if (finished_) return;
    finished_ = true;
    if (global_ && global_->pending.valid()) global_->pending.wait();
    if (lidar_loc_) lidar_loc_->Finish();
    if (ui_) ui_->Quit();
    trajectory_.close();
    LOG(INFO) << "Localization complete: matches=" << match_count_ << ", valid=" << valid_match_count_
              << ", lidar=" << lidar_messages_ << ", imu=" << imu_messages_;
}

void Localization::SetExternalPose(const Eigen::Quaterniond& q, const Eigen::Vector3d& t) {
    UL lock(global_mutex_);
    const double norm = q.norm();
    if (!q.coeffs().allFinite() || !t.allFinite() || !std::isfinite(norm) || norm < 1e-6) {
        LOG(ERROR) << "Initial pose must have finite coordinates and a nonzero quaternion";
        return;
    }
    /// 设置外部重定位的pose
    if (lidar_loc_) {
        if (global_) {
            global_->manual = true;
            global_->recovering = false;
        }
        lidar_loc_->SetViews(nullptr);
        lidar_loc_->SetInitialPose(SE3(q.normalized(), t));
        last_match_time_ = -1;
    }
}

void Localization::SetTFCallback(Localization::TFCallback&& callback) { tf_callback_ = callback; }

}  // namespace lightning::loc
