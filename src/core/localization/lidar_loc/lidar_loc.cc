#include <algorithm>
#include "core/localization/initialization_window.h"
#include <cstdlib>
#include <type_traits>
#include <execution>

#include <pcl/common/transforms.h>
#include <pcl/filters/passthrough.h>
#include <pcl/io/pcd_io.h>
#include <pcl/pcl_base.h>
#include <pcl/registration/ndt.h>

#include "tracking_index.h"
#include "core/localization/global_localization.h"
#include "pclomp/ndt_omp_impl.hpp"
#include "pclomp/voxel_grid_covariance_omp_impl.hpp"

#include "core/localization/lidar_loc/lidar_loc.h"
#include "glog/logging.h"
#include "io/file_io.h"
#include "io/yaml_io.h"
#include "ui/pangolin_window.h"
#include "utils/timer.h"
#include "utils/pointcloud_utils.h"

namespace lightning::loc {

namespace {
// Evaluate a candidate on the same seven NDT cells used by the tracker.
template <class Ndt>
double TrackingScore(Ndt& ndt, const CloudPtr& cloud, const SE3& pose) {
    auto& grid = ndt.getTargetGrid();
    const double outliers = ndt.getOulierRatio();
    const double c1 = 10. * (1. - outliers), c2 = outliers / std::pow(ndt.getResolution(), 3);
    const double d3 = -std::log(c2), d1 = -std::log(c1 + c2) - d3;
    const double d2 = -2. * std::log((-std::log(c1 * std::exp(-.5) + c2) - d3) / d1);
    std::vector<typename std::decay_t<decltype(grid)>::LeafConstPtr> leaves;
    double score = 0.;
    for (const auto& p : cloud->points) {
        const Vec3d v(p.x, p.y, p.z);
        if (!v.allFinite()) continue;
        const Vec3d q = pose * v;
        PointType query{};
        query.x = q.x();
        query.y = q.y();
        query.z = q.z();
        grid.getNeighborhoodAtPoint7(query, leaves);
        for (auto leaf : leaves) {
            const Vec3d diff = q - leaf->mean_;
            const double w = std::exp(-.5 * d2 * diff.dot(leaf->getInverseCov() * diff));
            if (d2 * w >= 0 && d2 * w <= 1) score -= d1 * w;
        }
    }
    return cloud->empty() ? 0. : score / cloud->size();
}

// Use geometry that is too sparse to form a well-conditioned NDT cell.
// Arbitrate conflicting NDT and odometry-seeded estimates on the same scan.
// A missing neighbour contributes zero to the score for either hypothesis.
bool PreferFineGeometry(const TrackingIndex& tree, const CloudPtr& cloud,
                        const SE3& coarse, const SE3& fine, bool stable_prior) {
    if (!coarse.matrix().allFinite() || !fine.matrix().allFinite()) return false;
    int valid = 0, coarse_inliers = 0, fine_inliers = 0;
    double coarse_score = 0., fine_score = 0.;
    size_t index;
    float distance;
    auto accumulate = [&](const Vec3d& q, int& inliers, double& score) {
        PointType query{};
        query.x = q.x();
        query.y = q.y();
        query.z = q.z();
        if (!tree.nearest(query, index, distance) || distance > .25 * .25) return;
        if (distance < .15 * .15) ++inliers;
        score += 1. / (1. + distance / (.09 * .09));
    };
    for (const auto& p : cloud->points) {
        const Vec3d xyz(p.x, p.y, p.z);
        if (!xyz.allFinite() || xyz.squaredNorm() > 35. * 35.) continue;
        ++valid;
        accumulate(coarse * xyz, coarse_inliers, coarse_score);
        accumulate(fine * xyz, fine_inliers, fine_score);
    }
    if (fine_inliers < 40 || fine_inliers < .20 * valid) return false;
    if (fine_inliers > coarse_inliers && fine_score > 1.05 * coarse_score) return true;
    // A short, reliable LO prediction may break a near-tie when NDT
    // rotates sharply away from it. Never use it to override a lost match.
    return stable_prior && fine_inliers >= .85 * coarse_inliers && fine_score >= .85 * coarse_score;
}

// Fit small corrections around the live odometry prediction, never a saved pose.
bool RefineTracking(const TrackingIndex& tree, const CloudPtr& cloud,
                    const SE3& prediction, SE3& result, bool rapid_turn) {
    using V6 = Eigen::Matrix<double, 6, 1>;
    using H6 = Eigen::Matrix<double, 6, 6>;
    if (tree.empty() || !prediction.matrix().allFinite()) return false;
    // Translation and rotation regularization, in the sensor-centred frame.
    V6 prior;
    prior << 30., 30., 30., 900., 900., 900.;
    // Give moderately displaced matches more weight while strengthening the
    // odometry prior. The nearest-neighbour cutoff stays at 25 cm.
    // Keep the failure path and NDT acceptance criteria unchanged.
    const char* trust = std::getenv("LF_EXPERIMENT_TRACKING_TRUST");
    const bool regularize = trust && std::string(trust) == "1";
    if (regularize) prior *= 2.;
    // During a rapid turn, stabilize the point fit with the latest LO increment.
    // A persistent disagreement in ordinary motion must remain observable.
    if (rapid_turn) {
        prior.head<3>() *= 2.;
        prior.tail<3>() *= 12.;
    }
    const double scale2 = regularize ? .12 * .12 : .09 * .09;
    SE3 pose = prediction;
    size_t index;
    float distance;
    for (int step = 0; step < 8; ++step) {
        H6 H = H6::Zero();
        V6 b = V6::Zero();
        int support = 0;
        const Eigen::Matrix3d R = pose.so3().matrix();
        for (const auto& p : cloud->points) {
            const Vec3d v(p.x, p.y, p.z);
            if (!v.allFinite() || v.squaredNorm() > 35. * 35.) continue;
            const Vec3d r = R * v;
            const Vec3d q = pose.translation() + r;
            PointType query{};
            query.x = q.x();
            query.y = q.y();
            query.z = q.z();
            if (!tree.nearest(query, index, distance) || distance > .25 * .25) continue;
            const auto* match = tree.point(index);
            const Vec3d error = q - Vec3d(match[0], match[1], match[2]);
            const double w = 1. / (1. + error.squaredNorm() / scale2);
            const Eigen::Matrix3d cross = SO3::hat(r);
            H.topLeftCorner<3, 3>().diagonal().array() += w;
            H.bottomLeftCorner<3, 3>() += w * cross;
            H.bottomRightCorner<3, 3>().noalias() += w * (cross * cross.transpose());
            b.head<3>() += w * error;
            b.tail<3>() += w * r.cross(error);
            ++support;
        }
        if (support < 40) return false;
        V6 offset;
        offset << pose.translation() - prediction.translation(), (pose.so3() * prediction.so3().inverse()).log();
        H.diagonal() += prior;
        b += prior.cwiseProduct(offset);
        const V6 dx = -H.ldlt().solve(b);
        if (!dx.allFinite() || dx.head<3>().norm() > .2 || dx.tail<3>().norm() > .05) return false;
        pose = SE3(SO3::exp(dx.tail<3>()) * pose.so3(), pose.translation() + dx.head<3>());
        if (dx.head<3>().norm() < .001 && dx.tail<3>().norm() < .0002) break;
    }
    result = pose;
    return true;
}
}  // namespace

LidarLoc::LidarLoc(LidarLoc::Options options) : options_(options) {
    pcl_ndt_.reset(new NDTType());
    pcl_ndt_->setResolution(1.0);
    pcl_ndt_->setNeighborhoodSearchMethod(pclomp::DIRECT7);
    pcl_ndt_->setStepSize(0.1);
    pcl_ndt_->setTransformationEpsilon(0.01);
    pcl_ndt_->setMaximumIterations(20);
    pcl_ndt_->setNumThreads(4);

    pcl_ndt_rough_.reset(new NDTType());
    pcl_ndt_rough_->setResolution(5.0);
    pcl_ndt_rough_->setNeighborhoodSearchMethod(pclomp::DIRECT7);
    pcl_ndt_rough_->setStepSize(0.5);
    pcl_ndt_rough_->setTransformationEpsilon(0.05);
    pcl_ndt_rough_->setMaximumIterations(20);
    pcl_ndt_rough_->setNumThreads(4);

    pcl_icp_.reset(new ICPType());
    pcl_icp_->setMaximumIterations(4);
    pcl_icp_->setTransformationEpsilon(0.01);

    LOG(INFO) << "match name is NDT_OMP"
              << ", MaximumIterations is: " << pcl_ndt_->getMaximumIterations();
}

LidarLoc::~LidarLoc() {
    recover_pose_out_.close();
}

bool LidarLoc::Init(const std::string& config_path) {
    YAML_IO yaml(config_path);
    options_.map_option_.enable_dynamic_polygon_ = yaml.GetValue<bool>("maps", "with_dyn_area");
    options_.map_option_.max_pts_in_dyn_chunk_ = yaml.GetValue<int>("maps", "max_pts_dyn_chunk");
    options_.map_option_.load_map_size_ = yaml.GetValue<int>("maps", "load_map_size");
    options_.map_option_.unload_map_size_ = yaml.GetValue<int>("maps", "unload_map_size");

    options_.update_kf_dis_ = yaml.GetValue<double>("lidar_loc", "update_kf_dis");
    options_.update_lidar_loc_score_ = yaml.GetValue<double>("lidar_loc", "update_lidar_loc_score");
    options_.min_init_confidence_ = yaml.GetValue<float>("lidar_loc", "min_init_confidence");
    options_.min_tracking_confidence_ =
        YAML::LoadFile(config_path)["lidar_loc"]["min_tracking_confidence"].as<float>(1.0);
    options_.scan_voxel_size_ = yaml.GetValue<float>("fasterlio", "filter_size_scan");

    options_.filter_z_min_ = yaml.GetValue<double>("lidar_loc", "filter_z_min");
    options_.filter_z_max_ = yaml.GetValue<double>("lidar_loc", "filter_z_max");
    options_.filter_intensity_min_ = yaml.GetValue<double>("lidar_loc", "filter_intensity_min");
    options_.filter_intensity_max_ = yaml.GetValue<double>("lidar_loc", "filter_intensity_max");
    options_.lidar_loc_odom_th_ = yaml.GetValue<double>("lidar_loc", "lidar_loc_odom_th");

    options_.init_with_fp_ = options_.allow_default_initialization_ && yaml.GetValue<bool>("lidar_loc", "init_with_fp");
    options_.enable_parking_static_ = yaml.GetValue<bool>("lidar_loc", "enable_parking_static");
    options_.enable_icp_adjust_ = yaml.GetValue<bool>("lidar_loc", "enable_icp_adjust");
    options_.with_height_ = yaml.GetValue<bool>("loop_closing", "with_height");
    options_.try_self_extrap_ = yaml.GetValue<bool>("lidar_loc", "try_self_extrap");

    lidar_loc::grid_search_angle_step = yaml.GetValue<double>("lidar_loc", "grid_search_angle_step");
    lidar_loc::grid_search_angle_range = yaml.GetValue<double>("lidar_loc", "grid_search_angle_range");

    LOG(INFO) << "min init confidence: " << options_.min_init_confidence_;

    std::string map_policy = yaml.GetValue<std::string>("maps", "dyn_cloud_policy");
    if (map_policy == "short") {
        options_.map_option_.policy_ = TiledMap::DynamicCloudPolicy::SHORT;
    } else if (map_policy == "long") {
        options_.map_option_.policy_ = TiledMap::DynamicCloudPolicy::LONG;
    } else if (map_policy == "persistent") {
        options_.map_option_.policy_ = TiledMap::DynamicCloudPolicy::PERSISTENT;
    }

    options_.map_option_.delete_when_unload_ = yaml.GetValue<bool>("maps", "delete_when_unload");
    options_.map_option_.load_dyn_cloud_ = yaml.GetValue<bool>("maps", "load_dyn_cloud");
    options_.map_option_.save_dyn_when_quit_ = yaml.GetValue<bool>("maps", "save_dyn_when_quit");
    options_.map_option_.save_dyn_when_unload_ = yaml.GetValue<bool>("maps", "save_dyn_when_unload");

    if (options_.recognition_only_ &&
        (options_.map_option_.load_dyn_cloud_ || options_.map_option_.enable_dynamic_polygon_ ||
         options_.update_dynamic_cloud_)) {
        options_.recognition_only_ = false;
    }
    // On decimated localization scans, a second point fit from the odometry
    // seed can pull a good NDT solution off the map. Keep the original NDT
    // confidence tests and DR recovery, and avoid building the unused index.
    const char* refine = std::getenv("LF_EXPERIMENT_TRACKING_POINTS");
    const bool decimated = std::getenv("LF_EXPERIMENT_LOAD_BUDGET") &&
                           YAML::LoadFile(config_path)["fasterlio"]["skip_lidar_num"].as<int>(0) >= 2;
    bounded_tracking_ = refine && std::string(refine) == "1" && std::getenv("LF_EXPERIMENT_LOAD_BUDGET") &&
                        !options_.force_2d_ && !options_.enable_icp_adjust_;
    held_innovation_ = false;
    refine_tracking_ = refine && std::string(refine) == "1" && !decimated;
    warm_target_ = std::getenv("LF_EXPERIMENT_WARM_TARGET") && refine_tracking_ &&
                   !options_.recognition_only_ && !options_.enable_icp_adjust_ && !options_.update_dynamic_cloud_ &&
                   !options_.map_option_.load_dyn_cloud_ && !options_.map_option_.enable_dynamic_polygon_ &&
                   options_.map_option_.load_map_size_ == 2 && options_.map_option_.unload_map_size_ == 4;
    map_ = std::make_shared<TiledMap>(options_.map_option_);
    if (!warm_target_ && !ui_ && refine && std::string(refine) == "1" &&
        (refine_tracking_ || options_.recognition_only_) &&
        !options_.enable_icp_adjust_ && !options_.update_dynamic_cloud_ &&
        !options_.map_option_.load_dyn_cloud_ && !options_.map_option_.enable_dynamic_polygon_) {
        map_->UseStaticXYZ();
    }
    if (!map_->LoadMapIndex()) return false;

    auto fps = map_->GetAllFP();
    if (!fps.empty()) {
        map_->LoadOnPose(fps.front().pose_);
        /// 更新一次地图，保证有初始数据
        RefreshMap();
    }

    /// load recover pose if exist
    if (PathExists(options_.recover_pose_path_)) {
        std::ifstream fin(options_.recover_pose_path_);
        double data[7] = {0, 0, 0, 0, 0, 0, 1};
        for (int i = 0; i < 7; ++i) {
            fin >> data[i];
        }

        SE3 pose(Quatd(data[6], data[3], data[4], data[5]), Vec3d(data[0], data[1], data[2]));
        FunctionalPoint fp_recover;
        fp_recover.name_ = "recover";
        fp_recover.pose_ = pose;
        map_->AddFP(fp_recover);
    }

    return true;
}

// Carry one distinctive observation across the NDT cadence gate. Compose
// with relative odometry, then require fresh geometry at the next match.
void LidarLoc::RememberView(const CloudPtr& scan, const NavState& state) {
    if (!views_ || !scan || scan->empty() || !last_abs_pose_set_ || !last_lo_pose_set_ ||
        !lo_reliable_ || match_fail_count_ || state.timestamp_ <= last_timestamp_ ||
        state.timestamp_ - last_timestamp_ > .25) return;
    const SE3 prediction = last_abs_pose_ * last_lo_pose_.inverse() * state.GetPose();
    const auto view = views_->Nearby(scan, prediction);
    if (view.similarity > .87 && view.similarity > view.rival + .045 &&
        (view_time_ < 0 || state.timestamp_ - view_time_ > .25 || view.similarity > view_score_)) {
        view_time_ = state.timestamp_;
        view_from_lo_ = view.pose * state.GetPose().inverse();
        view_score_ = view.similarity;
        view_rival_ = view.rival;
    }
}

bool LidarLoc::ProcessCloud(CloudPtr cloud_input, double scan_end_time) {
    assert(cloud_input != nullptr);

    if (cloud_input->empty() || cloud_input->size() < 50) {
        LOG(WARNING) << "loc input is empty or invalid, sz: " << cloud_input->size();
        UL lock(result_mutex_);
        localization_result_.timestamp_ = scan_end_time;
        localization_result_.confidence_ = 0;
        localization_result_.lidar_loc_valid_ = false;
        localization_result_.status_ = LocalizationStatus::FAIL;
        return false;
    }

    CloudPtr cloud = VoxelGrid(cloud_input, options_.scan_voxel_size_);
    if (cloud->size() < 50) {
        UL lock(result_mutex_);
        localization_result_.timestamp_ = scan_end_time;
        localization_result_.confidence_ = 0;
        localization_result_.lidar_loc_valid_ = false;
        localization_result_.status_ = LocalizationStatus::FAIL;
        return false;
    }
    current_scan_ = cloud;
    if (views_) raw_view_ = cloud_input;
    Align(cloud, scan_end_time);
    raw_view_.reset();
    return true;
}

NavState LidarLoc::GetState() {
    UL lock_res(result_mutex_);
    NavState ns;
    ns.SetPose(current_abs_pose_);
    ns.timestamp_ = current_timestamp_;
    ns.confidence_ = current_score_;

    UL lock(lo_pose_mutex_);
    if (!lo_pose_queue_.empty()) {
        auto s = lo_pose_queue_.back();
        ns.SetVel(s.GetVel());
    }

    return ns;
}

bool LidarLoc::ProcessDR(const NavState& state) {
    // 未初始化成功的数据不接收
    if (!state.pose_is_ok_) {
        return false;
    }

    // DR数据check
    UL lock(dr_pose_mutex_);
    if (!dr_pose_queue_.empty()) {
        const double last_stamp = dr_pose_queue_.back().timestamp_;
        if (state.timestamp_ < last_stamp) {
            return false;
        }
    }

    dr_pose_queue_.emplace_back(state);
    while (dr_pose_queue_.size() >= 1000) {
        dr_pose_queue_.pop_front();
    }

    return true;
}

bool LidarLoc::ProcessLO(const NavState& state) {
    /// 理论上相对定位是按时间顺序到达的
    UL lock(lo_pose_mutex_);
    if (!lo_pose_queue_.empty()) {
        const double last_stamp = lo_pose_queue_.back().timestamp_;
        if (state.timestamp_ < last_stamp) {
            LOG(WARNING) << "当前相对定位的结果的时间戳应当比上一个时间戳数值大，实际相减得"
                         << state.timestamp_ - last_stamp;
            return false;
        }
    }

    lo_pose_queue_.emplace_back(state);

    while (lo_pose_queue_.size() >= 50) {
        lo_pose_queue_.pop_front();
    }

    if (state.lidar_odom_reliable_ == false) {
        lo_reliable_ = false;
        lo_reliable_cnt_ = 10;
    } else {
        if (state.lidar_odom_reliable_ && lo_reliable_cnt_ > 0) {
            lo_reliable_cnt_--;
        }

        if (lo_reliable_cnt_ == 0) {
            lo_reliable_ = true;
        }
    }

    return true;
}

bool LidarLoc::YawSearch(SE3& pose, double& confidence, CloudPtr input, CloudPtr output) {
    SE3 init_pose = pose;
    auto RPYXYZ = math::SE3ToRollPitchYaw(init_pose);
    double init_yaw = RPYXYZ.yaw;

    confidence = 0;
    bool yaw_search_success = false;

    int step = lidar_loc::grid_search_angle_step;
    double radius = lidar_loc::grid_search_angle_range * constant::kDEG2RAD;
    double angle_search_step = 2 * radius / step;

    std::vector<double> searched_yaw;
    std::vector<double> scores(step);
    std::vector<int> index;
    std::vector<SE3> pose_opti(step);

    for (int i = 0; i < step; ++i) {
        double search_yaw = init_yaw + i * angle_search_step - radius;
        searched_yaw.emplace_back(search_yaw);
        index.emplace_back(i);
    }

    LOG(INFO) << "init yaw: " << init_yaw << ", p: " << RPYXYZ.pitch << ", ro: " << RPYXYZ.roll << ", search from "
              << searched_yaw.front() << " to " << searched_yaw.back();

    /// 粗分辨率
    std::for_each(index.begin(), index.end(), [&](int i) {
        double fitness_score = 0;
        RPYXYZ.yaw = searched_yaw[i];
        SE3 pose_esti = math::XYZRPYToSE3(RPYXYZ);

        Localize(pose_esti, fitness_score, input, output, true);

        scores[i] = fitness_score;
        pose_opti[i] = pose_esti;
    });

    // find best match
    auto best_score_idx = std::max_element(scores.begin(), scores.end()) - scores.begin();
    confidence = scores.at(best_score_idx);
    pose = pose_opti.at(best_score_idx);

    /// 高分辨率
    if (confidence > options_.min_init_confidence_) {
        Localize(pose, confidence, input, output, false);
    }

    if (confidence > options_.min_init_confidence_) {
        LOG(INFO) << "init success, score: " << confidence << ", th=" << options_.min_init_confidence_;
        Eigen::Vector3d suc_translation = pose.translation();
        Eigen::Matrix3d suc_rotation_matrix = pose.rotationMatrix();
        double suc_x = suc_translation.x();
        double suc_y = suc_translation.y();
        double suc_yaw = atan2(suc_rotation_matrix(1, 0), suc_rotation_matrix(0, 0));
        LOG(INFO) << "localization init success, pose: " << suc_x << ", " << suc_y << ", " << suc_yaw
                  << ", conf: " << confidence;
        yaw_search_success = true;
    }

    return yaw_search_success;
}

bool LidarLoc::RefineInitialCandidate(const CloudPtr& input, SE3& pose, double& confidence) {
    assert(!loc_inited_);
    map_->LoadOnPose(pose);
    // LoadOnPose flags tile additions/removals. Reuse only the current static
    // target and still align every candidate, including competing locations.
    RefreshMap(!options_.recognition_only_ || options_.map_option_.load_dyn_cloud_ ||
               !pcl_ndt_->getInputTarget());
    CloudPtr output(new PointCloudType);
    return Localize(pose, confidence, input, output);
}

bool LidarLoc::InitWithFP(CloudPtr input, const SE3& fp_pose) {
    assert(input != nullptr && !input->empty());
    map_->LoadOnPose(fp_pose);
    RefreshMap(true);

    // 使用功能点的位置进行定位初始化
    double fitness_score = 0;
    SE3 pose_esti = fp_pose;
    CloudPtr output_cloud(new PointCloudType);
    // Prefer the supplied pose when fine registration supports it. A broad
    // yaw search can select a different, ambiguous part of a corridor.
    loc_inited_ = Localize(pose_esti, fitness_score, input, output_cloud);
    if (confirmed_anchor_) {
        if (loc_inited_ && !InitializationWindow::ConsistentFit(*confirmed_anchor_, fp_pose, pose_esti)) {
            LOG(WARNING) << "Global initialization rejected inconsistent full-resolution fit";
            loc_inited_ = false;
        }
        // One attempt per confirmed seed. Return to place recognition
        // instead of keeping a stale external pose or accumulating FP history.
        confirmed_anchor_.reset();
        initial_pose_set_ = false;
        if (!loc_inited_) return false;
    } else if (!loc_inited_) {
        // Let the first sparse scans pass before an expensive global yaw search.
        // Retry fine registration on each scan; bound broad searches in sensor time.
        if (last_yaw_search_time_ < 0) last_yaw_search_time_ = current_timestamp_;
        if (current_timestamp_ - last_yaw_search_time_ >= 2.0) {
            last_yaw_search_time_ = current_timestamp_;
            pose_esti = fp_pose;
            loc_inited_ = YawSearch(pose_esti, fitness_score, input, output_cloud);
        }
    }

    if (loc_inited_) {
        LOG(INFO) << "localization init success, confidence: " << fitness_score;
        localization_result_.confidence_ = fitness_score;
        current_abs_pose_ = pose_esti;
        localization_result_.pose_ = pose_esti;
        localization_result_.timestamp_ = current_timestamp_;
        localization_result_.lidar_loc_valid_ = true;
        localization_result_.status_ = LocalizationStatus::GOOD;

        last_abs_pose_set_ = true;
        last_abs_pose_ = pose_esti;

        current_score_ = fitness_score;
        LOG(INFO) << "fitness_score is: " << fitness_score << ", global_pose is: " << fp_pose.translation().transpose();
        LOG(INFO) << " [Loc init pose]: " << last_abs_pose_.translation().transpose();
        map_height_ = fp_pose.translation()[2];

        if (current_lo_pose_set_) {
            // 设置上一次的相对定位结果
            last_lo_pose_ = current_lo_pose_;
            last_lo_pose_set_ = true;

            last_dr_pose_ = current_dr_pose_;
            last_dr_pose_set_ = true;
        }

        //  定位成功，则清空失败记录
        last_failed_pose_.reset();
    } else {
        // 添加失败历史记录
        LOG(INFO) << "init failed, score: " << fitness_score;
        last_failed_pose_.emplace(fp_pose);
        fp_last_tried_time_ = current_timestamp_;
    }
    return loc_inited_;
}

void LidarLoc::ResetLastPose(const SE3& last_pose) {
    last_abs_pose_ = last_pose;

    // TODO：清空动态图层

    return;
}

bool LidarLoc::TryOtherSolution(CloudPtr input, SE3& pose) {
    double fitness_score;
    SE3 pose_esti = pose;
    CloudPtr output_cloud(new PointCloudType);

    bool loc_success = Localize(pose_esti, fitness_score, input, output_cloud);

    if (loc_success) {
        // 激光重置逻辑
        float score_th = std::min(1.5 * current_score_, current_score_ + 0.3);
        if (fitness_score > score_th && fitness_score > 1.0) {
            // 显著好于现在的估计
            LOG(WARNING) << "rtk solution is significantly better: " << fitness_score << " " << current_score_;
            pose = pose_esti;
            localization_result_.lidar_loc_smooth_flag_ = false;
            return true;
        } else {
            LOG(INFO) << "not using rtk solution: " << fitness_score << " " << current_score_;
            return false;
        }
    }
    return false;
}

LidarLoc::NDTType::Ptr LidarLoc::MakeNdt(bool coarse) {
    NDTType::Ptr ndt(new NDTType());
    ndt->setResolution(coarse ? 5.0 : 1.0);
    ndt->setNeighborhoodSearchMethod(pclomp::DIRECT7);
    ndt->setStepSize(coarse ? 0.5 : 0.1);
    ndt->setTransformationEpsilon(coarse ? 0.05 : 0.01);
    ndt->setMaximumIterations(20);
    ndt->setNumThreads(4);
    return ndt;
}

LidarLoc::PreparedTarget LidarLoc::BuildTarget(TiledMap::Snapshot tiles) {
    // No access to the live matcher, map, its locks or the calling object.
    size_t points = 0;
    for (auto& tile : tiles) {
        if (!tile.cloud) {
            MapChunk temp;
            temp.filename_ = tile.filename;
            temp.LoadCloud();
            tile.cloud = temp.cloud_;
        }
        points += tile.cloud->size();
        if (points > 2200000) return {};
    }
    if (!points) return {};
    PreparedTarget target;
    target.fine = MakeNdt(false);
    target.coarse = MakeNdt(true);
    std::vector<CloudPtr> clouds;
    for (const auto& tile : tiles) {
        target.fine->AddTarget(tile.cloud);
        target.coarse->AddTarget(tile.cloud);
        clouds.push_back(tile.cloud);
    }
    for (auto& ndt : {target.fine, target.coarse}) {
        ndt->ComputeTargetGrids();
        ndt->initCompute();
    }
    target.tree = std::make_shared<TrackingIndex>(clouds);
    target.tiles = std::move(tiles);
    return target;
}

void LidarLoc::PredictTarget(const Vec3d& position) {
    if (pending_target_.valid() && pending_target_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        return;
    auto tiles = map_->PredictTiles(position);
    if (tiles.empty()) return;
    std::vector<int> ids;
    for (const auto& tile : tiles) ids.push_back(tile.id);
    if (ids == pending_ids_) return;
    pending_ids_ = std::move(ids);
    try {
        // A discarded prediction can hold a large grid too. Destroy its ready
        // state on the worker before allocating the replacement.
        pending_target_ = std::async(std::launch::async,
            [prior = std::move(pending_target_), next = std::move(tiles)]() mutable {
                prior = {};
                return BuildTarget(std::move(next));
            });
    } catch (const std::system_error& e) {
        pending_ids_.clear();
        LOG(WARNING) << "Cannot schedule next target: " << e.what();
    }
}

bool LidarLoc::ConsumeTarget() {
    if (!pending_target_.valid() || pending_target_.wait_for(std::chrono::seconds(0)) != std::future_status::ready)
        return false;
    const auto active = map_->ActiveTiles();
    if (pending_ids_.empty() || active.size() != pending_ids_.size()) return false;
    for (size_t i = 0; i < active.size(); ++i) if (active[i].id != pending_ids_[i]) return false;
    PreparedTarget ready;
    try {
        ready = pending_target_.get();
    } catch (const std::exception& e) {
        LOG(WARNING) << "Building current target synchronously: " << e.what();
        return false;
    }
    if (!ready.tree || ready.tiles.size() != active.size()) return false;
    for (size_t i = 0; i < active.size(); ++i) {
        const auto& a = active[i].cloud;
        const auto& b = ready.tiles[i].cloud;
        if (a == b) continue;
        if (!a || !b || a->size() != b->size()) return false;
        for (size_t j = 0; j < a->size(); ++j) {
            const auto& u = (*a)[j];
            const auto& v = (*b)[j];
            if (u.x != v.x || u.y != v.y || u.z != v.z || u.intensity != v.intensity) return false;
        }
    }
    {
        UL lock(match_mutex_);
        pcl_ndt_.swap(ready.fine);
        pcl_ndt_rough_.swap(ready.coarse);
        tracking_tree_.swap(ready.tree);
    }
    // The old NDT grids and FLANN tree may take longer to free than to
    // swap. Reuse the single prediction slot so retirement and preparation
    // never overlap. Release explicitly: the future can own the callable.
    pending_ids_.clear();
    try {
        pending_target_ = std::async(std::launch::async, [old = std::move(ready)]() mutable {
            old = PreparedTarget{};
            return PreparedTarget{};
        });
    } catch (const std::system_error& e) {
        LOG(WARNING) << "Cannot schedule target retirement: " << e.what();
    }
    LOG(INFO) << "Prepared target used, tiles=" << active.size();
    return true;
}

bool LidarLoc::UpdateGlobalMap() {
    if (warm_target_ && loc_inited_ && ConsumeTarget()) return true;
    UL lock(match_mutex_);
    // Synchronous refresh holds the same lock as Localize. Do not pin two
    // generations of all three static indices while building the next.
    pcl_ndt_.reset();
    pcl_ndt_rough_.reset();
    tracking_tree_.reset();
    auto ndt = MakeNdt(false);
    map_->SetNewTargetForNDT(ndt);
    ndt->initCompute();

    pcl_ndt_ = ndt;
    // RefineInitialCandidate always requests fine NDT with loc_inited_ false.
    // Keep the coarse grid, ICP and tracking tree on the separate live matcher.
    if (options_.recognition_only_) return true;
    if (refine_tracking_ && map_->HasStaticXYZ()) {
        tracking_tree_ = std::make_shared<TrackingIndex>(map_->TrackingPoints());
    } else if (refine_tracking_) {
        std::vector<CloudPtr> clouds;
        if (options_.map_option_.load_dyn_cloud_ || options_.update_dynamic_cloud_) {
            clouds.push_back(map_->GetAllMap());
        } else {
            for (const auto& tile : map_->ActiveTiles()) clouds.push_back(tile.cloud);
        }
        tracking_tree_ = std::make_shared<TrackingIndex>(clouds);
    }

    if (!loc_inited_ || options_.update_dynamic_cloud_ || options_.map_option_.load_dyn_cloud_) {
        auto ndt_rough = MakeNdt(true);
        map_->SetNewTargetForNDT(ndt_rough);
        // ndt_rough->initCompute();

        pcl_ndt_rough_ = ndt_rough;
    }

    if (options_.enable_icp_adjust_) {
        ICPType::Ptr icp(new ICPType());
        CloudPtr map_cloud = VoxelGrid(map_->GetAllMap(), 0.5f);
        icp->setInputTarget(map_cloud);
        icp->setMaximumIterations(4);
        icp->setTransformationEpsilon(0.01);
        pcl_icp_ = icp;
    }

    return true;
}

void LidarLoc::RefreshMap(bool force) {
    // Finish rebuilding the NDT target before matching against newly loaded tiles.
    // A background refresh can lag behind fast replay or lose its dirty flag.
    if (force || map_->MapUpdated() || map_->DynamicMapUpdated()) {
        UpdateGlobalMap();
        if (ui_) {
            ui_->UpdatePointCloudGlobal(map_->GetStaticCloud());
            ui_->UpdatePointCloudDynamic(map_->GetDynamicCloud());
        }
        map_->CleanMapUpdate();
    }
}

void LidarLoc::SetInitialPose(SE3 init_pose, std::optional<SE3> anchor) {
    UL lock(initial_pose_mutex_);
    loc_inited_ = false;
    last_yaw_search_time_ = -1;
    // map_->ClearMap();

    initial_pose_set_ = true;
    // Do not extrapolate through a previous, lost localization session.
    match_fail_count_ = 0;
    lidar_loc_pose_queue_.clear();
    held_innovation_ = false;
    view_time_ = -1.;
    confirmed_anchor_ = anchor;
    initial_pose_ = init_pose;
    LOG(INFO) << "Set initial pose is: " << initial_pose_.translation().transpose();
}

void LidarLoc::Align(const CloudPtr& input, double scan_end_time) {
    // 输入必须非空
    assert(input != nullptr);

    // 点云去畸变定到了结束时间，所以该点云的定位也是到结束时间的
    // Deskew and odometry refer to this exact scan end, not a mean scan duration.
    double current_time = scan_end_time;
    current_timestamp_ = current_time;

    LOG(INFO) << "current time: " << std::fixed << std::setprecision(12) << current_timestamp_;

    /// 设置当前帧对应的rel_pose
    if (!AssignLOPose(current_time)) {
        LOG(WARNING) << "assign LO pose failed";
    }

    if (!AssignDRPose(current_time)) {
        LOG(WARNING) << "assign DR pose failed";
    }

    /// 1. 车辆静止处理
    if (parking_ && loc_inited_) {
        LOG(INFO) << "车辆静止，不做匹配";

        UpdateState(input);
        current_abs_pose_ = last_abs_pose_;
        lidar_loc_pose_queue_.emplace_back(current_time, current_abs_pose_);

        UL lock(result_mutex_);
        localization_result_.timestamp_ = current_time;
        localization_result_.pose_ = current_abs_pose_;

        if (options_.enable_parking_static_) {
            localization_result_.is_parking_ = true;
            localization_result_.valid_ = true;
        }
        return;
    }

    /// 2. 初始化处理
    if (!loc_inited_) {
        UL lock_init(initial_pose_mutex_);
        LOG(INFO) << "initing lidarloc";
        SetInitRltState();

        if (initial_pose_set_) {
            /// 尝试在给定点初始化
            if (InitWithFP(input, initial_pose_)) {
                LOG(INFO) << "init with external pose: " << initial_pose_.translation().transpose();
                initial_pose_set_ = false;
                return;
            }
        }

        if (options_.init_with_fp_) {
            /// 从功能点初始化
            /// 如果之前尝试过，那么需要间隔一段时间再进行搜索
            if (last_failed_pose_.has_value() && current_dr_pose_set_) {
                SE3 last_tried_pose = *last_failed_pose_;
                bool should_try =
                    (current_time - fp_last_tried_time_) > 2.0 ||
                    (current_dr_pose_.translation() - last_tried_pose.translation()).norm() > 0.3 ||
                    (current_dr_pose_.so3().inverse() * last_tried_pose.so3()).log().norm() > 10 * M_PI / 180.0;
                if (!should_try) {
                    LOG(INFO) << "skip trying init, please move to another place.";
                    return;
                }
            } else {
                LOG(INFO) << "fp has previous attempt: " << last_failed_pose_.has_value()
                          << ", dr pose set: " << current_dr_pose_set_;
            }

            auto all_fps = map_->GetAllFP();
            bool fp_init_success = false;
            for (const auto& fp : all_fps) {
                map_->LoadOnPose(fp.pose_);
                if (InitWithFP(input, fp.pose_)) {
                    LOG(INFO) << "init with fp: " << fp.name_;
                    fp_init_success = true;
                    break;
                }
            }

            if (!fp_init_success) {
                LOG(INFO) << "FP init failed.";
                if (current_dr_pose_set_) {
                    LOG(INFO) << "record fp failed time: " << std::setprecision(12) << current_time
                              << ", pose: " << current_dr_pose_.translation().transpose();
                    fp_last_tried_time_ = current_time;
                    last_failed_pose_.emplace(current_dr_pose_);
                }
            } else {
                fp_last_tried_time_ = 0;
                last_failed_pose_.reset();
            }
        }

        /// 初始化未成功时，不往下走流程
        return;
    }

    /// 4. 设置当前帧对应的 pose guess
    /// NOTE: LO设置预测的位置和LidarLoc自身递推设置预测的方法并不完全一致，自身外推容易受噪声影响

    SE3 guess_from_lo = last_abs_pose_;
    if (last_lo_pose_set_ && current_lo_pose_set_) {
        // 如果有里程计，则用两个时刻的相对定位来递推，估计一个当前pose的初值
        const SE3 delta = last_lo_pose_.inverse() * current_lo_pose_;
        guess_from_lo = last_abs_pose_ * delta;
        // guess_from_lo.translation()[2] = 0;
        LOG(INFO) << "loc using lo guess: " << guess_from_lo.translation().transpose();
    }

    SE3 guess_from_self = guess_from_lo;
    if (lidar_loc_pose_queue_.size() >= 2) {
        SE3 pred;
        TimedPose match;
        if (math::PoseInterp<TimedPose>(
                current_time, lidar_loc_pose_queue_, [](const TimedPose& p) { return p.timestamp_; },
                [](const TimedPose& p) { return p.pose_; }, pred, match, 2.0)) {
            guess_from_self = pred;
        }
    }

    SE3 guess_from_dr = guess_from_lo;
    if (last_dr_pose_set_ && current_dr_pose_set_) {
        const SE3 delta = last_dr_pose_.inverse() * current_dr_pose_;
        guess_from_dr = last_abs_pose_ * delta;
        // guess_from_dr.translation()[2] = 0;
    }

    bool try_dr = false;
    if (((guess_from_dr.translation() - guess_from_lo.translation()).norm() >= try_other_guess_trans_th_ ||
         (guess_from_dr.so3().inverse() * guess_from_lo.so3()).log().norm() >= try_other_guess_rot_th_)) {
        LOG(INFO) << "trying dr pose: " << guess_from_dr.translation().transpose() << ", "
                  << (guess_from_dr.so3().inverse() * guess_from_lo.so3()).log().norm()
                  << ", vel_norm: " << current_vel_b_.norm();
        try_dr = true;
    }

    bool try_self = false;
    if (((guess_from_self.translation() - guess_from_lo.translation()).norm() >= try_other_guess_trans_th_ ||
         (guess_from_self.so3().inverse() * guess_from_lo.so3()).log().norm() >= try_other_guess_rot_th_) &&
        ((guess_from_dr.translation() - guess_from_self.translation()).norm() >= try_other_guess_trans_th_ ||
         (guess_from_dr.so3().inverse() * guess_from_self.so3()).log().norm() >= try_other_guess_rot_th_)) {
        LOG(INFO) << "trying self extrap pose: " << guess_from_self.translation().transpose() << ", "
                  << (guess_from_self.so3().inverse() * guess_from_lo.so3()).log().norm();
        try_self = true;
    }

    if (!options_.try_self_extrap_) {
        try_self = false;
    }

    /// 5. 载入地图, 与地图匹配定位
    /// 尝试各种初始估计
    CloudPtr output_cloud(new PointCloudType);
    double fitness_score = 0;
    SE3 current_pose_esti = guess_from_lo;
    bool loc_success_lo, loc_success_self, loc_success_dr;
    loc_success_lo = loc_success_self = loc_success_dr = false;
    bool loc_success = false;

    /// 注意load on pose存在滞后，优先load on DR
    map_->LoadOnPose(guess_from_dr);
    RefreshMap();
    if (warm_target_) PredictTarget(guess_from_dr.translation());

    loc_success_lo = Localize(current_pose_esti, fitness_score, input, output_cloud);  // LO 那个肯定会算
    double score_lo = fitness_score;

    SE3 res_of_lo = current_pose_esti;
    SE3 res_of_dr = current_pose_esti;
    SE3 res_of_self = current_pose_esti;
    double score_dr = 0;

    // A strong solution inside both short-horizon predictions makes a second
    // and third optimization from nearly identical seeds redundant. For weak,
    // stale, or disagreeing priors keep the full recovery path below.
    const double dt = current_timestamp_ - last_timestamp_;
    const auto close_to = [](const SE3& a, const SE3& b, double m, double rad) {
        return (a.translation() - b.translation()).squaredNorm() <= m * m &&
               (a.so3().inverse() * b.so3()).log().squaredNorm() <= rad * rad;
    };
    const bool supported = bounded_tracking_ && loc_success_lo && lo_reliable_ && match_fail_count_ == 0 &&
                           last_lo_pose_set_ && current_lo_pose_set_ && last_dr_pose_set_ && current_dr_pose_set_ &&
                           dt > 0. && dt <= .35 && close_to(guess_from_dr, guess_from_lo, .09, .035);
    if (supported && refine_tracking_ && score_lo >= std::max(2., options_.min_tracking_confidence_ + .3) &&
        close_to(res_of_lo, guess_from_lo, .075, .025) && close_to(res_of_lo, guess_from_dr, .09, .035) &&
        (!try_self || close_to(guess_from_self, guess_from_lo, .15, .12))) {
        if (try_dr || try_self) VLOG(1) << "Tracking seeds agree";
        try_dr = try_self = false;
    }

    // 先尝试外部预测，最后用自身
    if (try_dr) {
        /// 尝试DR外推的pose
        res_of_dr = guess_from_dr;
        loc_success_dr = Localize(res_of_dr, score_dr, input, output_cloud);
        if (loc_success_dr && (!loc_success_lo || score_dr > (fitness_score - 0.1))) {
            current_pose_esti = res_of_dr;
            fitness_score = score_dr;
            LOG(INFO) << "take dr guess: " << current_pose_esti.translation().transpose()
                      << " , confidence: " << score_dr << ", v_norm: " << current_vel_b_.norm();
        }
    }

    double score_self = 0;
    if (try_self) {
        /// 尝试自身外推的pose
        LOG(INFO) << "localize with extrap";

        res_of_self = guess_from_self;
        loc_success_self = Localize(res_of_self, score_self, input, output_cloud);

        // 避免分值接近但长时间采信自身预测，此处更相信外部预测源
        if (loc_success_self && (!(loc_success_lo || loc_success_dr) || score_self > (fitness_score + 0.1))) {
            current_pose_esti = res_of_self;
            fitness_score = score_self;
            LOG(INFO) << "take self guess: " << current_pose_esti.translation().transpose()
                      << " , confidence: " << score_self;
        }
    }

    bool dr_fallback = false;
    /// NOTE 如果LO, DR出发点和收敛点不同，但分值相近，说明场景可能处在退化状态，此时使用DR预测的Pose
    if (try_dr && (res_of_lo.translation() - res_of_dr.translation()).head<2>().norm() > 0.2 &&
        fabs(score_lo - score_dr) < 0.2 && score_lo < 1.2) {
        LOG(WARNING) << "判定激光定位进入退化状态，现在会使用DR递推pose而不是激光定位位置";
        dr_fallback = true;
        current_pose_esti = guess_from_dr;
    }

    // Tracking only. Keep global initialization, NDT validity and DR recovery intact.
    if (refine_tracking_ && !dr_fallback && loc_success_lo &&
        last_lo_pose_set_ && current_lo_pose_set_ && !options_.force_2d_) {
        UL lock(match_mutex_);
        SE3 refined = current_pose_esti;
        const char* continuity = std::getenv("LF_EXPERIMENT_TRACKING_CONTINUITY");
        const double elapsed = current_timestamp_ - last_timestamp_;
        const bool rapid_turn = continuity && std::string(continuity) == "1" && lo_reliable_ &&
                                match_fail_count_ == 0 && elapsed > 0. && elapsed <= .35 &&
                                (last_lo_pose_.so3().inverse() * current_lo_pose_.so3()).log().norm() > .07 &&
                                (guess_from_lo.so3().inverse() * current_pose_esti.so3()).log().norm() > .04;
        if (tracking_tree_ && RefineTracking(*tracking_tree_, input, guess_from_lo, refined, rapid_turn)) {
            double support = TrackingScore(*pcl_ndt_, input, refined);
            constexpr double margin = 0.60;
            const char* arbitrate = std::getenv("LF_EXPERIMENT_TRACKING_SUPPORT");
            const double turn = (guess_from_lo.so3().inverse() * current_pose_esti.so3()).log().norm();
            // In a sharp turn the coarse NDT optimum can lie far from the
            // odometry-supported surface. Search locally only if the fine fit
            // failed the usual support or continuity test. Keep the confidence
            // threshold, the trust region and the original fallback intact.
            const auto near_prior = [&](const SE3& pose) {
                return (guess_from_lo.translation() - pose.translation()).norm() < .10 &&
                       (guess_from_lo.so3().inverse() * pose.so3()).log().norm() < .015;
            };
            const char* guard = std::getenv("LF_EXPERIMENT_TURN_SHOCK");
            if (guard && std::string(guard) == "1" && rapid_turn && turn > .09 && turn < .35 &&
                (guess_from_lo.translation() - current_pose_esti.translation()).norm() < .6 &&
                std::isfinite(support) && (support < options_.min_tracking_confidence_ || !near_prior(refined))) {
                SE3 best = near_prior(refined) ? refined : guess_from_lo;
                double score = TrackingScore(*pcl_ndt_, input, best);
                for (int i = 0; i < 6 && score < options_.min_tracking_confidence_; ++i) {
                    const SE3 center = best;
                    const double previous = score;
                    for (int axis = 0; axis < 6; ++axis) {
                        for (double sign : {-1., 1.}) {
                            SE3 trial = center;
                            const Vec3d direction = sign * Vec3d::Unit(axis % 3);
                            if (axis < 3) {
                                trial.translation() += .02 * direction;
                            } else {
                                trial.so3() *= SO3::exp(.003 * direction);
                            }
                            if (!near_prior(trial)) continue;
                            const double value = TrackingScore(*pcl_ndt_, input, trial);
                            if (std::isfinite(value) && value > score) {
                                best = trial;
                                score = value;
                            }
                        }
                    }
                    if (score <= previous) break;
                }
                LOG(INFO) << "Turn guard: support=" << support << " -> " << score
                          << ", shift=" << (best.translation() - guess_from_lo.translation()).norm();
                if (std::isfinite(score) && score >= options_.min_tracking_confidence_) {
                    refined = best;
                    support = score;
                }
            }
            const bool stable_prior = lo_reliable_ && match_fail_count_ == 0 && elapsed > 0. && elapsed <= .35 &&
                                      turn > .04 && turn < .35 &&
                                      (guess_from_lo.translation() - current_pose_esti.translation()).norm() < .6 &&
                                      near_prior(refined);
            if (std::isfinite(support) && support >= options_.min_tracking_confidence_ &&
                (support + margin >= fitness_score || (rapid_turn && stable_prior) ||
                 (arbitrate && std::string(arbitrate) == "1" &&
                  PreferFineGeometry(*tracking_tree_, input, current_pose_esti, refined, stable_prior)))) {
                if (support + margin < fitness_score) LOG(INFO) << "Tracking geometry arbitration: " << support;
                // On compact static maps constrain the second fit to the local NDT basin.
                if (bounded_tracking_ && !options_.recognition_only_ &&
                    !options_.update_dynamic_cloud_ && !options_.map_option_.load_dyn_cloud_ &&
                    !options_.allow_default_initialization_ && map_->IndexedChunks() == 1) {
                    const auto change = (current_pose_esti.inverse() * refined).log();
                    const double magnitude = std::max(change.head<3>().norm(), 2. * change.tail<3>().norm());
                    if (magnitude > .04) {
                        refined = current_pose_esti * SE3::exp(change * (.04 / magnitude));
                        support = TrackingScore(*pcl_ndt_, input, refined);
                        if (!std::isfinite(support) || support < options_.min_tracking_confidence_) {
                            refined = current_pose_esti;
                            support = fitness_score;
                        }
                    }
                }
                current_pose_esti = refined;
                fitness_score = support;
                LOG(INFO) << "Tracking refinement accepted: " << support;
            }
        }
    }

    if (views_ && raw_view_ && !raw_view_->empty() && loc_success_lo && !dr_fallback && tracking_tree_) {
        auto view = views_->Nearby(raw_view_, current_pose_esti);
        const bool carry = current_lo_pose_set_ && lo_reliable_ && view_time_ >= 0. &&
                           current_timestamp_ > view_time_ && current_timestamp_ - view_time_ <= .25 &&
                           view_score_ > view.similarity;
        if (carry) view = {view_from_lo_ * current_lo_pose_, view_score_, view_rival_};
        view_time_ = -1.;
        const double shift = (view.pose.translation() - current_pose_esti.translation()).norm();
        const bool distinctive = view.similarity > .975 && view.similarity > view.rival + .10;
        // Weak retrieval is reserved for larger drift and must improve the scan score.
        if (view.similarity > .87 && view.similarity > view.rival + .045 && shift > (distinctive ? .35 : .75)) {
            UL lock(match_mutex_);
            SE3 trial = view.pose;
            const bool fit = RefineTracking(*tracking_tree_, input, view.pose, trial, false);
            const double support = fit ? TrackingScore(*pcl_ndt_, input, trial) : 0.;
            const bool accept = fit && std::isfinite(support) &&
                                support >= options_.min_tracking_confidence_ &&
                                support > (distinctive ? .78 : 1.02) * fitness_score &&
                                (trial.translation() - view.pose.translation()).norm() < .35;
            LOG(INFO) << "View match " << std::setprecision(15) << current_timestamp_ << " " << view.similarity << " "
                      << view.rival << " " << shift << " " << support << " " << fitness_score << " "
                      << view.pose.translation().transpose() << " " << trial.translation().transpose() << " " << accept;
            if (accept) {
                current_pose_esti = trial;
                fitness_score = support;
            }
        }
    }

    bool delayed_held = false;
    if (delayed_support_ && !delayed_support_->empty() && current_lo_pose_set_ && loc_success_lo && !dr_fallback) {
        UL lock(match_mutex_);
        const auto inverse = current_lo_pose_.inverse();
        const double fine = TrackingScore(*pcl_ndt_, delayed_support_, current_pose_esti * inverse);
        const double prior = TrackingScore(*pcl_ndt_, delayed_support_, guess_from_lo * inverse);
        if (std::isfinite(fine) && std::isfinite(prior) && prior > 1.15 * fine &&
            prior >= options_.min_tracking_confidence_ && supported && !held_innovation_ &&
            close_to(guess_from_lo, guess_from_dr, .05, .025) &&
            !close_to(guess_from_lo, current_pose_esti, .12, .04)) {
            const double primary = TrackingScore(*pcl_ndt_, input, guess_from_lo);
            if (primary >= options_.min_tracking_confidence_ && primary >= .97 * fitness_score) {
                current_pose_esti = guess_from_lo;
                fitness_score = primary;
                delayed_held = true;
            }
        }
        LOG(INFO) << "Late lidar map support " << delayed_support_->size() << " estimate " << fine
                  << " prior " << prior << " held " << delayed_held << " scans " << delayed_scans_;
    }
    // A single NDT optimum can jump to a parallel surface even at rest.
    // Check the original scan at the odometry prediction, never invent a
    // score. Require measured map support and allow a persistent correction
    // through on the next scan, including after a loss of odometry.
    const bool may_hold = supported && !held_innovation_ && !dr_fallback &&
                          close_to(guess_from_lo, guess_from_dr, .04, .025) &&
                          close_to(guess_from_lo, last_abs_pose_, .10, .075) &&
                          close_to(guess_from_lo, current_pose_esti, .65, .20) &&
                          (current_pose_esti.translation() - guess_from_lo.translation()).norm() > .16;
    held_innovation_ = delayed_held;
    if (may_hold) {
        UL lock(match_mutex_);
        const double support = TrackingScore(*pcl_ndt_, input, guess_from_lo);
        if (std::isfinite(support) && support >= options_.min_tracking_confidence_ &&
            support >= .70 * fitness_score) {
            LOG(INFO) << "Tracking innovation checked: shift="
                      << (current_pose_esti.translation() - guess_from_lo.translation()).norm()
                      << ", support=" << support << ", ndt=" << fitness_score;
            current_pose_esti = guess_from_lo;
            fitness_score = support;
            held_innovation_ = true;
        }
    }

    if (options_.force_2d_) {
        PoseRPYD RPYXYZ = math::SE3ToRollPitchYaw(current_pose_esti);
        RPYXYZ.roll = 0;
        RPYXYZ.pitch = 0;
        RPYXYZ.z = 0;
        current_pose_esti = math::XYZRPYToSE3(RPYXYZ);
    }

    // if (options_.with_height_) {
    //     current_pose_esti.translation()[2] = map_height_;
    //     LOG(INFO) << "adjust current pose to : " << current_pose_esti.translation().transpose();
    // }

    current_abs_pose_ = current_pose_esti;
    current_score_ = fitness_score;
    double delta_rel_abs_pose = 0;
    bool lidar_loc_odom_valid = true;

    if (loc_success_lo || loc_success_self || loc_success_dr) {
        loc_success = true;
    } else {
        LOG(INFO) << "loc success is false.";
    }

    if (loc_success) {
        lidar_loc_odom_valid = CheckLidarOdomValid(current_pose_esti, delta_rel_abs_pose);
        last_timestamp_ = current_timestamp_;  // 成功时，更新上一时刻激光定位时间
        match_fail_count_ = 0;
    } else {
        current_score_ = fitness_score;
        LOG(WARNING) << "localization failed! score: " << current_score_;

        ///  若连续3帧匹配失败就设一个大分值
        ++match_fail_count_;
    }

    /// 确定激光定位是否满足平滑性要求
    Vec3d dpred = current_abs_pose_.translation() - guess_from_self.translation();
    if (fabs(dpred[0]) < 0.5 && fabs(dpred[1]) < 0.5 &&
        (current_abs_pose_.so3().inverse() * guess_from_self.so3()).log().norm() < 2.0 * M_PI / 180.0) {
        localization_result_.lidar_loc_smooth_flag_ = true;
    } else {
        localization_result_.lidar_loc_smooth_flag_ = false;
    }

    localization_result_.lidar_loc_odom_reliable_ = lo_reliable_;
    localization_result_.is_parking_ = false;

    /// 7. 输出结果
    {
        UL lock(result_mutex_);
        localization_result_.timestamp_ = current_timestamp_;
        localization_result_.confidence_ = fitness_score;
        if (loc_success) {
            localization_result_.lidar_loc_valid_ = true;
            localization_result_.status_ = LocalizationStatus::GOOD;
        } else if (match_fail_count_ < 300) {
            localization_result_.lidar_loc_valid_ = false;
            localization_result_.status_ = LocalizationStatus::FOLLOWING_DR;
        } else {
            match_fail_count_ = 300;
            localization_result_.lidar_loc_valid_ = false;
            localization_result_.status_ = LocalizationStatus::FAIL;
        }

        localization_result_.lidar_loc_odom_delta_ = delta_rel_abs_pose;
        localization_result_.lidar_loc_odom_error_normal_ = lidar_loc_odom_valid;
        localization_result_.pose_ = current_pose_esti;
    }

    UpdateState(input);

    /// 8. 更新动态图层
    /// 条件：1. 定位成功 2. 与上次更新间隔一定距离 3. RTK与激光定位横纵向误差都小于0.3，或者匹配分值大于1.0
    bool score_cond = current_score_ > options_.update_lidar_loc_score_;

    if (options_.update_dynamic_cloud_ && loc_success &&
        (((current_pose_esti.translation() - last_dyn_upd_pose_.pose_.translation()).norm() >
          options_.update_kf_dis_) ||
         fabs(current_time - last_dyn_upd_pose_.timestamp_) > options_.update_kf_time_)) {
        if (score_cond /*  || update_cache_dis_ < options_.max_update_cache_dis_ */) {
            // LOG(INFO) << "passing through z filter, input:" << input->size();
            pcl::PassThrough<PointType> pass;
            pass.setInputCloud(input);

            pass.setFilterFieldName("z");
            pass.setFilterLimits(0.5, options_.filter_z_max_);

            CloudPtr input_z_filter(new PointCloudType());
            pass.filter(*input_z_filter);

            if (!input_z_filter->empty()) {
                CloudPtr cloud_t(new PointCloudType());
                pcl::transformPointCloud(*input_z_filter, *cloud_t, current_pose_esti.matrix());

                // 以现在的scan来更新地图
                map_->UpdateDynamicCloud(cloud_t, true);

                last_dyn_upd_pose_.timestamp_ = current_time;
                last_dyn_upd_pose_.pose_ = current_pose_esti;
            }
        }
    }

    if (lidar_loc_pose_queue_.empty()) {
        lidar_loc_pose_queue_.emplace_back(current_time, current_abs_pose_);
    } else if (current_time > lidar_loc_pose_queue_.back().timestamp_) {
        lidar_loc_pose_queue_.emplace_back(current_time, current_abs_pose_);
    }

    while (lidar_loc_pose_queue_.size() > 1000) {
        lidar_loc_pose_queue_.pop_front();
    }

    ave_scores_.emplace_back(current_score_);
    while (ave_scores_.size() > 20) {
        ave_scores_.pop_front();
    }

    /// 9. save for recover pose
    recover_pose_out_.open(options_.recover_pose_path_);
    if (recover_pose_out_) {
        Vec3d t = current_pose_esti.translation();
        Quatd q = current_pose_esti.unit_quaternion();
        recover_pose_out_ << t[0] << " " << t[1] << " " << t[2] << " " << q.x() << " " << q.y() << " " << q.z() << " "
                          << q.w();
        recover_pose_out_.close();
    }
}

bool LidarLoc::CheckLidarOdomValid(const SE3& current_pose_esti, double& delta_posi) {
    delta_posi = ((last_lo_pose_.inverse() * current_lo_pose_).translation() -
                  (last_abs_pose_.inverse() * current_pose_esti).translation())
                     .head(2)
                     .norm();

    bool valid = true;

    if (delta_posi > options_.lidar_loc_odom_th_ && last_lo_pose_set_) {
        LOG(INFO) << "delta_rel_abs_pose is: " << delta_posi;
        LOG(INFO) << "LO相对pose: " << last_lo_pose_.translation().transpose() << " "
                  << current_lo_pose_.translation().transpose() << " "
                  << (last_lo_pose_.inverse() * current_lo_pose_).translation().transpose();
        LOG(INFO) << "Lidar Loc计算相对pose: " << last_abs_pose_.translation().transpose() << " "
                  << current_pose_esti.translation().transpose() << " "
                  << (last_abs_pose_.inverse() * current_pose_esti).translation().transpose();
        lo_reliable_ = false;
        lo_reliable_cnt_ = 10;
        valid = false;
    }

    last_abs_pose_ = current_pose_esti;
    last_lo_pose_ = current_lo_pose_;
    last_lo_pose_set_ = true;
    last_dr_pose_ = current_dr_pose_;
    last_dr_pose_set_ = true;

    return valid;
}

bool LidarLoc::Localize(SE3& pose, double& confidence, CloudPtr input, CloudPtr output, bool use_rough_res) {
    Eigen::Matrix4f trans;
    bool loc_success = false;
    Eigen::Matrix4f guess_pose = pose.matrix().cast<float>();

    LOG(INFO) << "loc from: " << pose.translation().transpose();

    if (pcl_ndt_->getInputTarget() == nullptr) {
        LOG(INFO) << "lidar loc target is null, skip";
        return false;
    }

    UL lock(match_mutex_);
    NDTType::Ptr ndt = nullptr;
    auto ensure_coarse = [this] {
        if (pcl_ndt_rough_) return;
        auto coarse = MakeNdt(true);
        map_->SetNewTargetForNDT(coarse);
        pcl_ndt_rough_ = std::move(coarse);
    };
    if (use_rough_res) {
        ensure_coarse();
        ndt = pcl_ndt_rough_;
    } else {
        ndt = pcl_ndt_;
    }

    ndt->setInputSource(input);
    ndt->align(*output, guess_pose);
    trans = ndt->getFinalTransformation();
    confidence = ndt->getTransformationProbability();

    const double min_confidence = loc_inited_ ? options_.min_tracking_confidence_ : options_.min_init_confidence_;
    // A fine grid has a small capture range. Recover from a poor odometry guess
    // on the coarse grid, then require a supported match on the fine grid again.
    if (loc_inited_ && !use_rough_res &&
        (!ndt->hasConverged() || !std::isfinite(confidence) || confidence < min_confidence)) {
        ensure_coarse();
        pcl_ndt_rough_->setInputSource(input);
        pcl_ndt_rough_->align(*output, guess_pose);
        if (pcl_ndt_rough_->hasConverged() &&
            pcl_ndt_rough_->getFinalTransformation().allFinite() &&
            pcl_ndt_rough_->getTransformationProbability() >= min_confidence) {
            const Eigen::Matrix4f coarse_pose = pcl_ndt_rough_->getFinalTransformation();
            ndt->align(*output, coarse_pose);
            trans = ndt->getFinalTransformation();
            confidence = ndt->getTransformationProbability();
        }
    }
    loc_success = ndt->hasConverged() && trans.allFinite() && std::isfinite(confidence) &&
                  confidence >= min_confidence;
    if (!loc_success) {
        LOG(WARNING) << "NDT match rejected: confidence=" << confidence
                     << ", converged=" << ndt->hasConverged();
        confidence = 0;
        return false;
    }

    if (options_.enable_icp_adjust_ && loc_inited_) {
        Eigen::Matrix4f adjust_trans;
        CloudPtr input_voxel = VoxelGrid(input, 0.2f);
        pcl_icp_->setInputSource(input_voxel);
        Timer::Evaluate([&]() { pcl_icp_->align(*output, trans); }, "pcl_icp adjust", true);
        adjust_trans = pcl_icp_->getFinalTransformation();

        Eigen::Matrix3f rotation_diff = trans.block<3, 3>(0, 0).transpose() * adjust_trans.block<3, 3>(0, 0);
        Eigen::AngleAxisf angle_axis(rotation_diff);
        float a = angle_axis.angle();
        float d = (trans.block<3, 1>(0, 3) - adjust_trans.block<3, 1>(0, 3)).norm();
        LOG(INFO) << "icp ajust d: " << d << ", a: " << a;

        if (pcl_icp_->hasConverged() && std::fabs(d) <= 0.05 && std::fabs(a) <= 0.05) {
            LOG(INFO) << "icp ajust trans set success";
            trans = adjust_trans;
        }
    }

    Eigen::Matrix3d rot = trans.block<3, 3>(0, 0).cast<double>();
    Quatd q_3d = Quatd(rot);
    Vec3d t_3d = trans.block<3, 1>(0, 3).cast<double>();
    q_3d.normalize();
    pose = SE3(q_3d, t_3d);

    LOG(INFO) << "confidence: " << confidence << ", t: " << t_3d.transpose() << ", succ: " << loc_success;

    return loc_success;
}

bool LidarLoc::CheckStatic(double timestamp) {
    if (parking_) {
        // if (current_vel_b_.norm() < common::options::lo::parking_speed) {
        // LOG(INFO) << "car is in static mode";
        static_count_++;
        if (static_count_ >= lo::parking_count) {
            static_count_ = 0;
            return false;
        }
        return true;
    } else {
        static_count_ = 0;
        return false;
    }
}

void LidarLoc::UpdateState(const CloudPtr& input) { last_timestamp_ = current_timestamp_; }

void LidarLoc::SetInitRltState() {
    UL lock(result_mutex_);
    localization_result_.confidence_ = 0.0;
    localization_result_.timestamp_ = current_timestamp_;
    localization_result_.lidar_loc_valid_ = false;
    localization_result_.status_ = LocalizationStatus::INITIALIZING;
}

bool LidarLoc::LocInited() {
    // UL lock( data_mutex_);
    return loc_inited_;
}

bool LidarLoc::AssignLOPose(double timestamp) {
    UL lock(lo_pose_mutex_);
    SE3 interp_pose;
    NavState best_match;
    // 无法拿到最新的，插值结果都是外推出来的，和真实有时偏差会很大（╯﹏╰）
    // if (!lo_pose_queue_.empty()) {
    //     LOG(INFO) << "lo interp: " << timestamp << " " << lo_pose_queue_.back().timestamp_ << " "
    //               << lo_pose_queue_.back().pose_.translation().transpose();
    // }

    bool pose_interp_success = math::PoseInterp<NavState>(
        timestamp, lo_pose_queue_, [](const NavState& dr) { return dr.timestamp_; },
        [](const NavState& dr) { return dr.GetPose(); }, interp_pose, best_match, 5.0);

    if (pose_interp_success) {
        current_lo_pose_ = interp_pose;
        current_lo_pose_set_ = true;

        current_vel_b_ = best_match.GetRot().inverse() * best_match.GetVel();
        current_vel_ = best_match.GetVel();

        // if (options_.with_height_) {
        //     current_lo_pose_.translation()[2] = map_height_;
        // }

        return true;
    } else {
        current_lo_pose_set_ = false;
        return false;
    }
}

bool LidarLoc::AssignDRPose(double timestamp) {
    UL lock(dr_pose_mutex_);
    SE3 interp_pose;
    NavState best_match;
    bool pose_interp_success = math::PoseInterp<NavState>(
        timestamp, dr_pose_queue_, [](const NavState& dr) { return dr.timestamp_; },
        [](const NavState& dr) { return dr.GetPose(); }, interp_pose, best_match, 5.0);

    if (pose_interp_success) {
        parking_ = best_match.is_parking_;
        current_dr_pose_ = interp_pose;
        current_dr_pose_set_ = true;

        // if (options_.with_height_) {
        //     current_dr_pose_.translation()[2] = map_height_;
        // }

        return true;
    } else {
        parking_ = false;
        current_dr_pose_set_ = false;
        return false;
    }
}

void LidarLoc::Finish() {
    if (map_) {
        LOG(INFO) << "saving maps";
        /// 永久保存时，再存储地图
        if (options_.map_option_.policy_ == TiledMap::DynamicCloudPolicy::PERSISTENT &&
            options_.map_option_.save_dyn_when_quit_ && !has_set_pose_) {
            map_->SaveToBin(true);
            LOG(INFO) << "dynamic maps saved";
        }
    }
}

}  // namespace lightning::loc
