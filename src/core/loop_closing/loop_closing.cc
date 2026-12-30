//
// Created by xiang on 25-4-21.
//

#include "core/loop_closing/loop_closing.h"
#include "core/loop_closing/revisit_geometry.h"
#include "core/background_budget.h"
#include "core/lio/scan_budget.h"
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include "common/keyframe.h"
#include "common/loop_candidate.h"
#include "utils/pointcloud_utils.h"

#include <pcl/common/transforms.h>
#include <pcl/registration/ndt.h>

#include "core/opti_algo/algo_select.h"
#include "core/robust_kernel/cauchy.h"
#include "core/types/edge_se3.h"
#include "core/types/edge_se3_height_prior.h"
#include "core/types/vertex_se3.h"
#include "io/yaml_io.h"

namespace lightning {

LoopClosing::~LoopClosing() {
    if (options_.online_mode_) {
        kf_thread_.Quit();
    }
}

void LoopClosing::Init(const std::string yaml_path) {
    /// setup miao
    miao::OptimizerConfig config(miao::AlgorithmType::LEVENBERG_MARQUARDT,
                                 miao::LinearSolverType::LINEAR_SOLVER_SPARSE_EIGEN, false);
    config.incremental_mode_ = true;
    config.parallel_ = false;
    optimizer_ = miao::SetupOptimizer<6, 3>(config);

    info_motion_.setIdentity();
    info_motion_.block<3, 3>(0, 0) =
        Mat3d::Identity() * 1.0 / (options_.motion_trans_noise_ * options_.motion_trans_noise_);
    info_motion_.block<3, 3>(3, 3) =
        Mat3d::Identity() * 1.0 / (options_.motion_rot_noise_ * options_.motion_rot_noise_);

    info_loops_.setIdentity();
    info_loops_.block<3, 3>(0, 0) = Mat3d::Identity() * 1.0 / (options_.loop_trans_noise_ * options_.loop_trans_noise_);
    info_loops_.block<3, 3>(3, 3) = Mat3d::Identity() * 1.0 / (options_.loop_rot_noise_ * options_.loop_rot_noise_);

    if (!yaml_path.empty()) {
        YAML_IO yaml(yaml_path);

        options_.loop_kf_gap_ = yaml.GetValue<int>("loop_closing", "loop_kf_gap");
        const auto config_yaml = YAML::LoadFile(yaml_path);
        sparse_corrections_ = std::getenv("LF_EXPERIMENT_SPARSE_INPUT") ||
                              (config_yaml["fasterlio"] && config_yaml["fasterlio"]["skip_lidar_num"].as<int>(1) >= 2);
        options_.loop_retry_kf_gap_ = config_yaml["loop_closing"]["loop_retry_kf_gap"].as<int>(5);
        if (options_.loop_retry_kf_gap_ < 1) throw std::invalid_argument("loop_retry_kf_gap must be positive");
        options_.min_id_interval_ = yaml.GetValue<int>("loop_closing", "min_id_interval");
        options_.closest_id_th_ = yaml.GetValue<int>("loop_closing", "closest_id_th");
        options_.max_range_ = yaml.GetValue<double>("loop_closing", "max_range");
        options_.ndt_score_th_ = yaml.GetValue<double>("loop_closing", "ndt_score_th");
        options_.with_height_ = yaml.GetValue<bool>("loop_closing", "with_height");
        options_.revisit_geometry_ = YAML::LoadFile(yaml_path)["loop_closing"]["revisit_geometry"].as<std::string>("control");
        const auto& geometry = options_.revisit_geometry_;
        if (geometry != "control" && geometry != "predicted" && geometry != "isolated" &&
            geometry != "directional" && geometry != "bidirectional" &&
            geometry != "verified" && geometry != "gravity" && geometry != "wide-isolated" &&
            geometry != "baseline-verified" && geometry != "baseline-gravity") {
            throw std::invalid_argument("Unknown loop_closing.revisit_geometry: " + geometry);
        }
        options_.optimize_on_every_keyframe_ =
            YAML::LoadFile(yaml_path)["loop_closing"]["optimize_on_every_keyframe"].as<bool>(true);
    }

    if (options_.online_mode_) {
        LOG(INFO) << "loop closing module is running in online mode";
        kf_thread_.SetProcFunc([this](Keyframe::Ptr kf) { HandleKF(kf); });
        kf_thread_.SetName("handle loop closure");
        kf_thread_.SetMaxSize(std::numeric_limits<size_t>::max());
        kf_thread_.Start();
    }
}

void LoopClosing::AddKF(Keyframe::Ptr kf) {
    if (options_.online_mode_) {
        kf_thread_.AddMessage(kf);
    } else {
        HandleKF(kf);
    }
}

void LoopClosing::HandleKF(Keyframe::Ptr kf) {
    if (kf == last_kf_) {
        return;
    }

    const auto& geometry = options_.revisit_geometry_;
    // The frontend can create several frames while the online worker optimizes a loop.
    // Rebuild the same seed as LaserMapping::MakeKF after the preceding keyframe
    // has been processed. Keep the LIO delta and its multiplication order unchanged.
    if (options_.online_mode_ && last_kf_ && geometry == "control" &&
        std::getenv("LF_EXPERIMENT_ORDERED_LOOP_SEED")) {
        const SE3 delta = last_kf_->GetLIOPose().inverse() * kf->GetLIOPose();
        kf->SetOptPose(last_kf_->GetOptPose() * delta);
    } else if (geometry != "control" && geometry != "baseline-verified" && geometry != "baseline-gravity" && last_kf_) {
        kf->SetOptPose(last_kf_->GetOptPose() * last_kf_->GetLIOPose().inverse() * kf->GetLIOPose());
    }
    cur_kf_ = kf;
    all_keyframes_.emplace_back(kf);

    // 检测回环候选
    DetectLoopCandidates();
    LOG(INFO) << "Graph input " << cur_kf_->GetID() << " " << std::setprecision(16)
              << cur_kf_->GetState().timestamp_ << " " << cur_kf_->GetLIOPose().translation().transpose();

    if (options_.verbose_) {
        LOG(INFO) << "lc: get kf " << cur_kf_->GetID() << " candi: " << candidates_.size();
    }

    // 计算回环位姿
    ComputeLoopCandidates();

    // 位姿图优化
    PoseOptimization();

    last_kf_ = kf;
}

void LoopClosing::DetectLoopCandidates() {
    candidates_.clear();

    auto& kfs_mapping = all_keyframes_;
    Keyframe::Ptr check_first = nullptr;

    if (last_loop_kf_ && (cur_kf_->GetID() - last_loop_kf_->GetID()) <= options_.loop_kf_gap_) {
        LOG(INFO) << "skip because last loop kf: " << last_loop_kf_->GetID();
        return;
    }
    if (last_attempt_kf_ && cur_kf_->GetID() - last_attempt_kf_->GetID() < options_.loop_retry_kf_gap_) {
        return;
    }

    // A junction briefly opens the view. Keep the approach check across that transition.
    const auto recent = std::min<size_t>(4, kfs_mapping.size());
    const bool near_corridor = std::any_of(kfs_mapping.rbegin(), kfs_mapping.rbegin() + recent,
                                           [](const auto& frame) { return frame->ParallelWallsAtStart(); });
    const auto passage = sampling::LastPassage(kfs_mapping.size(), [&](size_t i) {
        return kfs_mapping[i]->ParallelWallsAtStart();
    });
    for (auto kf : kfs_mapping) {
        if (check_first != nullptr && abs(int(kf->GetID() - check_first->GetID())) <= options_.min_id_interval_) {
            // 同条轨迹内，跳过一定的ID区间
            continue;
        }

        if (abs(int(kf->GetID() - cur_kf_->GetID())) < options_.closest_id_th_) {
            /// 在同一条轨迹中，如果间隔太近，就不考虑回环
            break;
        }

        Vec3d dt = kf->GetOptPose().translation() - cur_kf_->GetOptPose().translation();
        double t2d = dt.head<2>().norm();  // x-y distance
        double range_th = options_.max_range_;

        if (t2d < range_th) {
            if (near_corridor || kf->ParallelWallsAtStart() || kf->GetID() < passage) {
                const Vec3d anchor = kf->GetLIOPose().translation();
                if (!sampling::Reapproached(kf->GetID(), cur_kf_->GetID(), [&](size_t i) {
                        return (kfs_mapping.at(i)->GetLIOPose().translation() - anchor).norm();
                    })) continue;
            }
            LoopCandidate c(kf->GetID(), cur_kf_->GetID());
            c.Tij_ = kf->GetLIOPose().inverse() * cur_kf_->GetLIOPose();

            candidates_.emplace_back(c);
            check_first = kf;
        }
    }

    if (!candidates_.empty()) {
        last_attempt_kf_ = cur_kf_;
    }

    if (options_.verbose_ && !candidates_.empty()) {
        LOG(INFO) << "lc candi: " << candidates_.size();
    }
}

void LoopClosing::ComputeLoopCandidates() {
    if (candidates_.empty()) {
        return;
    }

    // 执行计算
    // All targets in this attempt share one immutable present scan. Keep
    // neither the decoded cloud nor its four resolutions across keyframes.
    SourcePyramid source;
    for (auto& c : candidates_) {
        const auto start = std::chrono::steady_clock::now();
        const bool cached = bool(source.levels.back());
        ComputeForCandidate(c, source);
        const auto elapsed = std::chrono::steady_clock::now() - start;
        const Vec3d separation = all_keyframes_.at(c.idx2_)->GetOptPose().translation() -
                                 all_keyframes_.at(c.idx1_)->GetOptPose().translation();
        LOG(INFO) << "Revisit match " << c.idx1_ << " " << c.idx2_
                  << " xy_m " << separation.head<2>().norm() << " dz_m " << separation.z()
                  << " cached " << cached << " wall_ms "
                  << std::chrono::duration<double, std::milli>(elapsed).count();
    }
    // 保存成功的候选
    std::vector<LoopCandidate> succ_candidates;
    for (const auto& lc : candidates_) {
        LOG(INFO) << "candi " << lc.idx1_ << ", " << lc.idx2_ << " s: " << lc.ndt_score_;
        if (!(lc.ndt_score_ > options_.ndt_score_th_))
            LOG(INFO) << "Revisit rejected score " << lc.idx1_ << " " << lc.idx2_ << " " << lc.ndt_score_;
        if (lc.ndt_score_ > options_.ndt_score_th_) {
            // With sparse scans, one NDT match can rotate the whole graph before
            // the independent bidirectional revisit check sees the original drift.
            // Leave large vertical discrepancies on long baselines to that check.
            if (sparse_corrections_ && !options_.with_height_ &&
                std::getenv("LF_EXPERIMENT_VERIFIED_REVISITS") && std::getenv("LF_EXPERIMENT_GAP_COAST")) {
                const auto& a = all_keyframes_.at(lc.idx1_);
                const auto& b = all_keyframes_.at(lc.idx2_);
                const SE3 innovation = b->GetOptPose().inverse() * a->GetOptPose() * lc.Tij_;
                // A low-confidence edge with a large angular innovation can
                // move a long downstream section even when dz is small.
                if (lc.ndt_score_ < 1. && (innovation.so3().log().norm() > .02 ||
                                          innovation.translation().norm() > .6)) {
                    LOG(INFO) << "Revisit weak innovation " << lc.idx1_ << " " << lc.idx2_
                              << " m " << innovation.translation().norm()
                              << " rad " << innovation.so3().log().norm();
                    continue;
                }
                const double dz = (a->GetOptPose() * lc.Tij_).translation().z() - b->GetOptPose().translation().z();
                if (std::abs(dz) > 2.) {
                    double traveled = 0.;
                    for (int j = lc.idx2_; j > lc.idx1_ && traveled <= 150.; --j) {
                        traveled += (all_keyframes_[j]->GetLIOPose().translation() -
                                     all_keyframes_[j - 1]->GetLIOPose().translation()).norm();
                    }
                    if (traveled > 150.) {
                        LOG(INFO) << "Revisit deferred to geometry " << lc.idx1_ << " " << lc.idx2_ << " dz " << dz;
                        continue;
                    }
                }
            }
            succ_candidates.emplace_back(lc);
        }
    }

    if (options_.verbose_) {
        LOG(INFO) << "success: " << succ_candidates.size() << "/" << candidates_.size();
    }

    candidates_.swap(succ_candidates);
}

void LoopClosing::ComputeForCandidate(lightning::LoopCandidate& c, SourcePyramid& source) {
    LOG(INFO) << "aligning " << c.idx1_ << " with " << c.idx2_;
    const auto& geometry = options_.revisit_geometry_;
    const bool baseline_refinement = geometry == "baseline-verified" || geometry == "baseline-gravity";
    if (geometry != "control" && geometry != "predicted" && !baseline_refinement) {
        ComputeIsolatedCandidate(c);
        return;
    }
    const int submap_idx_range = 40;
    auto kf1 = all_keyframes_.at(c.idx1_), kf2 = all_keyframes_.at(c.idx2_);

    BackgroundBudget budget(options_.online_mode_, true);
    auto build_submap = [this, &budget](int given_id, bool build_in_world) -> CloudPtr {
        CloudPtr submap(new PointCloudType);
        // Avoid a growth copy of the full submap on the loop worker.
        size_t count = 0;
        for (int idx = -submap_idx_range; idx < submap_idx_range; idx += 4) {
            const int id = given_id + idx;
            if (id >= 0 && static_cast<size_t>(id) < all_keyframes_.size()) {
                count += all_keyframes_.at(id)->CloudSize();
            }
        }
        submap->points.reserve(count);
        PointCloudType transformed;
        for (int idx = -submap_idx_range; idx < submap_idx_range; idx += 4) {
            int id = idx + given_id;
            if (id < 0 || id >= all_keyframes_.size()) {
                continue;
            }

            auto kf = all_keyframes_[id];
            CloudPtr cloud = kf->GetCloud();

            // RemoveGround(cloud, 0.1);

            if (cloud->empty()) {
                continue;
            }

            // 转到世界系下
            SE3 Twb = kf->GetLIOPose();

            if (!build_in_world) {
                Twb = all_keyframes_.at(given_id)->GetLIOPose().inverse() * Twb;
            }

            pcl::transformPointCloud(*cloud, transformed, Twb.matrix());
            *submap += transformed;
            budget.Checkpoint();
        }
        return submap;
    };

    auto submap_kf1 = build_submap(kf1->GetID(), true);

    if (!source.scan) source.scan = kf2->GetCloud();
    const auto& submap_kf2 = source.scan;

    if (submap_kf1->empty() || submap_kf2->empty()) {
        c.ndt_score_ = 0;
        return;
    }

    const SE3 initial = geometry == "predicted" ?
        kf1->GetLIOPose() * kf1->GetOptPose().inverse() * kf2->GetOptPose() : kf2->GetLIOPose();
    Mat4f Tw2 = initial.matrix().cast<float>();

    /// 不同分辨率下的匹配
    CloudPtr output(new PointCloudType);
    constexpr double res[]{10.0, 5.0, 2.0, 1.0};
    static_assert(std::size(res) == std::tuple_size<decltype(source.levels)>::value);
    for (size_t level = 0; level < std::size(res); ++level) {
        const double r = res[level];
        pcl::NormalDistributionsTransform<PointType, PointType> ndt;
        ndt.setTransformationEpsilon(0.05);
        ndt.setStepSize(0.7);
        ndt.setMaximumIterations(40);

        ndt.setResolution(r);
        const auto rough_map1 = VoxelGrid(submap_kf1, r * 0.1);
        budget.Checkpoint();
        auto& rough_map2 = source.levels[level];
        if (!rough_map2) rough_map2 = VoxelGrid(submap_kf2, r * 0.1);
        budget.Checkpoint();
        ndt.setInputTarget(rough_map1);
        ndt.setInputSource(rough_map2);
        budget.Checkpoint();

        ndt.align(*output, Tw2);
        budget.Checkpoint();
        Tw2 = ndt.getFinalTransformation();

        c.ndt_score_ = ndt.getTransformationProbability();
    }

    Mat4d T = Tw2.cast<double>();
    Quatd q(T.block<3, 3>(0, 0));
    q.normalize();
    Vec3d t = T.block<3, 1>(0, 3);

    c.Tij_ = kf1->GetLIOPose().inverse() * SE3(q, t);
    submap_kf1.reset();
    output.reset();
    if (baseline_refinement && c.ndt_score_ > options_.ndt_score_th_) ComputeIsolatedCandidate(c);

    // pcl::io::savePCDFileBinaryCompressed(
    //     "./data/lc_" + std::to_string(c.idx1_) + "_" + std::to_string(c.idx2_) + "_out.pcd", *output);
    // pcl::io::savePCDFileBinaryCompressed(
    //     "./data/lc_" + std::to_string(c.idx1_) + "_" + std::to_string(c.idx2_) + "_tgt.pcd", *rough_map1);
}

void LoopClosing::ComputeIsolatedCandidate(LoopCandidate& candidate) {
    const int history_id = candidate.idx1_;
    const int query_id = candidate.idx2_;
    const auto& history = all_keyframes_.at(history_id);
    const auto& query = all_keyframes_.at(query_id);
    const auto build = [this](int anchor, const std::vector<int>& offsets, int last) {
        CloudPtr submap(new PointCloudType);
        size_t count = 0;
        for (const int offset : offsets) {
            const int id = anchor + offset;
            if (id >= 0 && id <= last) count += all_keyframes_.at(id)->CloudSize();
        }
        submap->points.reserve(count);
        PointCloudType transformed;
        const SE3 inverse_anchor = all_keyframes_.at(anchor)->GetLIOPose().inverse();
        for (const int offset : offsets) {
            const int id = anchor + offset;
            if (id < 0 || id > last) continue;
            const auto& frame = all_keyframes_.at(id);
            const auto state = frame->GetState();
            const SE3 lidar_to_imu(state.offset_R_lidar_, state.offset_t_lidar_);
            const SE3 lidar_to_anchor = inverse_anchor * frame->GetLIOPose() * lidar_to_imu;
            pcl::transformPointCloud(*frame->GetCloud(), transformed, lidar_to_anchor.matrix());
            *submap += transformed;
        }
        return submap;
    };

    // Keep both coarse registration and refinement independent of the query traversal.
    const auto& mode = options_.revisit_geometry_;
    auto target = mode == "wide-isolated"
        ? build(history_id, {-40, -36, -32, -28, -24, -20, -16, -12, -8, -4,
                             0, 4, 8, 12, 16, 20, 24, 28, 32, 36}, query_id - 9)
        : build(history_id, {-16, -12, -8, -4, 0, 4, 8, 12, 16}, query_id - 9);
    if (target->empty()) return;
    // Preserve the baseline measurement unless held geometry independently supports refinement.
    if (mode != "baseline-verified" && mode != "baseline-gravity") {
        const auto source = build(query_id, {0}, query_id);
        if (source->empty()) return;

        Mat4f pose = (history->GetOptPose().inverse() * query->GetOptPose()).matrix().cast<float>();
        PointCloudType result;
        for (const double resolution : {10.0, 5.0, 2.0, 1.0}) {
            pcl::NormalDistributionsTransform<PointType, PointType> ndt;
            ndt.setTransformationEpsilon(0.05);
            ndt.setStepSize(0.7);
            ndt.setMaximumIterations(40);
            ndt.setResolution(resolution);
            ndt.setInputTarget(VoxelGrid(target, 0.1 * resolution));
            ndt.setInputSource(VoxelGrid(source, 0.1 * resolution));
            ndt.align(result, pose);
            pose = ndt.getFinalTransformation();
            if (!pose.allFinite() || !ndt.hasConverged()) return;
            if (resolution == 1.0) candidate.ndt_score_ = ndt.getTransformationProbability();
        }
        const Mat4d measurement = pose.cast<double>();
        candidate.Tij_ = SE3(Quatd(measurement.topLeftCorner<3, 3>()).normalized(), measurement.topRightCorner<3, 1>());
    }
    if (mode == "isolated" || mode == "wide-isolated" || !(candidate.ndt_score_ > options_.ndt_score_th_)) return;

    constexpr double leaf = 0.26;
    const revisit::Surfaces fit_history(VoxelGrid(target, leaf));
    target.reset();
    const revisit::Surfaces fit_query(VoxelGrid(build(query_id, {-4, -2, 0}, query_id), leaf));
    const bool gravity_only = mode == "gravity" || mode == "baseline-gravity";
    const bool directional_weights = mode == "bidirectional" || mode == "directional";
    Mat6d* information = directional_weights ? &candidate.revisit_information_ : nullptr;
    bool refined = false;
    if (mode != "directional") {
        const revisit::Surfaces held_history(
            VoxelGrid(build(history_id, {-14, -10, -6, -2, 2, 6, 10, 14}, query_id - 9), leaf));
        const revisit::Surfaces held_query(VoxelGrid(build(query_id, {-3, -1}, query_id), leaf));
        const Vec3d vertical = history->GetLIOPose().so3().inverse() * Vec3d::UnitZ();
        refined = revisit::Refine(fit_history, fit_query, &held_history, &held_query,
                                  info_loops_, candidate.Tij_, information, gravity_only ? &vertical : nullptr);
    } else {
        refined = revisit::Refine(fit_history, fit_query, nullptr, nullptr, info_loops_, candidate.Tij_, information);
    }
    candidate.has_revisit_information_ = refined && directional_weights;
    if (refined) {
        LOG(INFO) << "revisit refined " << candidate.idx1_ << " " << candidate.idx2_ << " using " << mode;
    }
}

void LoopClosing::PoseOptimization() {
    auto v = std::make_shared<miao::VertexSE3>();
    v->SetId(cur_kf_->GetID());
    v->SetEstimate(cur_kf_->GetOptPose());
    // Relative edges alone leave the world frame undetermined. Pin only
    // the gauge, never the height of later frames on ramps or stairs.
    if (sparse_corrections_ && !options_.with_height_ && kf_vert_.empty())
        v->SetFixed(true);

    optimizer_->AddVertex(v);
    kf_vert_.emplace_back(v);

    /// 上一个关键帧的运动约束
    /// TODO 3D激光最好是跟前面多个帧都有关联

    for (int i = 1; i < 3; i++) {
        int id = cur_kf_->GetID() - i;
        if (id >= 0) {
            auto last_kf = all_keyframes_[id];
            auto e = std::make_shared<miao::EdgeSE3>();
            e->SetVertex(0, optimizer_->GetVertex(last_kf->GetID()));
            e->SetVertex(1, v);

            SE3 motion = last_kf->GetLIOPose().inverse() * cur_kf_->GetLIOPose();
            e->SetMeasurement(motion);
            e->SetInformation(info_motion_);
            optimizer_->AddEdge(e);
        }
    }

    if (options_.with_height_) {
        /// 高度约束
        auto e = std::make_shared<miao::EdgeHeightPrior>();
        e->SetVertex(0, v);
        e->SetMeasurement(0);
        e->SetInformation(Mat1d::Identity() * 1.0 / (options_.height_noise_ * options_.height_noise_));
        optimizer_->AddEdge(e);
    }

    /// 回环的约束
    for (auto& c : candidates_) {
        auto e = std::make_shared<miao::EdgeSE3>();
        e->SetVertex(0, optimizer_->GetVertex(c.idx1_));
        e->SetVertex(1, optimizer_->GetVertex(c.idx2_));
        e->SetMeasurement(c.Tij_);
        e->SetInformation(c.has_revisit_information_ ? c.revisit_information_ : info_loops_);

        auto rk = std::make_shared<miao::RobustKernelCauchy>();
        rk->SetDelta(options_.rk_loop_th_);
        e->SetRobustKernel(rk);

        optimizer_->AddEdge(e);
        edge_loops_.emplace_back(e);
    }

    if (optimizer_->GetEdges().empty()) {
        return;
    }

    // Odometry-only vertices already start at the relative-pose solution.
    if (!options_.optimize_on_every_keyframe_ && candidates_.empty()) {
        return;
    }

    optimizer_->InitializeOptimization();
    optimizer_->SetVerbose(false);

    std::vector<SE3> before_solve;
    before_solve.reserve(kf_vert_.size());
    for (const auto& vertex : kf_vert_) before_solve.push_back(vertex->Estimate());
    optimizer_->Optimize(20);
    /// remove outliers
    int cnt_outliers = 0;
    bool rejected = false;
    for (auto& e : edge_loops_) {
        if (e->Level() != 0) {
            ++cnt_outliers;
            continue;
        }
        if (e->GetRobustKernel() == nullptr) {
            continue;
        }

        if (!std::isfinite(e->Chi2()) || e->Chi2() > e->GetRobustKernel()->Delta()) {
            e->SetLevel(1);
            rejected = true;
            cnt_outliers++;
        } else {
            e->SetRobustKernel(nullptr);
        }
    }

    // Screen with the original noise model. Only after the robust test, reduce
    // the leverage of weak scan matches across intervals without inertial support.
    // Only new edges are considered, so subsequent solves cannot compound it.
    bool reweighted = false;
    if (sparse_corrections_ && !options_.with_height_ && std::getenv("LF_EXPERIMENT_VERIFIED_REVISITS") &&
        std::getenv("LF_EXPERIMENT_GAP_COAST")) {
        for (size_t i = 0; i < candidates_.size(); ++i) {
            const auto& c = candidates_[i];
            const auto& edge = edge_loops_[edge_loops_.size() - candidates_.size() + i];
            if (edge->Level() != 0 || c.has_revisit_information_ || c.ndt_score_ >= 1.) continue;
            const auto& a = all_keyframes_.at(c.idx1_);
            const auto& b = all_keyframes_.at(c.idx2_);
            const double dt = b->GetState().timestamp_ - a->GetState().timestamp_;
            const double coast = b->imu_coast_seconds_ - a->imu_coast_seconds_;
            // Require a full recovery horizon of accumulated coasting within
            // this edge. A short burst can have a large fraction on a short loop.
            if (!(dt > 0. && coast >= 20. && coast > .1 * dt)) continue;
            // Triple the nominal standard deviations, preserving anisotropy.
            edge->SetInformation(info_loops_ / 9.);
            reweighted = true;
            LOG(INFO) << "Weak revisit during coast " << c.idx1_ << " " << c.idx2_ << " " << coast / dt;
        }
    }
    // Publish/export a solution that no longer contains the rejected constraints.
    if (rejected || reweighted) {
        // Avoid retaining the free graph's gauge shift from a rejected solve.
        for (size_t i = 0; i < kf_vert_.size(); ++i) kf_vert_[i]->SetEstimate(before_solve[i]);
        optimizer_->InitializeOptimization();
        optimizer_->Optimize(20);
    }
    for (const auto& e : edge_loops_) {
        if (e->Level() == 0 && e->GetVertex(1)->GetId() == cur_kf_->GetID()) {
            last_loop_kf_ = cur_kf_;
            break;
        }
    }

    for (size_t i = 0; i < candidates_.size(); ++i) {
        const auto& c = candidates_[i];
        const auto& edge = edge_loops_[edge_loops_.size() - candidates_.size() + i];
        const auto residual = [&](const SE3& a, const SE3& b) {
            return (a * c.Tij_).translation().z() - b.translation().z();
        };
        LOG(INFO) << "Revisit solve " << c.idx1_ << " " << c.idx2_ << " " << c.ndt_score_
                  << " " << edge->Level() << " " << edge->Chi2()
                  << " " << residual(before_solve.at(c.idx1_), before_solve.at(c.idx2_))
                  << " " << residual(kf_vert_.at(c.idx1_)->Estimate(), kf_vert_.at(c.idx2_)->Estimate());
    }
    if (options_.verbose_) {
        LOG(INFO) << "loop outliers: " << cnt_outliers << "/" << edge_loops_.size();
    }

    /// get results
    for (auto& vert : kf_vert_) {
        SE3 pose = vert->Estimate();
        all_keyframes_[vert->GetId()]->SetOptPose(pose);
    }

    if (loop_cb_) {
        loop_cb_();
    }

    LOG(INFO) << "optimize finished, loops: " << edge_loops_.size();

    // LOG(INFO) << "lc: cur kf " << cur_kf_->GetID() << ", opt: " << cur_kf_->GetOptPose().translation().transpose()
    //           << ", lio: " << cur_kf_->GetLIOPose().translation().transpose();
}

}  // namespace lightning
