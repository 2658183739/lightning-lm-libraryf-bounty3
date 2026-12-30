//
// Created by xiang on 25-5-6.
//

#include <cstdlib>
#include <limits>
#if defined(__GLIBC__)
#include <malloc.h>
#endif
#include "core/system/slam.h"
#include "core/system/map_transaction162.h"
#include "core/system/map_integrity.h"
#include "core/lio/compact_pcd.h"
#include "core/g2p5/g2p5.h"
#include "core/lio/laser_mapping.h"
#include "core/loop_closing/loop_closing.h"
#include "core/maps/tiled_map.h"
#include "core/localization/global_localization.h"
#include "ui/pangolin_window.h"
#include "wrapper/ros_utils.h"
#include "wrapper/online_visualization.h"
#include "utils/console.h"
#include "utils/replay_match.h"
#include "wrapper/slam_recorder.h"

#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <iomanip>
#include "utils/deploy_grid.h"
#ifndef LF_NO_OPENCV
#include <opencv2/opencv.hpp>
#endif

namespace lightning {

SlamSystem::SlamSystem(lightning::SlamSystem::Options options) : options_(options) {}

bool SlamSystem::Init(const std::string& yaml_path) {
    pre_revisit_z_.clear();
    lio_ = std::make_shared<LaserMapping>();
    if (!lio_->Init(yaml_path)) {
        LOG(ERROR) << "failed to init lio module";
        return false;
    }

    lio_->SetOdometryCallback([this](const auto& g) {
        if (!gravity_pub_ || !gravity_pub_->get_subscription_count()) return;
        geometry_msgs::msg::PoseStamped msg;
        msg.header.frame_id = "odom_gravity";
        msg.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(g.stamp * 1e9)));
        msg.pose.position.x = g.position.x();
        msg.pose.position.y = g.position.y();
        msg.pose.position.z = g.position.z();
        const auto& q = g.orientation.unit_quaternion();
        msg.pose.orientation.x = q.x();
        msg.pose.orientation.y = q.y();
        msg.pose.orientation.z = q.z();
        msg.pose.orientation.w = q.w();
        gravity_pub_->publish(msg);
    });

    auto yaml = YAML::LoadFile(yaml_path);
    if (!options_.recording_directory_.empty()) {
        recorder_ = std::make_unique<SlamRecorder>(options_.recording_directory_, yaml_path);
        lio_->SetInputCallback([this](const MeasureGroup& input) { recorder_->Record(input); });
    }
    options_.with_loop_closing_ = yaml["system"]["with_loop_closing"].as<bool>();
    options_.with_visualization_ = yaml["system"]["with_ui"].as<bool>();
    options_.with_2dvisualization_ = yaml["system"]["with_2dui"].as<bool>();
    options_.with_gridmap_ = yaml["system"]["with_g2p5"].as<bool>();
    options_.step_on_kf_ = yaml["system"]["step_on_kf"].as<bool>();

    if (options_.with_loop_closing_) {
        LOG(INFO) << "slam with loop closing";
        LoopClosing::Options options;
        options.online_mode_ = options_.online_mode_;
        lc_ = std::make_shared<LoopClosing>(options);
        lc_->Init(yaml_path);
    }

    if (options_.with_visualization_) {
        LOG(INFO) << "slam with 3D UI";
        ui_ = std::make_shared<ui::PangolinWindow>();
        ui_->Init();

        lio_->SetUI(ui_);
    }

    if (options_.with_gridmap_) {
        g2p5::G2P5::Options opt;
        opt.online_mode_ = options_.online_mode_;

        g2p5_ = std::make_shared<g2p5::G2P5>(opt);
        g2p5_->Init(yaml_path);

        if (options_.with_loop_closing_) {
            /// 当发生回环时，触发一次重绘
            lc_->SetLoopClosedCB([this]() { g2p5_->RedrawGlobalMap(); });
        }

        if (options_.with_2dvisualization_) {
#ifdef LF_NO_OPENCV
            LOG(ERROR) << "2D preview requires LF_NO_OPENCV=OFF. Grid export remains available without preview.";
            return false;
#else
            g2p5_->SetMapUpdateCallback([this](g2p5::G2P5MapPtr map) {
                cv::Mat image = map->ToCV();
                cv::imshow("map", image);

                if (options_.step_on_kf_) {
                    cv::waitKey(0);

                } else {
                    cv::waitKey(10);
                }
            });
#endif
        }
    }

    if (options_.online_mode_) {
        LOG(INFO) << "online mode, creating ros2 node ... ";

        /// subscribers
        node_ = std::make_shared<rclcpp::Node>("lightning_slam");
        if (std::getenv("LF_EXPERIMENT_GAP_COAST"))
            gravity_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
                "~/gravity_pose", rclcpp::QoS(5).best_effort());
        if (options_.with_rviz_) rviz_ = std::make_shared<OnlineVisualization>(node_);

        imu_topic_ = yaml["common"]["imu_topic"].as<std::string>();
        cloud_topic_ = yaml["common"]["lidar_topic"].as<std::string>();
        livox_topic_ = yaml["common"]["livox_lidar_topic"].as<std::string>();

        const bool catch_up = std::getenv("LF_EXPERIMENT_ADAPTIVE_INPUT") &&
                              yaml["fasterlio"]["lidar_type"].as<int>(0) == 3;
        // A short scheduler stall can deliver several seconds of M20 traffic
        // in a burst. Keep both DDS histories bounded across the same interval.
        auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(catch_up ? 1600 : 1000));
        auto lidar_qos = rclcpp::QoS(rclcpp::KeepLast(16));
        const auto reliability = yaml["common"]["sensor_qos"].as<std::string>("best_effort");
        if (reliability == "best_effort") { imu_qos.best_effort(); lidar_qos.best_effort(); }
        else if (reliability != "reliable") throw std::invalid_argument("sensor_qos must be reliable or best_effort");

        const auto enqueue_imu = [this, trace = ReplayTrace("imu.ns")](const sensor_msgs::msg::Imu& msg) {
            trace(msg.header.stamp);
            console::ReceivedImu();
            IMUPtr imu = std::make_shared<IMU>();
            imu->timestamp = ToSec(msg.header.stamp);
            imu->linear_acceleration =
                Vec3d(msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z);
            imu->angular_velocity =
                Vec3d(msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z);

            const auto queued = imu_audit_.Receive(imu_sub_, 200);
            sensor_queue_.AddMessage([this, imu, queued]() {
                imu_audit_.Observe(queued);
                ProcessIMU(imu);
            }, sizeof(IMU) + 128);
        };
        // A ready DDS reader gets one executor turn regardless of its backlog.
        // After a stall, taking one IMU per cloud can mimic a sensor outage.
        // Keep the default mutually exclusive callback group and bound catch-up
        // to just over one nominal scan of IMU data. Never wait for new input.
        imu_sub_ = node_->create_subscription<sensor_msgs::msg::Imu>(
            imu_topic_, imu_qos, [this, enqueue_imu, catch_up](sensor_msgs::msg::Imu::SharedPtr msg) {
                enqueue_imu(*msg);
                if (!catch_up) return;
                sensor_msgs::msg::Imu pending;
                rclcpp::MessageInfo info;
                constexpr int kMaxBatch = 32;
                for (int i = 1; i < kMaxBatch && imu_sub_->take(pending, info); ++i) {
                    enqueue_imu(pending);
                }
            });

        auto cloud_qos = lidar_qos;
        if (catch_up) cloud_qos.keep_last(64);
        cloud_sub_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
            cloud_topic_, cloud_qos, [this, trace = ReplayTrace("lidar.ns")](sensor_msgs::msg::PointCloud2::SharedPtr cloud) {
                trace(cloud->header.stamp);
                console::ReceivedLidar();
                const auto queued = lidar_audit_.Receive(cloud_sub_, 10);
                sensor_queue_.AddMessage([this, cloud, queued]() {
                    lidar_audit_.Observe(queued);
                    ProcessLidar(cloud);
                }, cloud->data.size() + sizeof(*cloud) + 256);
            });

        livox_sub_ = node_->create_subscription<livox_ros_driver2::msg::CustomMsg>(
            livox_topic_, lidar_qos, [this](livox_ros_driver2::msg::CustomMsg ::SharedPtr cloud) {
                console::ReceivedLidar();
                const auto queued = lidar_audit_.Receive(livox_sub_, 10);
                sensor_queue_.AddMessage([this, cloud, queued]() {
                    lidar_audit_.Observe(queued);
                    ProcessLidar(cloud);
                }, cloud->points.size() * sizeof(cloud->points[0]) + sizeof(*cloud) + 128);
            });

        savemap_service_ = node_->create_service<SaveMapService>(
            "lightning/save_map", [this](SaveMapService::Request::SharedPtr req,
                                         SaveMapService::Response::SharedPtr res) { SaveMap(req, res); });

        adaptive_preview_ = std::getenv("LF_EXPERIMENT_PREVIEW_BUDGET") != nullptr;
        sensor_queue_.SetName("sensor input");
        sensor_queue_.SetMaxSize(4096);
        // Retain the existing message-count cap and finite byte budget.
        // Leave headroom for deserialized clouds while the worker catches up.
        sensor_queue_.SetMaxBytes((catch_up ? 256 : 128) * 1024 * 1024);
        sensor_queue_.SetProcFunc([](const std::function<void()>& process) { process(); });
        sensor_queue_.Start();
        LOG(INFO) << "online slam node has been created.";
    }

    return true;
}

SlamSystem::~SlamSystem() {
    sensor_queue_.Quit();
    if (adaptive_preview_) {
        LOG(INFO) << "Preview samples: peak_messages=" << preview_budget_.peak_messages
                  << " peak_bytes=" << preview_budget_.peak_bytes;
    }
    FinishRecording();
    LOG(INFO) << "SLAM input: lidar=" << lidar_messages_ << ", imu=" << imu_messages_;
    if (lc_) lc_->WaitUntilIdle();
    if (ui_) {
        ui_->Quit();
    }
}

void SlamSystem::StartSLAM(std::string map_name) {
    if (finalized_) throw std::logic_error("Start a new SLAM process after final save");
    map_name_ = map_name;
    running_ = true;
    console::State("mapping");
}

void SlamSystem::SaveMap(const SaveMapService::Request::SharedPtr request,
                         SaveMapService::Response::SharedPtr response) {
    if (request->map_id.empty() || request->map_id == "." || request->map_id == ".." ||
        request->map_id.find_first_of("/\\") != std::string::npos) {
        LOG(ERROR) << "map_id must be a directory name";
        response->response = 2;
        return;
    }
    map_name_ = request->map_id;
    std::string save_path = "./data/" + map_name_ + "/";

    try {
        response->response = SaveMap(save_path) ? 0 : 3;
    } catch (const std::exception& e) {
        LOG(ERROR) << "Map save failed: " << e.what();
        response->response = 2;
    }
}

bool SlamSystem::SaveMap(const std::string& path) try {
    sensor_queue_.WaitUntilIdle();
    if (lc_) lc_->WaitUntilIdle();
    if (lio_->ExportQuarantined()) {
        lio_->QuarantineExport();
        LOG(ERROR) << "Map export blocked by prior quarantine. Restart with a fresh mapping session";
        return false;
    }
    if (!lio_->CanExport()) {
        LOG(ERROR) << "Map export blocked by unresolved tracking or invalid motion";
        return false;
    }
    if (lio_->GetAllKeyframes().empty()) {
        LOG(ERROR) << "No keyframes to save; provide LiDAR and IMU data first";
        return false;
    }
    const std::string destination = path.empty() ? "./data/" + map_name_ + "/" : path;
    console::Event("Saving map: " + destination);
    deploy::MapTransaction tx(destination);
    const auto save_path = tx.Directory().string();

    // The save service and subscriptions share ROS's mutually exclusive default
    // callback group. Both worker queues are idle and the destination was checked.
    // Repeated exports and retries only read retained frames, never the live index.
    if (options_.final_save_ && !finalized_) {
        running_ = false;
        finalized_ = true;
        imu_sub_.reset();
        cloud_sub_.reset();
        livox_sub_.reset();
        lio_->ReleaseTrackingIndex();
#if defined(__GLIBC__)
        ::malloc_trim(0);
#endif
        console::Event("Final save: sensor intake closed. Restart SLAM for a new mapping session.");
    }
    if (std::getenv("LF_EXPERIMENT_EXPORT_PAIRED_INDEX")) {
        const auto paired_path = std::filesystem::path(save_path) / "before-verified";
        std::filesystem::create_directories(paired_path);
        const auto control_map = lio_->GetGlobalMap(!options_.with_loop_closing_);
        if (!control_map || control_map->empty() ||
            pcl::io::savePCDFileBinaryCompressed((paired_path / "global.pcd").string(), *control_map) < 0 ||
            !loc::GlobalLocalization::SaveIndex(paired_path.string(), lio_->GetAllKeyframes(),
                                                options_.with_loop_closing_)) {
            LOG(ERROR) << "Failed to export the paired control map";
            return false;
        }
    }
    const auto graph = lio_->GetAllKeyframes();
    // FinalizeVerifiedRevisits mutates the poses once per keyframe count.
    // Preserve its input on retries and repeated saves of the same graph.
    if (pre_revisit_z_.size() != graph.size()) {
        std::vector<double> snapshot;
        snapshot.reserve(graph.size());
        for (const auto& kf : graph) snapshot.push_back(kf->GetOptPose().translation().z());
        pre_revisit_z_.swap(snapshot);
    }
    deploy::PoseTransaction<std::vector<Keyframe::Ptr>, SE3> rollback(graph);
    auto vertices = LoopClosing::BeginSave(lc_.get());
    bool export_only = false;
    bool audit_levels = false;
    {
        if (lc_) lc_->FinalizeVerifiedRevisits();
        if (!lio_->AlignRecoveredFrames()) {
            lio_->QuarantineExport();
            LOG(ERROR) << "Map export blocked by quarantine inconsistent re-entry. Restoring graph poses";
            return false;
        }
        if (lc_) export_only = lc_->RefineRecoveredExport(graph, lio_->TrustedPrefixSize());
        deploy::MapIntegrity test;
        const auto& head = graph.front();
        const auto& tail = graph.back();
        const Vec3d start = head->GetLIOPose().translation();
        const Vec3d fixed = head->GetOptPose().translation();
        Vec3d previous = start;
        for (const auto& frame : graph) {
            const auto raw = frame->GetLIOPose(), opt = frame->GetOptPose();
            if (!raw.matrix().allFinite() || !opt.matrix().allFinite()) {
                test.arc_m = std::numeric_limits<double>::infinity();
                break;
            }
            test.arc_m += (raw.translation() - previous).norm();
            previous = raw.translation();
            const double change = (opt.translation() - fixed).head<2>().norm() -
                                  (previous - start).head<2>().norm();
            test.chord_error_m = std::max(test.chord_error_m, std::abs(change));
        }
        test.elapsed_s = tail->GetState().timestamp_ - head->GetState().timestamp_;
        test.missing_s = std::max(tail->imu_coast_seconds_ - head->imu_coast_seconds_,
                                  tail->lidar_gap_seconds_ - head->lidar_gap_seconds_);
        const auto& level = lio_->GravityPose();
        test.tilt_change = lio_->MaxLevelTilt();
        audit_levels = test.missing_s > std::max(3., .08 * test.elapsed_s) && level.stamp > 0.;
        const auto state = lio_->GetState();
        if (level.stamp > 0. && std::abs(level.stamp - state.timestamp_) < .001) {
            const Vec3d up = -head->GetState().grav_.vec_.normalized();
            test.gravity_error_m = (state.pos_ - start).dot(up) - level.position.z();
            test.verified_vertical_change_m = up.z() * ((tail->GetOptPose().translation().z() - fixed.z()) -
                                                       (pre_revisit_z_.back() - pre_revisit_z_.front()));
        }
        LOG(INFO) << "Integrity arc " << test.arc_m << " chord " << test.chord_error_m
                  << " gravity " << test.gravity_error_m << " missing " << test.missing_s
                  << " duration " << test.elapsed_s << " verified_dz " << test.verified_vertical_change_m
                  << " tilt_delta " << test.tilt_change;
        if (const char* reason = test.Reject()) {
            lio_->QuarantineExport();
            LOG(ERROR) << "Map export blocked by quarantine " << reason << ". Restoring graph poses";
            return false;
        }
    }
    // auto global_map_no_loop = lio_->GetGlobalMap(true);
    const auto frames = lio_->ExportKeyframes();
    if (lio_->GravityPose().stamp > 0.) {
        deploy::LevelAudit audit;
        deploy::LevelTravel travel;
        audit.samples.reserve(frames.size());
        travel.audit.samples.reserve(frames.size());
        Vec3d previous = Vec3d::Zero();
        const char* reason = nullptr;
        for (const auto& f : frames) {
            const double time = f->GetState().timestamp_;
            const auto pose = options_.with_loop_closing_ ? f->GetOptPose() : f->GetLIOPose();
            const Vec3d pos = pose.translation();
            double height;
            Vec3d body_up;
            unsigned segment;
            if (!lio_->LevelHeight(time, height, body_up, segment) || !pos.allFinite()) {
                reason = "missing-level";
                break;
            }
            const Vec3d up = pose.so3() * body_up;
            if (audit.samples.empty()) previous = pos;
            const Vec3d delta = pos - previous;
            if (!travel.Add(time, height, segment, delta.norm(), delta.dot(up), up.squaredNorm())) {
                reason = "invalid-level-frame";
                break;
            }
            audit.arc += delta.norm();
            previous = pos;
            audit.samples.push_back({time, pos.z() - height});
        }
        // Retain the original severe-outage gate, even across an anchor
        // transfer. Frame transport adds a veto, never rescues a rejection.
        const char* projection = travel.audit.Reject();
        if (!reason) reason = audit.Reject();
        if (!reason) reason = projection;
        LOG(INFO) << "Paired heights samples " << audit.samples.size() << " arc " << audit.arc
                  << " p95 " << audit.p95 << " drift " << audit.drift << " native_peak " << audit.peak
                  << " gravity_peak " << travel.audit.peak << " gravity_drift " << travel.audit.drift
                  << " gravity_p95 " << travel.audit.p95 << " transfers " << travel.transfers
                  << " enforced " << audit_levels << " status " << (reason ? reason : "consistent");
        if (reason && audit_levels) {
            lio_->QuarantineExport();
            LOG(ERROR) << "Map export blocked by quarantine " << reason << ". Restoring graph poses";
            return false;
        }
    }
#if defined(__GLIBC__)
    if (!options_.final_save_) ::malloc_trim(0);
#endif
    auto global_map = lio_->GetGlobalMap(!options_.with_loop_closing_, true, 0.1, &frames);
    if (!global_map || global_map->empty()) return false;
    // auto global_map_raw = lio_->GetGlobalMap(!options_.with_loop_closing_, false, 0.1);

    TiledMap::Options tm_options;
    tm_options.map_path_ = save_path;

    {
        TiledMap tm(tm_options);
        SE3 start_pose = lio_->GetAllKeyframes().front()->GetOptPose();
        if (!tm.ConvertFromFullPCD(global_map, start_pose, save_path, /*export_only=*/true)) return false;
    }  // Drop tile copies before PCL allocates the compression buffers.
#if defined(__GLIBC__)
    if (std::getenv("LF_EXPERIMENT_STRUCTURE")) ::malloc_trim(0);
#endif

    if (!structure::SaveCompactPCD(save_path + "/global.pcd", *global_map)) return false;
    global_map.reset();
    if (!loc::GlobalLocalization::SaveIndex(save_path, frames, options_.with_loop_closing_)) {
        LOG(ERROR) << "Map export cancelled: global initialization index is incomplete";
        return false;
    }
    // pcl::io::savePCDFileBinaryCompressed(save_path + "/global_no_loop.pcd", *global_map_no_loop);
    // pcl::io::savePCDFileBinaryCompressed(save_path + "/global_raw.pcd", *global_map_raw);

    if (options_.with_gridmap_) {
        /// 存为ROS兼容的模式
        auto map = g2p5_->GetNewestMap()->ToROS();
        std::ofstream pgm(save_path + "/map.pgm", std::ios::binary);
        const bool written = deploy::WritePGM(pgm, map.info.width, map.info.height, map.data);
        pgm.close();
        if (!written || !pgm) {
            LOG(ERROR) << "failed to write map.pgm";
            return false;
        }

        /// yaml
        std::ofstream yamlFile(save_path + "/map.yaml");
        if (!yamlFile.is_open()) {
            LOG(ERROR) << "failed to write map.yaml";
            return false;
        }

        try {
            YAML::Emitter emitter;
            emitter << YAML::BeginMap;
            emitter << YAML::Key << "image" << YAML::Value << "map.pgm";
            emitter << YAML::Key << "mode" << YAML::Value << "trinary";
            emitter << YAML::Key << "width" << YAML::Value << map.info.width;
            emitter << YAML::Key << "height" << YAML::Value << map.info.height;
            emitter << YAML::Key << "resolution" << YAML::Value << float(0.05);
            std::vector<double> orig{map.info.origin.position.x, map.info.origin.position.y, 0};
            emitter << YAML::Key << "origin" << YAML::Value << orig;
            emitter << YAML::Key << "negate" << YAML::Value << 0;
            emitter << YAML::Key << "occupied_thresh" << YAML::Value << 0.65;
            emitter << YAML::Key << "free_thresh" << YAML::Value << 0.25;

            emitter << YAML::EndMap;

            yamlFile << emitter.c_str();
            yamlFile.close();
            if (!yamlFile) return false;
        } catch (...) {
            yamlFile.close();
            return false;
        }
    }

    // A map can be saved before shutdown. Preserve this snapshot separately
    // from the lifetime counters printed when the node exits.
    std::ofstream inputs(save_path + "/sensor_counts.csv");
    inputs << "sensor,mode,callbacks,worker,sampled_publishers_max,query_errors,wait_samples,"
              "wait_p99_floor_ms_capped_2000,wait_max_ms\n";
    lidar_audit_.Write(inputs, "lidar", lidar_messages_, options_.online_mode_);
    imu_audit_.Write(inputs, "imu", imu_messages_, options_.online_mode_);
    inputs.close();
    std::ofstream heights(save_path + "/keyframe_heights.csv");
    heights << "id,stamp_s,lio_z_m,graph_z_m,final_z_m\n" << std::setprecision(16);
    for (size_t i = 0; i < graph.size(); ++i) {
        const auto& kf = graph[i];
        heights << kf->GetID() << ',' << kf->GetState().timestamp_ << ',' << kf->GetLIOPose().translation().z()
                << ',' << pre_revisit_z_[i] << ',' << kf->GetOptPose().translation().z() << '\n';
    }
    heights.close();
    if (!inputs || !heights) {
        LOG(ERROR) << "Incomplete map diagnostics in " << destination;
        return false;
    }
    tx.Commit();
    if (!export_only) {
        vertices.Accept();
        rollback.Accept();
    }
    console::Event("map saved: " + destination);
    return true;
} catch (const std::exception& e) {
    LOG(ERROR) << "Cannot publish map: " << e.what();
    return false;
}

void SlamSystem::ProcessIMU(const lightning::IMUPtr& imu) {
    if (running_ == false) {
        return;
    }
    ++imu_messages_;
    if (!options_.online_mode_) console::ReceivedImu();
    lio_->ProcessIMU(imu);
    if (options_.online_mode_) ProcessBufferedLidar(true);
}

void SlamSystem::ProcessLidar(const sensor_msgs::msg::PointCloud2::SharedPtr& cloud) {
    if (!running_) return;
    ++lidar_messages_;
    if (!options_.online_mode_) console::ReceivedLidar();
    lio_->ProcessPointCloud2(cloud);
    ProcessBufferedLidar();
}

void SlamSystem::ProcessLidar(const livox_ros_driver2::msg::CustomMsg::SharedPtr& cloud) {
    if (!running_) return;
    ++lidar_messages_;
    if (!options_.online_mode_) console::ReceivedLidar();
    lio_->ProcessPointCloud2(cloud);
    ProcessBufferedLidar();
}

void SlamSystem::ProcessBufferedLidar(bool quiet_sync) {
    const bool updated = lio_->Run(quiet_sync);
    HandleLidarResult(updated);
}

void SlamSystem::ProcessRecordedInput(const MeasureGroup& input) {
    if (!running_ || options_.online_mode_) throw std::logic_error("Recorded inputs require offline SLAM");
    ++lidar_messages_;
    imu_messages_ += input.imu_.size();
    console::ReceivedLidar();
    for (size_t i = 0; i < input.imu_.size(); ++i) console::ReceivedImu();
    HandleLidarResult(lio_->RunSynchronized(input));
}

bool SlamSystem::FinishRecording() {
    sensor_queue_.WaitUntilIdle();
    return !recorder_ || recorder_->Finish();
}

void SlamSystem::HandleLidarResult(bool updated) {
    auto kf = lio_->GetKeyframe();
    if (updated && rviz_) {
        const auto state = lio_->GetState();
        SE3 pose = state.GetPose();
        if (kf) pose = kf->GetOptPose() * kf->GetLIOPose().inverse() * pose;
        bool show_scan = true;
        if (adaptive_preview_) {
            const auto [messages, bytes] = sensor_queue_.Pending();
            const bool previous = preview_budget_.limited;
            show_scan = preview_budget_.AllowScan(messages, bytes);
            if (previous != preview_budget_.limited) {
                console::Event(preview_budget_.limited ? "Sensor backlog: reducing scan previews"
                                                       : "Sensor backlog cleared: restoring scan previews");
            }
        }
        rviz_->Publish(state.timestamp_, pose * SE3(state.offset_R_lidar_, state.offset_t_lidar_),
                       lio_->GetScanUndist(), show_scan);
    }
    if (kf != cur_kf_) {
        cur_kf_ = kf;
    } else {
        return;
    }

    if (cur_kf_ == nullptr) {
        return;
    }

    if (options_.with_loop_closing_) {
        lc_->AddKF(cur_kf_);
    }

    if (options_.with_gridmap_) {
        g2p5_->PushKeyframe(cur_kf_);
    }

    if (ui_) {
        ui_->UpdateKF(cur_kf_);
    }
}

void SlamSystem::Spin() {
    if (options_.online_mode_ && node_ != nullptr) {
        auto replay_match = ReplayMatchTimer(node_, cloud_sub_, imu_sub_);
        spin(node_);
    }
}

}  // namespace lightning
