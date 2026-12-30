//
// Created by xiang on 25-3-12.
//

#ifndef LIGHTNING_KEYFRAME_H
#define LIGHTNING_KEYFRAME_H

#include "common/eigen_types.h"
#include "common/nav_state.h"
#include "common/point_def.h"
#include "common/std_types.h"

namespace lightning {

/// 关键帧描述
/// NOTE: 在添加后端后，需要加锁
class Keyframe {
   public:
    using Ptr = std::shared_ptr<Keyframe>;

    Keyframe() {}
    Keyframe(unsigned long id, CloudPtr cloud, NavState state)
        : id_(id), cloud_(cloud), state_(state), pose_lio_(state.GetPose()) {
        timestamp_ = state_.timestamp_;
        pose_opt_ = pose_lio_;
    }

    // Cumulative missing IMU time when this graph frame was captured.
    // Set once before the frame is published. Not part of the map format.
    double imu_coast_seconds_ = 0.;
    int view_origin_ = -1;  // First keyframe after a verified historical pose reset.
    double lidar_gap_seconds_ = 0.;

    unsigned long GetID() const { return id_; }
    // Compressed frames can report their size without unpacking their points.
    size_t CloudSize() const;
    CloudPtr GetCloud() const;
    // New mapping snapshots only. Published frames remain immutable.
    enum class Storage { Native, Deskewed, Centroid };
    Keyframe(unsigned long id, const CloudPtr& cloud, NavState state, Storage storage, bool parallel_walls = false);
    bool ParallelWallsAtStart() const { return parallel_walls_; }
    Ptr ExportView(unsigned long id);

    SE3 GetLIOPose() {
        UL lock(data_mutex_);
        return pose_lio_;
    }

    void SetLIOPose(const SE3& pose) {
        UL lock(data_mutex_);
        pose_lio_ = pose;

        // also set opt
        pose_opt_ = pose_lio_;
    }

    SE3 GetOptPose() {
        UL lock(data_mutex_);
        return pose_opt_;
    }

    void SetOptPose(const SE3& pose) {
        UL lock(data_mutex_);
        pose_opt_ = pose;
    }

    void SetState(NavState s) {
        UL lock(data_mutex_);
        state_ = s;
    }

    NavState GetState() {
        UL lock(data_mutex_);
        return state_;
    }

   protected:
    unsigned long id_ = 0;

    double timestamp_ = 0;
    bool parallel_walls_ = false;
    struct Archive;
    std::shared_ptr<const Archive> archive_;
    CloudPtr cloud_ = nullptr;  /// 降采样之后的点云

    std::mutex data_mutex_;
    SE3 pose_lio_;  // 前端的pose
    SE3 pose_opt_;  // 后端优化后的pose

    NavState state_;  // 卡尔曼滤波器状态
};

}  // namespace lightning

#endif  // LIGHTNING_KEYFRAME_H
