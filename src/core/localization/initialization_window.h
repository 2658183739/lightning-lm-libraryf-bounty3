#pragma once

#include <cmath>
#include "common/eigen_types.h"

namespace lightning::loc {

// A chain of locally consistent votes can walk away from the first pose.
// Propagate both the first and most recent vote into the new LiDAR frame.
class InitializationWindow {
   public:
    static constexpr double kMaxAge = 4.0;  // sensor seconds
    int Count() const { return count_; }
    void Reset() { count_ = 0; strong_ = false; }
    SE3 Anchor(const SE3& local) const { return anchor_ * local; }
    bool EarlyThirdView() const { return count_ == 2 && strong_; }
    SE3 Predict(const SE3& local) const { return latest_ * local; }

    void Observe(double stamp, double now, const SE3& local, const SE3& pose, bool strong = false) {
        if (!std::isfinite(stamp) || !std::isfinite(now) || stamp > now || now - stamp > kMaxAge ||
            !local.matrix().allFinite() || !pose.matrix().allFinite() || (count_ && stamp <= last_)) {
            Reset();
            return;
        }
        if (count_ && (now - first_ > kMaxAge || !Agrees(anchor_ * local, pose) ||
                       !Agrees(Predict(local), pose))) Reset();
        latest_ = pose * local.inverse();
        if (!count_) {
            first_ = stamp;
            anchor_ = latest_;
        }
        strong_ = strong && (!count_ || strong_);
        last_ = stamp;
        ++count_;
    }

    // Also check the *final* full-resolution fit. NDT can converge on a
    // different structure even when the proposed starting poses agree.
    static bool ConsistentFit(const SE3& first, const SE3& last, const SE3& fit) {
        return first.matrix().allFinite() && last.matrix().allFinite() && fit.matrix().allFinite() &&
               Agrees(first, fit) && Agrees(last, fit);
    }

   private:
    static bool Agrees(const SE3& predicted, const SE3& pose) {
        const SE3 delta = predicted.inverse() * pose;
        return delta.translation().norm() < 1.0 && delta.so3().log().norm() < 10 * M_PI / 180;
    }
    SE3 anchor_, latest_;
    double first_ = -1, last_ = -1;
    int count_ = 0;
    bool strong_ = false;
};
}  // namespace lightning::loc
