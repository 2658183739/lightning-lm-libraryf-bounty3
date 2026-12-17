#pragma once

#include <memory>
#include <string>
#include <vector>

#include "common/keyframe.h"

namespace lightning::loc {

// Place recognition proposes an initial pose; ordinary full-3D NDT tracking
// remains responsible for accepting the current scan after initialization.
class GlobalLocalization {
 public:
    struct Result {
        bool valid = false;
        bool clear_lead = false;
        SE3 pose;
        double confidence = 0;
    };

    GlobalLocalization();
    ~GlobalLocalization();
    static bool SaveIndex(const std::string& directory,
                          const std::vector<Keyframe::Ptr>& keyframes, bool optimized);
    bool Init(const std::string& config, const std::string& directory);
    // Single worker only. The caller owns scheduling and temporal confirmation.
    void FinishSearch();
    struct View { SE3 pose; double similarity = 0., rival = 0.; };
    View Nearby(const CloudPtr& scan, const SE3& estimate) const;
    Result Search(const CloudPtr& scan, bool exhaustive = true);

 private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace lightning::loc
