#pragma once

#include <cmath>

namespace lightning {

// A pose may resume before a rejoined map is safe to export. Count only
// independent, subsequent scans against the frozen pre-gap index. Votes
// from the landing, its temporary patch and the new layer never count.
class RecoverySeal {
   public:
    void Start(double stamp, bool surveyed) {
        start_ = last_ = stamp;
        minimum_ = surveyed ? .30 : .15;
        // Local tracking can resume on an intermittent match. Let it
        // accumulate a new run of three checks even after coasting ends.
        window_ = surveyed ? 1.65 : 2.50;
        state_ = std::isfinite(stamp) ? Pending : Failed;
        votes_ = 0;
    }
    void Observe(double stamp, double fit) {
        if (state_ != Pending) return;
        if (!std::isfinite(stamp)) { state_ = Failed; return; }
        if (stamp <= last_) return;
        const double span = stamp - last_;
        if (!InWindow(stamp)) {
            state_ = Failed;
            return;
        }
        if (stamp - start_ < .60 || span < .075) return;
        last_ = stamp;
        if (span > .45) votes_ = 0;
        if (std::isfinite(fit) && fit >= minimum_ && fit <= 1.) {
            if (++votes_ >= 3) state_ = Trusted;
        } else {
            votes_ = 0;
        }
    }
    double Elapsed(double stamp) const { return stamp - start_; }
    bool InWindow(double stamp) const {
        return Waiting() && Elapsed(stamp) >= 0. && Elapsed(stamp) <= window_;
    }
    bool Ready() const { return state_ == Trusted; }
    bool Waiting() const { return state_ == Pending; }
    bool Expired() const { return state_ == Failed; }
    unsigned Count() const { return votes_; }

   private:
    enum { Idle, Pending, Trusted, Failed } state_ = Idle;
    double start_ = 0., last_ = 0., minimum_ = .30, window_ = 0.;
    unsigned votes_ = 0;
};

}  // namespace lightning
