#pragma once
#include <cstddef>

namespace lightning {
// Worker-local hysteresis. Never skip a measurement, keyframe, pose or TF.
struct PreviewBudget {
    bool limited = false;
    unsigned quiet = 0;
    size_t previews = 0;
    size_t peak_messages = 0, peak_bytes = 0;

    bool AllowScan(size_t messages, size_t bytes) {
        if (messages > peak_messages) peak_messages = messages;
        if (bytes > peak_bytes) peak_bytes = bytes;
        if (messages >= 100 || bytes >= 16 * 1024 * 1024) limited = true;
        if (limited && messages <= 20 && bytes <= 4 * 1024 * 1024) {
            if (++quiet >= 5) limited = false;
        } else {
            quiet = 0;
        }
        if (!limited) {
            previews = 0;
            return true;
        }
        return ++previews % 5 == 0;
    }
};
}  // namespace lightning
