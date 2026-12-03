#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

// The BLD-510B must stop before F/R changes. A speed in the other direction holds the duty at
// zero until the motor has had dwell_ms at zero (or disabled), then flips the direction.
// There's no speed feedback, so dwell_ms has to cover the slowest coast down.
class BldcDirection {
   public:
    struct Output {
        float duty;    // [0, 1]
        bool reverse;  // the direction the motor is set to, true for reverse
    };

    explicit BldcDirection(uint32_t dwell_ms) : dwell_ms_(dwell_ms) {}

    // speed in [-1, 1], clamped
    Output update(float speed, uint32_t now_ms) {
        speed                   = std::clamp(speed, -1.0f, 1.0f);
        const bool want_reverse = speed < 0.0f;
        if (want_reverse != reverse_) {
            stopped(now_ms);
            if (now_ms - stopped_since_ < dwell_ms_) {
                return {0.0f, reverse_};
            }
            reverse_ = want_reverse;
        }
        if (speed == 0.0f) {
            stopped(now_ms);
        } else {
            stopping_ = false;
        }
        return {std::abs(speed), reverse_};
    }

    // the motor was set to zero or disabled outside update(); starts the dwell unless it's running
    void stopped(uint32_t now_ms) {
        if (!stopping_) {
            stopping_      = true;
            stopped_since_ = now_ms;
        }
    }

   private:
    uint32_t dwell_ms_;
    uint32_t stopped_since_ = 0;
    bool stopping_          = true;  // at rest from boot
    bool reverse_           = false;
};
