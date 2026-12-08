#ifndef CADA_AUTOPILOT_CONTROLLER_H
#define CADA_AUTOPILOT_CONTROLLER_H

#include "cada_proto.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

struct AutopilotDecision {
    cada_intent_source_t source = CADA_SRC_OPERATOR;
    int16_t              throttle_permille = 0;
    int16_t              steer_permille = 0;
    bool                 preempted = false;
};

class AutopilotController {
public:
    void set_enabled(bool en) { enabled_ = en; }
    bool enabled() const { return enabled_; }

    /* Immediate safety handoff when operator touches gamepad/keyboard/UI override */
    void preempt() {
        if (enabled_) {
            enabled_ = false;
            last_preempted_ = true;
        }
    }

    bool consume_preempt_flag() {
        const bool v = last_preempted_;
        last_preempted_ = false;
        return v;
    }

    AutopilotDecision step(
        bool operator_override,
        int16_t operator_thr,
        int16_t operator_steer,
        bool telem_connected,
        bool marker_detected,
        int marker_cx,
        int frame_w,
        uint16_t range_front_mm,
        bool visual_hazard = false
    ) {
        AutopilotDecision out{};
        if (operator_override) {
            preempt();
        }
        out.preempted = consume_preempt_flag();

        if (!enabled_) {
            out.source = CADA_SRC_OPERATOR;
            out.throttle_permille = operator_thr;
            out.steer_permille = operator_steer;
            return out;
        }

        out.source = CADA_SRC_AUTOPILOT;
        if (!telem_connected || !marker_detected || frame_w <= 0 || visual_hazard) {
            out.throttle_permille = 0;
            out.steer_permille = 0;
            return out;
        }

        /* Stop safely before physical contact, zero-distance reading, or obstacle closer than 180 mm */
        if (range_front_mm == 0u ||
            (range_front_mm != CADA_RANGE_UNAVAILABLE && range_front_mm < 180u)) {
            out.throttle_permille = 0;
            out.steer_permille = 0;
            return out;
        }

        const float half_w = 0.5f * static_cast<float>(frame_w);
        const float norm_err = (static_cast<float>(marker_cx) - half_w) / half_w;
        const float clamped_err = std::clamp(norm_err, -1.0f, 1.0f);

        out.steer_permille = static_cast<int16_t>(std::lround(clamped_err * 650.0f));
        /* Gentle docking approach speed (22%), tapered when turning sharply */
        const float align_factor = 1.0f - 0.5f * std::fabs(clamped_err);
        out.throttle_permille = static_cast<int16_t>(std::lround(220.0f * align_factor));
        return out;
    }

private:
    bool enabled_ = false;
    bool last_preempted_ = false;
};

#endif /* CADA_AUTOPILOT_CONTROLLER_H */
