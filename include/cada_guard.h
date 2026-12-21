#ifndef CADA_GUARD_H
#define CADA_GUARD_H

#include "cada_proto.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    CADA_GUARD_COINCIDENCE_MS   = 2500u, /* Max skew between RCWL-0516 and SR-505 triggers */
    CADA_GUARD_SERVO_BLANK_MS   = 1200u, /* Suppress Doppler false positives after SG-90 move */
    CADA_GUARD_WAKE_HOLD_MS     = 10000u /* Keep ESP32-CAM awake after confirmed warm motion */
};

typedef struct {
    bool     enabled;
    bool     cam_awake;
    bool     alert_active;
    bool     has_rcwl_edge;
    bool     has_pir_edge;
    int8_t   last_cam_tilt_deg;
    bool     tilt_initialized;
    uint32_t last_servo_move_ms;
    uint32_t last_rcwl_high_ms;
    uint32_t last_pir_high_ms;
    uint32_t cam_wake_until_ms;
    uint32_t trigger_count;
} cada_guard_t;

void cada_guard_init(cada_guard_t *g, uint32_t now_ms);

/* Step pet-safe silent guard coincidence filter (Stakeholder Idea; pure C11).
   Active ONLY when enabled, fsm_state == CADA_STATE_DISARMED, and wheel_delta == 0.
   Requires BOTH microwave Doppler (RCWL-0516) AND passive IR (SR-505) within
   CADA_GUARD_COINCIDENCE_MS outside the SG-90 servo blanking window. */
void cada_guard_step(cada_guard_t *g,
                     uint32_t now_ms,
                     bool guard_cmd_enabled,
                     cada_state_t fsm_state,
                     uint16_t wheel_delta,
                     int8_t cam_tilt_deg,
                     bool rcwl_high,
                     bool pir_high);

#ifdef __cplusplus
}
#endif

#endif /* CADA_GUARD_H */
