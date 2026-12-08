#include "cada_guard.h"

#include <string.h>

void cada_guard_init(cada_guard_t *g, uint32_t now_ms) {
    if (g == NULL) {
        return;
    }
    memset(g, 0, sizeof(*g));
    g->last_servo_move_ms = now_ms;
}

void cada_guard_step(cada_guard_t *g,
                     uint32_t now_ms,
                     bool guard_cmd_enabled,
                     cada_state_t fsm_state,
                     uint16_t wheel_delta,
                     int8_t cam_tilt_deg,
                     bool rcwl_high,
                     bool pir_high) {
    if (g == NULL) {
        return;
    }

    if (!g->tilt_initialized) {
        g->tilt_initialized = true;
        g->last_cam_tilt_deg = cam_tilt_deg;
    } else if (cam_tilt_deg != g->last_cam_tilt_deg) {
        g->last_cam_tilt_deg = cam_tilt_deg;
        g->last_servo_move_ms = now_ms;
        g->has_rcwl_edge = false;
        g->has_pir_edge = false;
    }

    const bool stationary_disarmed = (fsm_state == CADA_STATE_DISARMED) && (wheel_delta == 0u);
    g->enabled = guard_cmd_enabled && stationary_disarmed;

    if (!g->enabled) {
        g->has_rcwl_edge = false;
        g->has_pir_edge = false;
        g->alert_active = false;
        /* Outside guard mode, normal operator mode keeps camera powered */
        g->cam_awake = (fsm_state != CADA_STATE_FAULT_LOCKOUT);
        return;
    }

    const bool servo_blanked = (now_ms - g->last_servo_move_ms) < CADA_GUARD_SERVO_BLANK_MS;
    if (servo_blanked) {
        /* Reject self-induced microwave Doppler & thermal transients during SG-90 gimbal motion */
        g->has_rcwl_edge = false;
        g->has_pir_edge = false;
    } else {
        if (rcwl_high) {
            g->has_rcwl_edge = true;
            g->last_rcwl_high_ms = now_ms;
        } else if (g->has_rcwl_edge &&
                   (now_ms - g->last_rcwl_high_ms) > CADA_GUARD_COINCIDENCE_MS) {
            g->has_rcwl_edge = false;
        }

        if (pir_high) {
            g->has_pir_edge = true;
            g->last_pir_high_ms = now_ms;
        } else if (g->has_pir_edge &&
                   (now_ms - g->last_pir_high_ms) > CADA_GUARD_COINCIDENCE_MS) {
            g->has_pir_edge = false;
        }
    }

    if (!servo_blanked && g->has_rcwl_edge && g->has_pir_edge) {
        const uint32_t diff = (g->last_rcwl_high_ms >= g->last_pir_high_ms)
                                  ? (g->last_rcwl_high_ms - g->last_pir_high_ms)
                                  : (g->last_pir_high_ms - g->last_rcwl_high_ms);
        if (diff <= CADA_GUARD_COINCIDENCE_MS) {
            if (!g->alert_active) {
                g->trigger_count++;
            }
            g->alert_active = true;
            g->cam_awake = true;
            g->cam_wake_until_ms = now_ms + CADA_GUARD_WAKE_HOLD_MS;
        }
    }

    if (g->alert_active && (int32_t)(now_ms - g->cam_wake_until_ms) >= 0) {
        g->alert_active = false;
        g->cam_awake = false;
        g->has_rcwl_edge = false;
        g->has_pir_edge = false;
    } else if (!g->alert_active) {
        g->cam_awake = false;
    }
}
