#include "cada_docking.h"

#include <string.h>

static int16_t clamp_s16(int16_t v, int16_t lo, int16_t hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static void fill_dock_cmd(cada_dock_ctrl_t *d,
                          uint32_t now_ms,
                          cada_action_t action,
                          int16_t throttle,
                          int16_t steer,
                          int8_t tilt_deg,
                          cada_cmd_frame_t *out) {
    memset(out, 0, sizeof(*out));
    d->seq++;
    out->magic = CADA_CMD_MAGIC;
    out->version = CADA_PROTO_VERSION;
    out->msg_type = CADA_MSG_CMD;
    out->seq = d->seq;
    out->client_ms = now_ms;
    out->action = (uint8_t)action;
    out->source = (uint8_t)CADA_SRC_DOCKING;
    out->throttle_permille = throttle;
    out->steer_permille = steer;
    out->cam_tilt_deg = tilt_deg;
    out->flags = 0u;
}

static void enter_phase(cada_dock_ctrl_t *d, cada_dock_phase_t next, uint32_t now_ms) {
    d->phase = next;
    d->phase_enter_ms = now_ms;
}

/* Emit motion command while respecting cada_fsm Table 1 arming sequence:
   if the chassis FSM is currently DISARMED (e.g. before approach or right after CHARGING),
   prime one fresh HEARTBEAT followed by ARM before issuing START. */
static void fill_motion_or_arm_cmd(cada_dock_ctrl_t *d,
                                   const cada_dock_inputs_t *in,
                                   int16_t throttle,
                                   int16_t steer,
                                   int8_t tilt_deg,
                                   cada_cmd_frame_t *out) {
    if (in->fsm_state == CADA_STATE_DISARMED) {
        if (!d->arm_hb_primed) {
            d->arm_hb_primed = true;
            fill_dock_cmd(d, in->now_ms, CADA_ACT_HEARTBEAT, 0, 0, tilt_deg, out);
        } else {
            fill_dock_cmd(d, in->now_ms, CADA_ACT_ARM, 0, 0, tilt_deg, out);
        }
        return;
    }
    d->arm_hb_primed = false;
    fill_dock_cmd(d, in->now_ms, CADA_ACT_START, throttle, steer, tilt_deg, out);
}

void cada_dock_init(cada_dock_ctrl_t *d, uint32_t now_ms) {
    if (d == NULL) {
        return;
    }
    memset(d, 0, sizeof(*d));
    d->phase = CADA_DOCK_IDLE;
    d->phase_enter_ms = now_ms;
}

bool cada_dock_step(cada_dock_ctrl_t *d,
                    const cada_dock_inputs_t *in,
                    cada_cmd_frame_t *out_cmd) {
    if (d == NULL || in == NULL || out_cmd == NULL) {
        return false;
    }

    if (!in->auto_dock_enabled) {
        if (d->phase != CADA_DOCK_IDLE) {
            enter_phase(d, CADA_DOCK_IDLE, in->now_ms);
            fill_dock_cmd(d, in->now_ms, CADA_ACT_STOP, 0, 0, 0, out_cmd);
            return true;
        }
        return false;
    }

    /* Immediate pet / visual hazard safety freeze in any moving phase */
    if (in->visual_hazard &&
        d->phase != CADA_DOCK_IDLE &&
        d->phase != CADA_DOCK_CHARGING &&
        d->phase != CADA_DOCK_COMPLETE) {
        fill_dock_cmd(d, in->now_ms, CADA_ACT_STOP, 0, 0, CADA_DOCK_GIMBAL_DOWN_DEG, out_cmd);
        return true;
    }

    switch (d->phase) {
        case CADA_DOCK_IDLE:
            if (in->vsys_mv > 0u && in->vsys_mv <= CADA_DOCK_TRIGGER_MV) {
                d->done_reason = CADA_DOCK_DONE_NONE;
                d->best_charge_ma = 0;
                d->microstep_count = 0u;
                d->backing_to_peak = false;
                enter_phase(d, CADA_DOCK_SEARCH_MARKER, in->now_ms);
                fill_dock_cmd(d, in->now_ms, CADA_ACT_HEARTBEAT, 0, 0,
                              CADA_DOCK_GIMBAL_DOWN_DEG, out_cmd);
                return true;
            }
            return false;

        case CADA_DOCK_SEARCH_MARKER:
            if (in->isys_ma <= CADA_DOCK_MIN_CHG_MA) {
                d->best_charge_ma = in->isys_ma;
                enter_phase(d, CADA_DOCK_ALIGN_SETTLE, in->now_ms);
                fill_dock_cmd(d, in->now_ms, CADA_ACT_STOP, 0, 0,
                              CADA_DOCK_GIMBAL_DOWN_DEG, out_cmd);
                return true;
            }
            if (in->marker_visible) {
                enter_phase(d, CADA_DOCK_APPROACH, in->now_ms);
            } else if ((in->now_ms - d->phase_enter_ms) > 15000u) {
                enter_phase(d, CADA_DOCK_ABORTED, in->now_ms);
                fill_dock_cmd(d, in->now_ms, CADA_ACT_STOP, 0, 0, 0, out_cmd);
                return true;
            }
            fill_dock_cmd(d, in->now_ms, CADA_ACT_HEARTBEAT, 0, 0,
                          CADA_DOCK_GIMBAL_DOWN_DEG, out_cmd);
            return true;

        case CADA_DOCK_APPROACH: {
            if ((in->now_ms - d->phase_enter_ms) > 20000u) {
                d->done_reason = CADA_DOCK_DONE_TIMEOUT;
                enter_phase(d, CADA_DOCK_ABORTED, in->now_ms);
                fill_dock_cmd(d, in->now_ms, CADA_ACT_STOP, 0, 0, 0, out_cmd);
                return true;
            }
            if (in->isys_ma <= CADA_DOCK_MIN_CHG_MA ||
                (in->range_front_mm != CADA_RANGE_UNAVAILABLE && in->range_front_mm <= 90u)) {
                if (in->isys_ma < d->best_charge_ma) {
                    d->best_charge_ma = in->isys_ma;
                }
                d->microstep_count = 0u;
                d->backing_to_peak = false;
                enter_phase(d, CADA_DOCK_ALIGN_SETTLE, in->now_ms);
                fill_dock_cmd(d, in->now_ms, CADA_ACT_STOP, 0, 0,
                              CADA_DOCK_GIMBAL_DOWN_DEG, out_cmd);
                return true;
            }
            if (!in->marker_visible) {
                enter_phase(d, CADA_DOCK_SEARCH_MARKER, in->now_ms);
                fill_dock_cmd(d, in->now_ms, CADA_ACT_STOP, 0, 0,
                              CADA_DOCK_GIMBAL_DOWN_DEG, out_cmd);
                return true;
            }
            const int16_t steer = clamp_s16((int16_t)((in->marker_err_permille * 6) / 10), -600, 600);
            const int16_t thr = (in->range_front_mm < 250u) ? 200 : 280;
            fill_motion_or_arm_cmd(d, in, thr, steer, CADA_DOCK_GIMBAL_DOWN_DEG, out_cmd);
            return true;
        }

        case CADA_DOCK_ALIGN_FORWARD:
            if (in->fsm_state == CADA_STATE_DISARMED) {
                /* Hold phase entry timestamp while re-arming */
                d->phase_enter_ms = in->now_ms;
                fill_motion_or_arm_cmd(d, in, 190, 0, CADA_DOCK_GIMBAL_DOWN_DEG, out_cmd);
                return true;
            }
            if ((in->now_ms - d->phase_enter_ms) >= CADA_DOCK_MICROSTEP_MS) {
                enter_phase(d, CADA_DOCK_ALIGN_SETTLE, in->now_ms);
                fill_dock_cmd(d, in->now_ms, CADA_ACT_STOP, 0, 0,
                              CADA_DOCK_GIMBAL_DOWN_DEG, out_cmd);
                return true;
            }
            fill_motion_or_arm_cmd(d, in, 190, 0, CADA_DOCK_GIMBAL_DOWN_DEG, out_cmd);
            return true;

        case CADA_DOCK_ALIGN_BACKOFF:
            if (in->fsm_state == CADA_STATE_DISARMED) {
                d->phase_enter_ms = in->now_ms;
                fill_motion_or_arm_cmd(d, in, -190, 0, CADA_DOCK_GIMBAL_DOWN_DEG, out_cmd);
                return true;
            }
            if ((in->now_ms - d->phase_enter_ms) >= CADA_DOCK_MICROSTEP_MS) {
                d->backing_to_peak = true;
                enter_phase(d, CADA_DOCK_ALIGN_SETTLE, in->now_ms);
                fill_dock_cmd(d, in->now_ms, CADA_ACT_STOP, 0, 0,
                              CADA_DOCK_GIMBAL_DOWN_DEG, out_cmd);
                return true;
            }
            fill_motion_or_arm_cmd(d, in, -190, 0, CADA_DOCK_GIMBAL_DOWN_DEG, out_cmd);
            return true;

        case CADA_DOCK_ALIGN_SETTLE:
            if ((in->now_ms - d->phase_enter_ms) < CADA_DOCK_SETTLE_MS) {
                fill_dock_cmd(d, in->now_ms, CADA_ACT_STOP, 0, 0,
                              CADA_DOCK_GIMBAL_DOWN_DEG, out_cmd);
                return true;
            }
            /* Measured with H-bridge at 0: more negative isys_ma means stronger Qi coupling */
            if (in->isys_ma < d->best_charge_ma) {
                d->best_charge_ma = in->isys_ma;
            }

            if (d->backing_to_peak) {
                if (d->best_charge_ma <= CADA_DOCK_MIN_CHG_MA) {
                    d->charge_start_ms = in->now_ms;
                    d->last_dv_check_ms = in->now_ms;
                    d->coil_loss_active = false;
                    d->arm_hb_primed = false;
                    d->peak_vsys_mv = in->vsys_mv;
                    enter_phase(d, CADA_DOCK_CHARGING, in->now_ms);
                    /* Put H-bridges into DISARMED sleep during inductive charge */
                    fill_dock_cmd(d, in->now_ms, CADA_ACT_DISARM, 0, 0, 0, out_cmd);
                    return true;
                }
                enter_phase(d, CADA_DOCK_ABORTED, in->now_ms);
                fill_dock_cmd(d, in->now_ms, CADA_ACT_STOP, 0, 0, 0, out_cmd);
                return true;
            }

            /* Check if we passed the mutual inductance peak (|I_chg| dropped by >= 25 mA) */
            if (d->best_charge_ma <= CADA_DOCK_MIN_CHG_MA &&
                (in->isys_ma - d->best_charge_ma) >= CADA_DOCK_COIL_DROP_MA) {
                enter_phase(d, CADA_DOCK_ALIGN_BACKOFF, in->now_ms);
                fill_motion_or_arm_cmd(d, in, -190, 0, CADA_DOCK_GIMBAL_DOWN_DEG, out_cmd);
                return true;
            }

            if (d->microstep_count >= 10u) {
                if (d->best_charge_ma <= CADA_DOCK_MIN_CHG_MA) {
                    d->charge_start_ms = in->now_ms;
                    d->last_dv_check_ms = in->now_ms;
                    d->coil_loss_active = false;
                    d->arm_hb_primed = false;
                    d->peak_vsys_mv = in->vsys_mv;
                    enter_phase(d, CADA_DOCK_CHARGING, in->now_ms);
                    fill_dock_cmd(d, in->now_ms, CADA_ACT_DISARM, 0, 0, 0, out_cmd);
                    return true;
                }
                enter_phase(d, CADA_DOCK_ABORTED, in->now_ms);
                fill_dock_cmd(d, in->now_ms, CADA_ACT_STOP, 0, 0, 0, out_cmd);
                return true;
            }

            d->microstep_count++;
            enter_phase(d, CADA_DOCK_ALIGN_FORWARD, in->now_ms);
            fill_motion_or_arm_cmd(d, in, 190, 0, CADA_DOCK_GIMBAL_DOWN_DEG, out_cmd);
            return true;

        case CADA_DOCK_CHARGING: {
            if (in->vsys_mv > d->peak_vsys_mv) {
                d->peak_vsys_mv = in->vsys_mv;
            }
            /* Detect accidental displacement / transmitter power loss (current near 0 or discharging) */
            if (in->isys_ma > -15 && in->vsys_mv < CADA_DOCK_SATURATION_MV) {
                if (!d->coil_loss_active) {
                    d->coil_loss_active = true;
                    d->coil_lost_since_ms = in->now_ms;
                } else if ((in->now_ms - d->coil_lost_since_ms) >= 3000u) {
                    d->done_reason = CADA_DOCK_DONE_COIL_LOST;
                    enter_phase(d, CADA_DOCK_ABORTED, in->now_ms);
                    fill_dock_cmd(d, in->now_ms, CADA_ACT_DISARM, 0, 0, 0, out_cmd);
                    return true;
                }
            } else {
                d->coil_loss_active = false;
            }

            bool stop_chg = false;
            if (in->temp_deci_c >= CADA_DOCK_MAX_TEMP_DECI_C) {
                d->done_reason = CADA_DOCK_DONE_THERMAL;
                stop_chg = true;
            } else if (in->vsys_mv >= CADA_DOCK_HARD_CAP_MV ||
                       (in->vsys_mv >= CADA_DOCK_SATURATION_MV && in->isys_ma > -90)) {
                d->done_reason = CADA_DOCK_DONE_FULL_VOLT;
                stop_chg = true;
            } else if (d->peak_vsys_mv >= 4250u &&
                       d->peak_vsys_mv > in->vsys_mv &&
                       (uint16_t)(d->peak_vsys_mv - in->vsys_mv) >= 15u) {
                /* Classic Ni-MH -dV/dt saturation drop (>= 15 mV drop after 4.25 V) */
                d->done_reason = CADA_DOCK_DONE_NEG_DV;
                stop_chg = true;
            } else if ((in->now_ms - d->charge_start_ms) >= CADA_DOCK_MAX_CHARGE_MS) {
                d->done_reason = CADA_DOCK_DONE_TIMEOUT;
                stop_chg = true;
            }

            if (stop_chg) {
                d->undock_start_pulses = in->wheel_pulses;
                d->arm_hb_primed = true; /* Next step is HEARTBEAT then ARM */
                enter_phase(d, CADA_DOCK_UNDOCKING, in->now_ms);
                fill_dock_cmd(d, in->now_ms, CADA_ACT_HEARTBEAT, 0, 0, 0, out_cmd);
                return true;
            }
            fill_dock_cmd(d, in->now_ms, CADA_ACT_DISARM, 0, 0, 0, out_cmd);
            return true;
        }

        case CADA_DOCK_UNDOCKING: {
            if (in->fsm_state == CADA_STATE_DISARMED) {
                /* Keep timeout anchor fresh while re-arming from CHARGING sleep */
                d->phase_enter_ms = in->now_ms;
                fill_motion_or_arm_cmd(d, in, -240, 0, 0, out_cmd);
                return true;
            }
            /* Back off 8-10 cm off the coil until wheel pulse target & charging current == 0 */
            const uint32_t moved = in->wheel_pulses - d->undock_start_pulses;
            if ((moved >= CADA_DOCK_UNDOCK_PULSES && in->isys_ma >= -5) ||
                (in->now_ms - d->phase_enter_ms) >= 2500u ||
                (in->range_rear_mm != CADA_RANGE_UNAVAILABLE && in->range_rear_mm <= 180u)) {
                enter_phase(d, CADA_DOCK_COMPLETE, in->now_ms);
                fill_dock_cmd(d, in->now_ms, CADA_ACT_DISARM, 0, 0, 0, out_cmd);
                return true;
            }
            fill_motion_or_arm_cmd(d, in, -240, 0, 0, out_cmd);
            return true;
        }

        case CADA_DOCK_COMPLETE:
        case CADA_DOCK_ABORTED:
        default:
            return false;
    }
}
