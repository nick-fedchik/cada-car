#include "cada_fsm.h"

#include <string.h>

static int16_t clamp_i16(int16_t v, int16_t lo, int16_t hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static int8_t clamp_i8(int8_t v, int8_t lo, int8_t hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static int32_t abs_i32(int32_t v) {
    return (v < 0) ? -v : v;
}

static void force_zero_outputs(cada_fsm_t *fsm) {
    fsm->target_throttle_milli = 0;
    fsm->applied_throttle_milli = 0;
    fsm->target_steer_permille = 0;
    fsm->applied_steer_permille = 0;
    fsm->steer_active_ms = 0u;
    fsm->last_steer_sign = 0;
}

static void enter_fault_lockout(cada_fsm_t *fsm, uint16_t fault_bit) {
    fsm->fault_flags = (uint16_t)(fsm->fault_flags | fault_bit);
    fsm->state = CADA_STATE_FAULT_LOCKOUT;
    force_zero_outputs(fsm);
}

static void push_sensor_sample(cada_sensor_ring_t *ring, const cada_board_sensors_t *s) {
    cada_sensor_sample_t *dst = &ring->samples[ring->head];
    dst->timestamp_ms = s->now_ms;
    for (size_t i = 0; i < 3u; ++i) {
        dst->accel_mg[i] = s->accel_mg[i];
        dst->gyro_mdps[i] = s->gyro_mdps[i];
    }
    dst->isys_ma = s->isys_ma;
    dst->vsys_mv = s->vsys_mv;
    const uint32_t delta = s->wheel_pulses - ring->last_wheel_pulses;
    dst->wheel_delta = (delta > 0xFFFFu) ? 0xFFFFu : (uint16_t)delta;
    ring->last_wheel_pulses = s->wheel_pulses;

    ring->head = (uint16_t)((ring->head + 1u) % CADA_SENSOR_RING_CAPACITY);
    if (ring->count < CADA_SENSOR_RING_CAPACITY) {
        ring->count++;
    }
}

void cada_fsm_init(cada_fsm_t *fsm, uint32_t now_ms) {
    if (fsm == NULL) {
        return;
    }
    memset(fsm, 0, sizeof(*fsm));
    fsm->state = CADA_STATE_INIT;
    fsm->active_source = CADA_SRC_OPERATOR;
    fsm->last_step_ms = now_ms;
    fsm->obstacle_limit_mm = CADA_MIN_OBSTACLE_MM;
    fsm->surface_class = CADA_SURF_UNKNOWN;
}

void cada_fsm_trigger_overcurrent_isr(cada_fsm_t *fsm) {
    if (fsm == NULL) {
        return;
    }
    fsm->last_ina_alert_low = true;
    enter_fault_lockout(fsm, CADA_FAULT_OVERCURRENT);
}

bool cada_fsm_on_udp_packet(cada_fsm_t *fsm, const uint8_t *wire, size_t len, uint32_t now_ms) {
    if (fsm == NULL) {
        return false;
    }
    cada_cmd_frame_t cmd;
    if (!cada_cmd_decode(wire, len, &cmd)) {
        if (fsm->proto_err_count < 0xFFFFu) {
            fsm->proto_err_count++;
        }
        return false;
    }

    const cada_action_t action = (cada_action_t)cmd.action;
    const cada_intent_source_t src = (cada_intent_source_t)cmd.source;
    const size_t src_idx = (size_t)src;

    /* ESTOP from ANY source always wins immediately */
    if (action == CADA_ACT_ESTOP) {
        fsm->has_valid_rx = true;
        fsm->last_rx_ms = now_ms;
        fsm->last_client_ms = cmd.client_ms;
        fsm->has_src_seq[src_idx] = true;
        fsm->last_src_seq[src_idx] = cmd.seq;
        enter_fault_lockout(fsm, CADA_FAULT_ESTOP);
        return true;
    }

    const bool link_was_fresh = fsm->has_valid_rx &&
                                ((now_ms - fsm->last_rx_ms) <= CADA_DEADMAN_TIMEOUT_MS);

    /* Per-source duplicate / replay filter:
       Safe resync is permitted ONLY on non-energizing frames (HEARTBEAT / DISARM / STOP / CLEAR_FAULT)
       after link timeout or while DISARMED / FAULT_LOCKOUT. Replayed ARM / START never resyncs. */
    const bool safe_non_energizing = (action == CADA_ACT_HEARTBEAT) ||
                                     (action == CADA_ACT_DISARM) ||
                                     (action == CADA_ACT_STOP) ||
                                     (action == CADA_ACT_CLEAR_FAULT);
    const bool resync_allowed = (!fsm->has_src_seq[src_idx]) ||
                                (safe_non_energizing &&
                                 ((!link_was_fresh) ||
                                  fsm->state == CADA_STATE_DISARMED ||
                                  fsm->state == CADA_STATE_FAULT_LOCKOUT));
    if (!resync_allowed && (int32_t)(cmd.seq - fsm->last_src_seq[src_idx]) <= 0) {
        if (fsm->proto_err_count < 0xFFFFu) {
            fsm->proto_err_count++;
        }
        return false;
    }
    fsm->has_src_seq[src_idx] = true;
    fsm->last_src_seq[src_idx] = cmd.seq;

    /* Safety invariant:
       - ONLY human OPERATOR may ever clear FAULT_LOCKOUT (CADA_ACT_CLEAR_FAULT).
       - AUTOPILOT cannot ARM or initiate START from idle.
       - DOCKING may ARM and initiate low-creep START (clamped to [-300..+300] permille)
         ONLY when the operator has explicitly enabled CADA_CMD_FLAG_AUTO_DOCK. */
    const bool dock_authorized = (src == CADA_SRC_DOCKING) &&
                                 ((fsm->cmd_flags & CADA_CMD_FLAG_AUTO_DOCK) != 0u);
    if (src != CADA_SRC_OPERATOR) {
        if (action == CADA_ACT_CLEAR_FAULT ||
            (!dock_authorized &&
             (action == CADA_ACT_ARM ||
              (action == CADA_ACT_START &&
               fsm->state != CADA_STATE_RUNNING &&
               fsm->state != CADA_STATE_RAMP_UP)))) {
            /* Ignored frames must not feed the deadman: they would sustain operator throttle */
            return true;
        }
    }

    /* Safety source priority: operator holds priority over autopilot/docking for 1000 ms.
       During holdoff, autopilot heartbeats keep link alive at ZERO drive so handoff does not trip DEADMAN. */
    if (src == CADA_SRC_OPERATOR) {
        fsm->has_operator_rx = true;
        fsm->last_operator_rx_ms = now_ms;
        fsm->active_source = CADA_SRC_OPERATOR;
    } else {
        if (fsm->has_operator_rx &&
            (now_ms - fsm->last_operator_rx_ms) <= CADA_OPERATOR_HOLDOFF_MS) {
            fsm->has_valid_rx = true;
            fsm->last_rx_ms = now_ms;
            fsm->last_client_ms = cmd.client_ms;
            /* Never sustain stale operator throttle if operator stopped sending (> 300 ms) */
            if ((now_ms - fsm->last_operator_rx_ms) > CADA_DEADMAN_TIMEOUT_MS) {
                fsm->target_throttle_milli = 0;
                fsm->target_steer_permille = 0;
            }
            /* DISARM must never leave FAULT_LOCKOUT (operator CLEAR_FAULT only) or skip INIT checks */
            if (action == CADA_ACT_DISARM &&
                fsm->state != CADA_STATE_INIT &&
                fsm->state != CADA_STATE_FAULT_LOCKOUT) {
                fsm->state = CADA_STATE_DISARMED;
                force_zero_outputs(fsm);
            } else if (action == CADA_ACT_STOP &&
                       (fsm->state == CADA_STATE_RAMP_UP || fsm->state == CADA_STATE_RUNNING)) {
                fsm->target_throttle_milli = 0;
                fsm->target_steer_permille = 0;
                fsm->state = CADA_STATE_RAMP_DOWN;
            }
            return true;
        }
        fsm->active_source = src;
    }

    fsm->has_valid_rx = true;
    fsm->last_rx_ms = now_ms;
    fsm->last_client_ms = cmd.client_ms;
    fsm->cam_tilt_deg = clamp_i8(cmd.cam_tilt_deg, -45, 45);
    /* Preserve operator-owned authorization flags across non-operator frames */
    if (src == CADA_SRC_OPERATOR) {
        fsm->cmd_flags = cmd.flags;
    } else {
        const uint8_t op_mask = (uint8_t)(CADA_CMD_FLAG_GUARD | CADA_CMD_FLAG_AUTO_DOCK);
        fsm->cmd_flags = (uint8_t)((fsm->cmd_flags & op_mask) | (cmd.flags & (uint8_t)~op_mask));
    }

    const int16_t max_src_thr = (src == CADA_SRC_DOCKING) ? 300 : CADA_PWM_PERMILLE_MAX;
    const int16_t req_throttle = clamp_i16(
        cmd.throttle_permille,
        (int16_t)-max_src_thr,
        max_src_thr
    );
    const int16_t req_steer = clamp_i16(
        cmd.steer_permille,
        -CADA_PWM_PERMILLE_MAX,
        CADA_PWM_PERMILLE_MAX
    );

    switch (fsm->state) {
        case CADA_STATE_INIT:
            break;

        case CADA_STATE_DISARMED:
            /* Table 1: DISARMED -> ARMED requires explicit ARM, established fresh heartbeat stream,
               INA226 OK, and V_SYS >= 3.30 V */
            if (action == CADA_ACT_ARM && link_was_fresh) {
                if ((fsm->status_flags & CADA_STATUS_INA_OK) != 0u &&
                    fsm->ring.count > 0u) {
                    const uint16_t latest_idx =
                        (uint16_t)((fsm->ring.head + CADA_SENSOR_RING_CAPACITY - 1u) % CADA_SENSOR_RING_CAPACITY);
                    if (fsm->ring.samples[latest_idx].vsys_mv >= CADA_VSYS_ARM_MIN_MV) {
                        fsm->state = CADA_STATE_ARMED;
                        force_zero_outputs(fsm);
                    }
                }
            }
            break;

        case CADA_STATE_ARMED:
            if (action == CADA_ACT_DISARM) {
                fsm->state = CADA_STATE_DISARMED;
                force_zero_outputs(fsm);
            } else if (action == CADA_ACT_START) {
                fsm->target_throttle_milli = (int32_t)req_throttle * 1000;
                fsm->target_steer_permille = req_steer;
                fsm->state = CADA_STATE_RAMP_UP;
            }
            break;

        case CADA_STATE_RAMP_UP:
        case CADA_STATE_RUNNING:
            if (action == CADA_ACT_DISARM) {
                fsm->state = CADA_STATE_DISARMED;
                force_zero_outputs(fsm);
            } else if (action == CADA_ACT_STOP) {
                fsm->target_throttle_milli = 0;
                fsm->target_steer_permille = 0;
                fsm->state = CADA_STATE_RAMP_DOWN;
            } else if (action == CADA_ACT_START || action == CADA_ACT_HEARTBEAT) {
                fsm->target_throttle_milli = (int32_t)req_throttle * 1000;
                fsm->target_steer_permille = req_steer;
                if (fsm->applied_throttle_milli != fsm->target_throttle_milli) {
                    fsm->state = CADA_STATE_RAMP_UP;
                }
            }
            break;

        case CADA_STATE_RAMP_DOWN:
            if (action == CADA_ACT_DISARM) {
                fsm->state = CADA_STATE_DISARMED;
                force_zero_outputs(fsm);
            } else if (action == CADA_ACT_START) {
                fsm->target_throttle_milli = (int32_t)req_throttle * 1000;
                fsm->target_steer_permille = req_steer;
                fsm->state = CADA_STATE_RAMP_UP;
            }
            break;

        case CADA_STATE_FAULT_LOCKOUT:
            /* Table 1 & REQ-POC-03: Automatic restart forbidden!
               Exit ONLY to DISARMED on explicit CLEAR_FAULT once physical fault is gone. */
            if (action == CADA_ACT_CLEAR_FAULT) {
                bool can_clear = ((fsm->status_flags & CADA_STATUS_INA_OK) != 0u) &&
                                 !fsm->last_ina_alert_low;
                if (fsm->ring.count > 0u) {
                    const uint16_t latest_idx =
                        (uint16_t)((fsm->ring.head + CADA_SENSOR_RING_CAPACITY - 1u) % CADA_SENSOR_RING_CAPACITY);
                    const cada_sensor_sample_t *latest = &fsm->ring.samples[latest_idx];
                    if (latest->vsys_mv < CADA_VSYS_CUTOFF_MV ||
                        abs_i32(latest->isys_ma) >= CADA_OC_THRESHOLD_MA) {
                        can_clear = false;
                    }
                }
                if (can_clear) {
                    fsm->fault_flags = CADA_FAULT_NONE;
                    fsm->undervolt_accum_ms = 0u;
                    fsm->state = CADA_STATE_DISARMED;
                    force_zero_outputs(fsm);
                }
            }
            break;

        default:
            enter_fault_lockout(fsm, CADA_FAULT_ESTOP);
            break;
    }

    return true;
}

void cada_fsm_step(cada_fsm_t *fsm, const cada_board_sensors_t *sensors) {
    if (fsm == NULL || sensors == NULL) {
        return;
    }

    const uint32_t dt_ms = sensors->now_ms - fsm->last_step_ms;
    const uint32_t step_dt_ms = (dt_ms > 50u) ? 50u : dt_ms;
    fsm->last_step_ms = sensors->now_ms;
    fsm->last_ina_alert_low = sensors->ina_alert_low;

    push_sensor_sample(&fsm->ring, sensors);

    uint16_t st_flags = 0u;
    if (sensors->ina226_ok) {
        st_flags |= CADA_STATUS_INA_OK;
    }
    if (sensors->oled_ok) {
        st_flags |= CADA_STATUS_OLED_OK;
    }
    if (sensors->isys_ma < -30) {
        st_flags |= CADA_STATUS_CHARGING;
    }
    if (fsm->state == CADA_STATE_DISARMED &&
        (fsm->cmd_flags & CADA_CMD_FLAG_GUARD) != 0u &&
        sensors->rcwl_motion && sensors->pir_motion) {
        st_flags |= CADA_STATUS_GUARD_ALERT;
    }
    fsm->status_flags = st_flags;

    /* Barrier 1: I2C INA226 health */
    if (!sensors->ina226_ok) {
        enter_fault_lockout(fsm, CADA_FAULT_I2C_INA);
        return;
    }

    /* Barrier 2: Hardware INA_ALERT (immediate) or shunt current >= 0.80 A held > 200 ms */
    if (abs_i32(sensors->isys_ma) >= CADA_OC_THRESHOLD_MA) {
        fsm->overcurrent_accum_ms += (dt_ms > 1000u) ? 1000u : dt_ms;
    } else {
        fsm->overcurrent_accum_ms = 0u;
    }
    if (sensors->ina_alert_low || fsm->overcurrent_accum_ms > CADA_OC_INRUSH_MS) {
        fsm->overcurrent_accum_ms = 0u;
        enter_fault_lockout(fsm, CADA_FAULT_OVERCURRENT);
        return;
    }

    /* Barrier 3: Battery voltage 3S Ni-MH (V_SYS) */
    if (fsm->state == CADA_STATE_INIT) {
        if (sensors->vsys_mv < CADA_VSYS_CUTOFF_MV) {
            enter_fault_lockout(fsm, CADA_FAULT_UNDERVOLT);
            return;
        }
        if (sensors->vsys_mv >= CADA_VSYS_ARM_MIN_MV) {
            fsm->state = CADA_STATE_DISARMED;
            force_zero_outputs(fsm);
        } else {
            force_zero_outputs(fsm);
            return;
        }
    } else {
        if (sensors->vsys_mv < CADA_VSYS_CUTOFF_MV) {
            const uint32_t add_uv = (dt_ms > 10000u) ? 10000u : dt_ms;
            fsm->undervolt_accum_ms = (fsm->undervolt_accum_ms + add_uv > 10000u)
                                          ? 10000u
                                          : (fsm->undervolt_accum_ms + add_uv);
            if (fsm->undervolt_accum_ms > CADA_VSYS_DEBOUNCE_MS ||
                fsm->state == CADA_STATE_DISARMED ||
                fsm->state == CADA_STATE_ARMED) {
                enter_fault_lockout(fsm, CADA_FAULT_UNDERVOLT);
                return;
            }
        } else {
            fsm->undervolt_accum_ms = 0u;
        }
    }

    /* Barrier 4: Deadman link timeout (> 300 ms) */
    if (fsm->state == CADA_STATE_ARMED) {
        if (!fsm->has_valid_rx || (sensors->now_ms - fsm->last_rx_ms) > CADA_DEADMAN_TIMEOUT_MS) {
            fsm->state = CADA_STATE_DISARMED;
            force_zero_outputs(fsm);
            return;
        }
    } else if (fsm->state == CADA_STATE_RAMP_UP ||
               fsm->state == CADA_STATE_RUNNING ||
               fsm->state == CADA_STATE_RAMP_DOWN) {
        if (!fsm->has_valid_rx || (sensors->now_ms - fsm->last_rx_ms) > CADA_DEADMAN_TIMEOUT_MS) {
            enter_fault_lockout(fsm, CADA_FAULT_DEADMAN);
            return;
        }
    }

    if (fsm->state == CADA_STATE_DISARMED ||
        fsm->state == CADA_STATE_ARMED ||
        fsm->state == CADA_STATE_FAULT_LOCKOUT) {
        force_zero_outputs(fsm);
        return;
    }

    /* Barrier 5: VL53L0X Obstacle Distance Admission Gate */
    int32_t admitted_target_milli = fsm->target_throttle_milli;
    if (admitted_target_milli > 0 &&
        sensors->range_front_mm != CADA_RANGE_UNAVAILABLE &&
        sensors->range_front_mm < fsm->obstacle_limit_mm) {
        admitted_target_milli = 0;
        fsm->status_flags = (uint16_t)(fsm->status_flags | CADA_STATUS_BARRIER_FRONT);
    }
    if (admitted_target_milli < 0 &&
        sensors->range_rear_mm != CADA_RANGE_UNAVAILABLE &&
        sensors->range_rear_mm < fsm->obstacle_limit_mm) {
        admitted_target_milli = 0;
        fsm->status_flags = (uint16_t)(fsm->status_flags | CADA_STATUS_BARRIER_REAR);
    }

    /* Barrier 6: Slew-rate limiter (<= 250 %/s in RAMP_UP/RUNNING, 500 %/s = 200 ms in RAMP_DOWN) */
    if (fsm->state == CADA_STATE_RAMP_DOWN) {
        const int32_t max_step = (int32_t)((int64_t)CADA_RAMP_DOWN_SLEW_PER_S * (int64_t)step_dt_ms);
        if (abs_i32(fsm->applied_throttle_milli) <= max_step) {
            fsm->applied_throttle_milli = 0;
            fsm->applied_steer_permille = 0;
            fsm->state = CADA_STATE_ARMED;
            return;
        }
        if (fsm->applied_throttle_milli > 0) {
            fsm->applied_throttle_milli -= max_step;
        } else {
            fsm->applied_throttle_milli += max_step;
        }
    } else {
        const int32_t diff = admitted_target_milli - fsm->applied_throttle_milli;
        const int32_t max_step = (int32_t)((int64_t)CADA_RAMP_UP_SLEW_PER_S * (int64_t)step_dt_ms);
        if (abs_i32(diff) <= max_step) {
            fsm->applied_throttle_milli = admitted_target_milli;
            fsm->state = CADA_STATE_RUNNING;
        } else {
            fsm->applied_throttle_milli += (diff > 0) ? max_step : -max_step;
            fsm->state = CADA_STATE_RAMP_UP;
        }
    }

    /* Steering end-stop protection for F130 (Phase 2) */
    const int16_t req_steer = fsm->target_steer_permille;
    const int16_t sign = (req_steer > 50) ? 1 : ((req_steer < -50) ? -1 : 0);
    if (sign == 0) {
        fsm->steer_active_ms = 0u;
        fsm->last_steer_sign = 0;
        fsm->applied_steer_permille = 0;
    } else {
        if (sign != fsm->last_steer_sign) {
            fsm->last_steer_sign = sign;
            fsm->steer_active_ms = 0u;
        } else {
            fsm->steer_active_ms = (fsm->steer_active_ms + step_dt_ms > 10000u)
                                       ? 10000u
                                       : (fsm->steer_active_ms + step_dt_ms);
        }
        if (fsm->steer_active_ms > CADA_STEER_PULSE_MS &&
            abs_i32(req_steer) > CADA_STEER_HOLD_PERMILLE) {
            fsm->applied_steer_permille = (int16_t)(sign * CADA_STEER_HOLD_PERMILLE);
            fsm->status_flags = (uint16_t)(fsm->status_flags | CADA_STATUS_STEER_HOLD_LIM);
        } else {
            fsm->applied_steer_permille = req_steer;
        }
    }
}

void cada_fsm_fill_telemetry(
    cada_fsm_t *fsm,
    const cada_board_sensors_t *sensors,
    cada_telem_frame_t *out_tlm
) {
    if (fsm == NULL || sensors == NULL || out_tlm == NULL) {
        return;
    }
    memset(out_tlm, 0, sizeof(*out_tlm));
    out_tlm->seq = ++fsm->telem_seq;
    out_tlm->uptime_ms = sensors->now_ms;
    out_tlm->echo_client_ms = fsm->last_client_ms;
    out_tlm->fsm_state = (uint8_t)fsm->state;
    out_tlm->active_source = (uint8_t)fsm->active_source;
    out_tlm->fault_flags = fsm->fault_flags;
    out_tlm->applied_throttle_permille = (int16_t)(fsm->applied_throttle_milli / 1000);
    out_tlm->applied_steer_permille = fsm->applied_steer_permille;
    out_tlm->vsys_mv = sensors->vsys_mv;
    out_tlm->isys_ma = sensors->isys_ma;
    out_tlm->rssi_dbm = sensors->rssi_dbm;
    out_tlm->surface_class = (uint8_t)fsm->surface_class;
    out_tlm->proto_err_count = fsm->proto_err_count;
    out_tlm->range_front_mm = sensors->range_front_mm;
    out_tlm->range_rear_mm = sensors->range_rear_mm;
    out_tlm->wheel_pulses = sensors->wheel_pulses;
    out_tlm->temp_deci_c = sensors->temp_deci_c;
    out_tlm->status_flags = fsm->status_flags;
}
