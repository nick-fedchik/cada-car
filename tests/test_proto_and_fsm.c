#include "cada_fsm.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
            exit(1);                                                           \
        }                                                                      \
    } while (0)

static cada_board_sensors_t healthy_sensors(uint32_t now_ms) {
    cada_board_sensors_t s;
    memset(&s, 0, sizeof(s));
    s.now_ms = now_ms;
    s.ina226_ok = true;
    s.oled_ok = true;
    s.ina_alert_low = false;
    s.vsys_mv = 3800u;
    s.isys_ma = 110;
    s.rssi_dbm = -50;
    s.range_front_mm = 1000u;
    s.range_rear_mm = 1000u;
    s.temp_deci_c = 245;
    return s;
}

static void send_cmd(
    cada_fsm_t *fsm,
    uint32_t *seq,
    uint32_t now_ms,
    cada_action_t act,
    cada_intent_source_t src,
    int16_t thr,
    int16_t steer
) {
    cada_cmd_frame_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.seq = ++(*seq);
    cmd.client_ms = now_ms;
    cmd.action = (uint8_t)act;
    cmd.source = (uint8_t)src;
    cmd.throttle_permille = thr;
    cmd.steer_permille = steer;
    uint8_t wire[CADA_CMD_FRAME_SIZE];
    cada_cmd_encode(&cmd, wire);
    const bool ok = cada_fsm_on_udp_packet(fsm, wire, sizeof(wire), now_ms);
    CHECK(ok);
}

static void test_crc_and_wire_codec(void) {
    /* Standard CRC-16/CCITT-FALSE check value for "123456789" is 0x29B1 */
    const uint8_t ref[] = "123456789";
    CHECK(cada_crc16_ccitt(ref, 9u) == 0x29B1u);

    cada_cmd_frame_t in_cmd;
    memset(&in_cmd, 0, sizeof(in_cmd));
    in_cmd.seq = 0x12345678u;
    in_cmd.client_ms = 987654u;
    in_cmd.action = CADA_ACT_START;
    in_cmd.source = CADA_SRC_AUTOPILOT;
    in_cmd.throttle_permille = -725;
    in_cmd.steer_permille = 840;
    in_cmd.cam_tilt_deg = -25;
    in_cmd.flags = (uint8_t)(CADA_CMD_FLAG_HEADLIGHT | CADA_CMD_FLAG_GUARD);

    uint8_t wire[CADA_CMD_FRAME_SIZE];
    cada_cmd_encode(&in_cmd, wire);

    cada_cmd_frame_t out_cmd;
    CHECK(cada_cmd_decode(wire, sizeof(wire), &out_cmd));
    CHECK(out_cmd.seq == in_cmd.seq);
    CHECK(out_cmd.client_ms == in_cmd.client_ms);
    CHECK(out_cmd.action == in_cmd.action);
    CHECK(out_cmd.source == in_cmd.source);
    CHECK(out_cmd.throttle_permille == -725);
    CHECK(out_cmd.steer_permille == 840);
    CHECK(out_cmd.cam_tilt_deg == -25);
    CHECK(out_cmd.flags == in_cmd.flags);

    /* Corrupt single bit -> decode must reject */
    wire[14] ^= 0x04u;
    CHECK(!cada_cmd_decode(wire, sizeof(wire), &out_cmd));

    /* Truncated / oversized -> decode must reject */
    cada_cmd_encode(&in_cmd, wire);
    CHECK(!cada_cmd_decode(wire, sizeof(wire) - 1u, &out_cmd));

    cada_telem_frame_t in_tlm;
    memset(&in_tlm, 0, sizeof(in_tlm));
    in_tlm.seq = 55u;
    in_tlm.uptime_ms = 12345u;
    in_tlm.echo_client_ms = 12300u;
    in_tlm.fsm_state = CADA_STATE_RUNNING;
    in_tlm.active_source = CADA_SRC_OPERATOR;
    in_tlm.fault_flags = CADA_FAULT_NONE;
    in_tlm.applied_throttle_permille = 600;
    in_tlm.applied_steer_permille = -550;
    in_tlm.vsys_mv = 3650u;
    in_tlm.isys_ma = -195;
    in_tlm.rssi_dbm = -58;
    in_tlm.surface_class = CADA_SURF_CARPET;
    in_tlm.proto_err_count = 7u;
    in_tlm.range_front_mm = 310u;
    in_tlm.range_rear_mm = CADA_RANGE_UNAVAILABLE;
    in_tlm.wheel_pulses = 4096u;
    in_tlm.temp_deci_c = 254;
    in_tlm.status_flags = CADA_STATUS_CHARGING;

    uint8_t twire[CADA_TELEM_FRAME_SIZE];
    cada_telem_encode(&in_tlm, twire);

    cada_telem_frame_t out_tlm;
    CHECK(cada_telem_decode(twire, sizeof(twire), &out_tlm));
    CHECK(out_tlm.isys_ma == -195);
    CHECK(out_tlm.rssi_dbm == -58);
    CHECK(out_tlm.applied_steer_permille == -550);
    CHECK(out_tlm.range_rear_mm == CADA_RANGE_UNAVAILABLE);
    CHECK(out_tlm.wheel_pulses == 4096u);

    /* Invalid fsm_state (> 6) with recomputed valid CRC must be rejected just like Kotlin */
    twire[16] = 99u;
    const uint16_t bad_state_crc = cada_crc16_ccitt(twire, CADA_TELEM_FRAME_SIZE - 2u);
    cada_put_u16_le(&twire[46], bad_state_crc);
    CHECK(!cada_telem_decode(twire, sizeof(twire), &out_tlm));
}

static void test_tc_poc_01_nominal_cycle_and_slew(void) {
    /* TC-POC-01: ARM -> START +60% (>= 240 ms ramp) -> STOP (<= 250 ms) -> START -60% -> STOP -> DISARM */
    cada_fsm_t fsm;
    uint32_t seq = 0u;
    uint32_t t = 0u;
    cada_fsm_init(&fsm, t);
    CHECK(fsm.state == CADA_STATE_INIT);

    cada_board_sensors_t s = healthy_sensors(t);
    cada_fsm_step(&fsm, &s);
    CHECK(fsm.state == CADA_STATE_DISARMED);

    /* Establish heartbeat stream, then ARM */
    send_cmd(&fsm, &seq, t, CADA_ACT_HEARTBEAT, CADA_SRC_OPERATOR, 0, 0);
    t += 50u;
    s = healthy_sensors(t);
    cada_fsm_step(&fsm, &s);
    send_cmd(&fsm, &seq, t, CADA_ACT_ARM, CADA_SRC_OPERATOR, 0, 0);
    CHECK(fsm.state == CADA_STATE_ARMED);

    /* START +60% (+600 permille): at 250 %/s, must still be ramping at +230 ms and reach 600 at +240 ms */
    send_cmd(&fsm, &seq, t, CADA_ACT_START, CADA_SRC_OPERATOR, 600, 0);
    CHECK(fsm.state == CADA_STATE_RAMP_UP);

    for (uint32_t elapsed = 10u; elapsed <= 240u; elapsed += 10u) {
        t += 10u;
        if (elapsed % 100u == 0u) {
            send_cmd(&fsm, &seq, t, CADA_ACT_HEARTBEAT, CADA_SRC_OPERATOR, 600, 0);
        }
        s = healthy_sensors(t);
        cada_fsm_step(&fsm, &s);
        if (elapsed < 240u) {
            CHECK(fsm.state == CADA_STATE_RAMP_UP);
            CHECK(fsm.applied_throttle_milli < 600000);
        }
    }
    CHECK(fsm.state == CADA_STATE_RUNNING);
    CHECK(fsm.applied_throttle_milli == 600000);

    /* STOP from +60%: at 500 %/s (200 ms full scale), reaches 0 in 120 ms <= 250 ms -> ARMED */
    send_cmd(&fsm, &seq, t, CADA_ACT_STOP, CADA_SRC_OPERATOR, 0, 0);
    CHECK(fsm.state == CADA_STATE_RAMP_DOWN);
    uint32_t stop_ms = 0u;
    while (fsm.state == CADA_STATE_RAMP_DOWN && stop_ms < 300u) {
        t += 10u;
        stop_ms += 10u;
        if (stop_ms % 100u == 0u) {
            send_cmd(&fsm, &seq, t, CADA_ACT_HEARTBEAT, CADA_SRC_OPERATOR, 0, 0);
        }
        s = healthy_sensors(t);
        cada_fsm_step(&fsm, &s);
    }
    CHECK(stop_ms <= 250u);
    CHECK(fsm.state == CADA_STATE_ARMED);
    CHECK(fsm.applied_throttle_milli == 0);

    /* Reverse -60% */
    send_cmd(&fsm, &seq, t, CADA_ACT_START, CADA_SRC_OPERATOR, -600, 0);
    for (uint32_t elapsed = 10u; elapsed <= 240u; elapsed += 10u) {
        t += 10u;
        if (elapsed % 100u == 0u) {
            send_cmd(&fsm, &seq, t, CADA_ACT_HEARTBEAT, CADA_SRC_OPERATOR, -600, 0);
        }
        s = healthy_sensors(t);
        cada_fsm_step(&fsm, &s);
    }
    CHECK(fsm.state == CADA_STATE_RUNNING);
    CHECK(fsm.applied_throttle_milli == -600000);

    /* DISARM */
    send_cmd(&fsm, &seq, t, CADA_ACT_DISARM, CADA_SRC_OPERATOR, 0, 0);
    CHECK(fsm.state == CADA_STATE_DISARMED);
    CHECK(fsm.applied_throttle_milli == 0);
}

static void test_tc_poc_02_03_deadman_and_no_autorestart(void) {
    cada_fsm_t fsm;
    uint32_t seq = 0u;
    uint32_t t = 0u;
    cada_fsm_init(&fsm, t);
    cada_board_sensors_t s = healthy_sensors(t);
    cada_fsm_step(&fsm, &s);

    send_cmd(&fsm, &seq, t, CADA_ACT_HEARTBEAT, CADA_SRC_OPERATOR, 0, 0);
    t += 50u;
    cada_fsm_step(&fsm, &(cada_board_sensors_t){.now_ms = t, .ina226_ok = true, .vsys_mv = 3800u, .range_front_mm = 1000u, .range_rear_mm = 1000u});
    send_cmd(&fsm, &seq, t, CADA_ACT_ARM, CADA_SRC_OPERATOR, 0, 0);
    send_cmd(&fsm, &seq, t, CADA_ACT_START, CADA_SRC_OPERATOR, 800, 0);

    /* Ramp up to 80% (320 ms) with 100 ms heartbeats */
    for (int i = 0; i < 32; ++i) {
        t += 10u;
        if (i % 10 == 9) {
            send_cmd(&fsm, &seq, t, CADA_ACT_HEARTBEAT, CADA_SRC_OPERATOR, 800, 0);
        }
        s = healthy_sensors(t);
        cada_fsm_step(&fsm, &s);
    }
    CHECK(fsm.state == CADA_STATE_RUNNING);
    CHECK(fsm.applied_throttle_milli == 800000);

    /* Corrupt UDP packet must be rejected WITHOUT resetting heartbeat timer or changing state */
    const uint32_t last_rx = fsm.last_rx_ms;
    uint8_t garbage[CADA_CMD_FRAME_SIZE] = {0x44, 0x43, 0x01, 0x01, 0xAA};
    CHECK(!cada_fsm_on_udp_packet(&fsm, garbage, sizeof(garbage), last_rx + 150u));
    CHECK(fsm.proto_err_count == 1u);
    CHECK(fsm.state == CADA_STATE_RUNNING);

    /* Duplicate/out-of-order seq on active stream must also be rejected WITHOUT resetting Deadman */
    cada_cmd_frame_t stale_cmd;
    memset(&stale_cmd, 0, sizeof(stale_cmd));
    stale_cmd.seq = seq; /* duplicate of last accepted seq */
    stale_cmd.client_ms = last_rx + 160u;
    stale_cmd.action = CADA_ACT_HEARTBEAT;
    stale_cmd.source = CADA_SRC_OPERATOR;
    stale_cmd.throttle_permille = -900;
    uint8_t stale_wire[CADA_CMD_FRAME_SIZE];
    cada_cmd_encode(&stale_cmd, stale_wire);
    CHECK(!cada_fsm_on_udp_packet(&fsm, stale_wire, sizeof(stale_wire), last_rx + 160u));
    CHECK(fsm.proto_err_count == 2u);
    CHECK(fsm.last_rx_ms == last_rx);
    CHECK(fsm.target_throttle_milli == 800000);

    /* Stop sending heartbeats -> at last_rx + 300 ms still OK; at last_rx + 301 ms -> FAULT_LOCKOUT & 0/0! */
    t = last_rx + 300u;
    s = healthy_sensors(t);
    cada_fsm_step(&fsm, &s);
    CHECK(fsm.state == CADA_STATE_RUNNING);

    t = last_rx + 301u;
    s = healthy_sensors(t);
    cada_fsm_step(&fsm, &s);
    CHECK(fsm.state == CADA_STATE_FAULT_LOCKOUT);
    CHECK((fsm.fault_flags & CADA_FAULT_DEADMAN) != 0u);
    CHECK(fsm.applied_throttle_milli == 0);

    /* TC-POC-03: Link returns with HEARTBEAT, ARM, START -> MUST stay FAULT_LOCKOUT until CLEAR_FAULT! */
    t += 50u;
    send_cmd(&fsm, &seq, t, CADA_ACT_HEARTBEAT, CADA_SRC_OPERATOR, 800, 0);
    send_cmd(&fsm, &seq, t, CADA_ACT_ARM, CADA_SRC_OPERATOR, 800, 0);
    send_cmd(&fsm, &seq, t, CADA_ACT_START, CADA_SRC_OPERATOR, 800, 0);
    CHECK(fsm.state == CADA_STATE_FAULT_LOCKOUT);
    CHECK(fsm.applied_throttle_milli == 0);

    /* Explicit 3-step recovery: CLEAR_FAULT -> ARM -> START */
    send_cmd(&fsm, &seq, t, CADA_ACT_CLEAR_FAULT, CADA_SRC_OPERATOR, 0, 0);
    CHECK(fsm.state == CADA_STATE_DISARMED);
    CHECK(fsm.fault_flags == CADA_FAULT_NONE);

    t += 50u;
    s = healthy_sensors(t);
    cada_fsm_step(&fsm, &s);
    send_cmd(&fsm, &seq, t, CADA_ACT_ARM, CADA_SRC_OPERATOR, 0, 0);
    CHECK(fsm.state == CADA_STATE_ARMED);
    send_cmd(&fsm, &seq, t, CADA_ACT_START, CADA_SRC_OPERATOR, 400, 0);
    CHECK(fsm.state == CADA_STATE_RAMP_UP);
}

static void test_overcurrent_inrush_window(void) {
    cada_fsm_t fsm;
    cada_fsm_init(&fsm, 0u);
    cada_board_sensors_t s = healthy_sensors(0u);
    cada_fsm_step(&fsm, &s);

    /* Two 200 ms bursts separated by a normal sample must not trip; the window restarts */
    uint32_t t = 0u;
    for (int burst = 0; burst < 2; ++burst) {
        for (int i = 0; i < 20; ++i) {
            t += 10u;
            s = healthy_sensors(t);
            s.isys_ma = 819; /* R100 shunt saturated */
            cada_fsm_step(&fsm, &s);
        }
        CHECK(fsm.state == CADA_STATE_DISARMED);
        t += 10u;
        s = healthy_sensors(t);
        cada_fsm_step(&fsm, &s);
    }

    for (int i = 0; i < 21; ++i) {
        t += 10u;
        s = healthy_sensors(t);
        s.isys_ma = 819;
        cada_fsm_step(&fsm, &s);
    }
    CHECK(fsm.state == CADA_STATE_FAULT_LOCKOUT);
    CHECK((fsm.fault_flags & CADA_FAULT_OVERCURRENT) != 0u);
}

static void test_tc_poc_04_05_overcurrent_undervolt_and_gate(void) {
    cada_fsm_t fsm;
    uint32_t seq = 0u;
    uint32_t t = 0u;
    cada_fsm_init(&fsm, t);

    /* Undervoltage at INIT (< 3.15 V) -> immediate FAULT_LOCKOUT */
    cada_board_sensors_t low_init = healthy_sensors(t);
    low_init.vsys_mv = 3100u;
    cada_fsm_step(&fsm, &low_init);
    CHECK(fsm.state == CADA_STATE_FAULT_LOCKOUT);
    CHECK((fsm.fault_flags & CADA_FAULT_UNDERVOLT) != 0u);

    /* Re-init healthy, arm, run, then test ISR overcurrent & obstacle gate & source priority */
    cada_fsm_init(&fsm, t);
    cada_board_sensors_t s = healthy_sensors(t);
    cada_fsm_step(&fsm, &s);
    send_cmd(&fsm, &seq, t, CADA_ACT_HEARTBEAT, CADA_SRC_OPERATOR, 0, 0);
    t += 50u;
    s = healthy_sensors(t);
    cada_fsm_step(&fsm, &s);
    send_cmd(&fsm, &seq, t, CADA_ACT_ARM, CADA_SRC_OPERATOR, 0, 0);
    send_cmd(&fsm, &seq, t, CADA_ACT_START, CADA_SRC_OPERATOR, 500, 900);

    /* Autopilot command while operator holdoff is active must be ignored */
    uint32_t ap_seq = 0u;
    send_cmd(&fsm, &ap_seq, t + 10u, CADA_ACT_HEARTBEAT, CADA_SRC_AUTOPILOT, -900, -900);
    CHECK(fsm.target_throttle_milli == 500000);

    /* Alternating sources must NOT allow replaying old OPERATOR seq */
    cada_cmd_frame_t replay_op;
    memset(&replay_op, 0, sizeof(replay_op));
    replay_op.seq = seq; /* already used operator seq */
    replay_op.client_ms = t + 20u;
    replay_op.action = CADA_ACT_DISARM;
    replay_op.source = CADA_SRC_OPERATOR;
    uint8_t replay_wire[CADA_CMD_FRAME_SIZE];
    cada_cmd_encode(&replay_op, replay_wire);
    /* While ARMED/RAMP_UP with fresh link, duplicate seq must be rejected */
    CHECK(!cada_fsm_on_udp_packet(&fsm, replay_wire, sizeof(replay_wire), t + 20u));

    /* Advance 250 ms: steering hold clamp (> CADA_STEER_PULSE_MS) must limit steer to CADA_STEER_HOLD_PERMILLE */
    for (int i = 0; i < 25; ++i) {
        t += 10u;
        if (i == 9) {
            send_cmd(&fsm, &seq, t, CADA_ACT_HEARTBEAT, CADA_SRC_OPERATOR, 500, 900);
        }
        s = healthy_sensors(t);
        cada_fsm_step(&fsm, &s);
    }
    CHECK(fsm.applied_steer_permille == CADA_STEER_HOLD_PERMILLE);

    /* Front obstacle at 120 mm (< 180 mm) must clamp forward throttle toward 0, but permit reverse */
    for (int i = 0; i < 25; ++i) {
        t += 10u;
        if (i % 8 == 0) {
            send_cmd(&fsm, &seq, t, CADA_ACT_HEARTBEAT, CADA_SRC_OPERATOR, 500, 0);
        }
        s = healthy_sensors(t);
        s.range_front_mm = 120u;
        cada_fsm_step(&fsm, &s);
    }
    CHECK(fsm.applied_throttle_milli == 0);
    CHECK((fsm.status_flags & CADA_STATUS_BARRIER_FRONT) != 0u);

    /* Hardware INA_ALERT ISR -> immediate 0/0 & FAULT_LOCKOUT, cannot clear while alert remains low */
    cada_fsm_trigger_overcurrent_isr(&fsm);
    CHECK(fsm.state == CADA_STATE_FAULT_LOCKOUT);
    CHECK(fsm.applied_throttle_milli == 0);
    send_cmd(&fsm, &seq, t, CADA_ACT_CLEAR_FAULT, CADA_SRC_OPERATOR, 0, 0);
    CHECK(fsm.state == CADA_STATE_FAULT_LOCKOUT);

    /* Release hardware alert -> AUTOPILOT still cannot CLEAR_FAULT or ARM, only OPERATOR can! */
    t += 10u;
    s = healthy_sensors(t);
    s.ina_alert_low = false;
    cada_fsm_step(&fsm, &s);
    send_cmd(&fsm, &ap_seq, t, CADA_ACT_CLEAR_FAULT, CADA_SRC_AUTOPILOT, 0, 0);
    CHECK(fsm.state == CADA_STATE_FAULT_LOCKOUT);

    send_cmd(&fsm, &seq, t, CADA_ACT_CLEAR_FAULT, CADA_SRC_OPERATOR, 0, 0);
    CHECK(fsm.state == CADA_STATE_DISARMED);

    /* AUTOPILOT cannot ARM from DISARMED even after holdoff expires */
    t += 1200u;
    s = healthy_sensors(t);
    cada_fsm_step(&fsm, &s);
    send_cmd(&fsm, &ap_seq, t, CADA_ACT_ARM, CADA_SRC_AUTOPILOT, 0, 0);
    CHECK(fsm.state == CADA_STATE_DISARMED);
}

static void test_handoff_and_large_dt_clamp(void) {
    cada_fsm_t fsm;
    uint32_t op_seq = 0u;
    uint32_t ap_seq = 0u;
    uint32_t t = 0u;
    cada_fsm_init(&fsm, t);
    cada_board_sensors_t s = healthy_sensors(t);
    cada_fsm_step(&fsm, &s);

    send_cmd(&fsm, &op_seq, t, CADA_ACT_HEARTBEAT, CADA_SRC_OPERATOR, 0, 0);
    t += 50u;
    s = healthy_sensors(t);
    cada_fsm_step(&fsm, &s);
    send_cmd(&fsm, &op_seq, t, CADA_ACT_ARM, CADA_SRC_OPERATOR, 0, 0);
    send_cmd(&fsm, &op_seq, t, CADA_ACT_START, CADA_SRC_OPERATOR, 0, 0);
    CHECK(fsm.state == CADA_STATE_RAMP_UP);

    /* Giant dt_ms (e.g. scheduler stall within heartbeat window): slew step is clamped to <= 50 ms (<= 125 permille) */
    send_cmd(&fsm, &op_seq, t + 10u, CADA_ACT_HEARTBEAT, CADA_SRC_OPERATOR, 1000, 0);
    t += 200u;
    s = healthy_sensors(t);
    cada_fsm_step(&fsm, &s);
    CHECK(fsm.applied_throttle_milli <= 125000);
    CHECK(fsm.state == CADA_STATE_RAMP_UP);

    /* Operator had non-zero throttle (+600 permille), then hands off / goes silent while AUTOPILOT sends heartbeats:
       once operator silence exceeds 300 ms inside 1000 ms holdoff, stale operator target MUST zero out,
       and after 1000 ms autopilot vector is accepted! */
    send_cmd(&fsm, &op_seq, t, CADA_ACT_HEARTBEAT, CADA_SRC_OPERATOR, 600, 250);
    for (int i = 0; i < 12; ++i) {
        t += 100u;
        send_cmd(&fsm, &ap_seq, t, CADA_ACT_HEARTBEAT, CADA_SRC_AUTOPILOT, 220, 150);
        s = healthy_sensors(t);
        cada_fsm_step(&fsm, &s);
        CHECK(fsm.state != CADA_STATE_FAULT_LOCKOUT);
        if (i >= 3 && i < 10) {
            /* Between 400 ms and 1000 ms after last operator frame, target MUST be forced to 0/0 */
            CHECK(fsm.target_throttle_milli == 0);
            CHECK(fsm.target_steer_permille == 0);
        }
    }
    CHECK(fsm.active_source == CADA_SRC_AUTOPILOT);
    CHECK(fsm.target_throttle_milli == 220000);
    CHECK(fsm.target_steer_permille == 150);
}

static void test_non_operator_frames_cannot_weaken_safety(void) {
    cada_fsm_t fsm;
    uint32_t op_seq = 0u;
    uint32_t ap_seq = 0u;
    uint32_t t = 0u;
    cada_fsm_init(&fsm, t);

    /* DISARM during operator holdoff must not skip the INIT supply check */
    send_cmd(&fsm, &op_seq, t, CADA_ACT_HEARTBEAT, CADA_SRC_OPERATOR, 0, 0);
    send_cmd(&fsm, &ap_seq, t, CADA_ACT_DISARM, CADA_SRC_AUTOPILOT, 0, 0);
    CHECK(fsm.state == CADA_STATE_INIT);

    cada_board_sensors_t s = healthy_sensors(t);
    cada_fsm_step(&fsm, &s);
    send_cmd(&fsm, &op_seq, t, CADA_ACT_ARM, CADA_SRC_OPERATOR, 0, 0);
    send_cmd(&fsm, &op_seq, t, CADA_ACT_START, CADA_SRC_OPERATOR, 600, 0);

    /* Ignored non-operator frames must not keep the deadman alive */
    for (int i = 0; i < 4; ++i) {
        t += 100u;
        send_cmd(&fsm, &ap_seq, t, CADA_ACT_ARM, CADA_SRC_AUTOPILOT, 0, 0);
        send_cmd(&fsm, &ap_seq, t, CADA_ACT_CLEAR_FAULT, CADA_SRC_AUTOPILOT, 0, 0);
        s = healthy_sensors(t);
        cada_fsm_step(&fsm, &s);
    }
    CHECK(fsm.state == CADA_STATE_FAULT_LOCKOUT);
    CHECK(fsm.applied_throttle_milli == 0);

    /* Non-operator DISARM must not leave FAULT_LOCKOUT */
    send_cmd(&fsm, &op_seq, t, CADA_ACT_ESTOP, CADA_SRC_OPERATOR, 0, 0);
    send_cmd(&fsm, &op_seq, t, CADA_ACT_HEARTBEAT, CADA_SRC_OPERATOR, 0, 0);
    send_cmd(&fsm, &ap_seq, t, CADA_ACT_DISARM, CADA_SRC_AUTOPILOT, 0, 0);
    CHECK(fsm.state == CADA_STATE_FAULT_LOCKOUT);
}

int main(void) {
    test_non_operator_frames_cannot_weaken_safety();
    test_crc_and_wire_codec();
    test_tc_poc_01_nominal_cycle_and_slew();
    test_tc_poc_02_03_deadman_and_no_autorestart();
    test_overcurrent_inrush_window();
    test_tc_poc_04_05_overcurrent_undervolt_and_gate();
    test_handoff_and_large_dt_clamp();
    printf("ALL CADA PROTO & FSM UNIT TESTS PASSED\n");
    return 0;
}
