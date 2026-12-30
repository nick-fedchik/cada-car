#undef NDEBUG

#include "cada_docking.h"
#include "cada_fsm.h"
#include "cada_guard.h"
#include "cada_i2c_drivers.h"
#include "cada_proto.h"
#include "cada_surface_ml.h"
#include "cam_protocol.h"
#include "rover_runtime.h"
#include "vectors/surface_ml_vectors.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint16_t ina_regs[256];
    uint8_t  ina_addr;
    uint8_t  vl53_addr[2];
    bool     xshut_high[2];
    uint32_t delay_calls;
    uint32_t scl_recover_calls;
    bool     fail_next_read;
} mock_i2c_ctx_t;

static uint8_t active_vl53_index(const mock_i2c_ctx_t *m, uint8_t dev_addr) {
    for (uint8_t i = 0u; i < 2u; ++i) {
        if (m->xshut_high[i] && m->vl53_addr[i] == dev_addr) {
            return i;
        }
    }
    return 0xFFu;
}

static bool mock_i2c_write(void *ctx, uint8_t dev_addr, const uint8_t *data, size_t len) {
    mock_i2c_ctx_t *m = (mock_i2c_ctx_t *)ctx;
    if (dev_addr == m->ina_addr && len == 3u) {
        m->ina_regs[data[0]] = (uint16_t)(((uint16_t)data[1] << 8) | data[2]);
        return true;
    }
    const uint8_t v_idx = active_vl53_index(m, dev_addr);
    if (v_idx < 2u && len == 2u && data[0] == 0x8Au) {
        m->vl53_addr[v_idx] = (uint8_t)(data[1] & 0x7Fu);
        return true;
    }
    return false;
}

static bool mock_i2c_write_read(void *ctx, uint8_t dev_addr,
                                const uint8_t *tx, size_t tx_len,
                                uint8_t *rx, size_t rx_len) {
    mock_i2c_ctx_t *m = (mock_i2c_ctx_t *)ctx;
    if (m->fail_next_read) {
        m->fail_next_read = false;
        return false;
    }
    if (dev_addr == m->ina_addr && tx_len == 1u && rx_len == 2u) {
        const uint16_t v = m->ina_regs[tx[0]];
        rx[0] = (uint8_t)(v >> 8);
        rx[1] = (uint8_t)(v & 0xFFu);
        return true;
    }
    const uint8_t v_idx = active_vl53_index(m, dev_addr);
    if (v_idx < 2u && tx_len == 1u && rx_len == 1u && tx[0] == 0xC0u) {
        rx[0] = 0xEEu;
        return true;
    }
    return false;
}

static void mock_set_xshut(void *ctx, uint8_t sensor_index, bool level_high) {
    mock_i2c_ctx_t *m = (mock_i2c_ctx_t *)ctx;
    if (sensor_index < 2u) {
        if (!m->xshut_high[sensor_index] && level_high) {
            m->vl53_addr[sensor_index] = CADA_I2C_ADDR_VL53L0X_DEF;
        }
        m->xshut_high[sensor_index] = level_high;
    }
}

static void mock_recover_scl(void *ctx) {
    mock_i2c_ctx_t *m = (mock_i2c_ctx_t *)ctx;
    m->scl_recover_calls++;
}

static void mock_delay_us(void *ctx, uint32_t us) {
    mock_i2c_ctx_t *m = (mock_i2c_ctx_t *)ctx;
    if (us > 0u) {
        m->delay_calls++;
    }
}

static void test_i2c_drivers(void) {
    mock_i2c_ctx_t m;
    memset(&m, 0, sizeof(m));
    m.ina_addr = CADA_I2C_ADDR_INA226;
    m.ina_regs[CADA_INA226_REG_MANUF_ID] = CADA_INA226_MANUF_TI;
    m.ina_regs[CADA_INA226_REG_DIE_ID]   = CADA_INA226_DIE_ID_VAL;

    const cada_i2c_bus_t bus = {
        .ctx = &m,
        .write_bytes = mock_i2c_write,
        .write_read = mock_i2c_write_read,
        .set_xshut = mock_set_xshut,
        .recover_scl_9clocks = mock_recover_scl,
        .delay_us = mock_delay_us
    };

    /* 1. Verify INA226 100 mOhm & 25 mOhm calibration math (Issue #10) */
    assert(cada_ina226_compute_cal(100u, 100u) == 512u);
    assert(cada_ina226_compute_cal(25u, 100u) == 2048u);
    assert(cada_ina226_compute_sol_limit(100u, 800u) == 32000u);

    cada_ina226_cfg_t cfg = {
        .i2c_addr = CADA_I2C_ADDR_INA226,
        .shunt_mohm = 100u,
        .current_lsb_ua = 100u,
        .alert_limit_ma = 800u,
        .cal_reg = 0u
    };
    assert(cada_ina226_init(&bus, &cfg));
    assert(m.ina_regs[CADA_INA226_REG_CALIBRATION] == 512u);
    assert(m.ina_regs[CADA_INA226_REG_ALERT_LIMIT] == 32000u);
    assert((m.ina_regs[CADA_INA226_REG_MASK_ENABLE] & 0x8000u) != 0u);

    /* Module without A0 bridge: found at 0x40 */
    m.ina_addr = CADA_I2C_ADDR_INA226_NOBRIDGE;
    cada_ina226_cfg_t cfg40 = { .i2c_addr = CADA_I2C_ADDR_INA226 };
    assert(cada_ina226_init(&bus, &cfg40));
    assert(cfg40.i2c_addr == CADA_I2C_ADDR_INA226_NOBRIDGE);
    m.ina_addr = CADA_I2C_ADDR_INA226;
    m.scl_recover_calls = 0u;

    /* Simulate 3850 mV (3080 LSB * 1.25 mV) and -240 mA inductive charging (-2400 LSB * 0.1 mA) */
    m.ina_regs[CADA_INA226_REG_BUS_VOLT]   = 3080u;
    m.ina_regs[CADA_INA226_REG_SHUNT_VOLT] = (uint16_t)(int16_t)(-9600);
    m.ina_regs[CADA_INA226_REG_CURRENT]    = (uint16_t)(int16_t)(-2400);
    m.ina_regs[CADA_INA226_REG_MASK_ENABLE]= 0x8001u;

    cada_ina226_sample_t samp;
    assert(cada_ina226_read(&bus, &cfg, &samp));
    assert(samp.vsys_mv == 3850u);
    assert(samp.isys_ma == -240);
    assert(!samp.alert_latched);

    /* Simulate stuck SDA read -> automatic 9-clock SCL bus recovery */
    m.fail_next_read = true;
    assert(cada_ina226_read(&bus, &cfg, &samp));
    assert(m.scl_recover_calls == 1u);

    /* 2. Dual VL53L0X XSHUT address separation: 0x29 -> 0x30 (front) & 0x31 (rear) */
    assert(cada_vl53l0x_assign_dual_addresses(&bus,
                                              CADA_I2C_ADDR_VL53L0X_FRNT,
                                              CADA_I2C_ADDR_VL53L0X_REAR));
    assert(m.xshut_high[0] && m.vl53_addr[0] == 0x30u);
    assert(m.xshut_high[1] && m.vl53_addr[1] == 0x31u);

    /* v2.0: rear sensor alone on the bus must still come up at 0x31 */
    memset(m.xshut_high, 0, sizeof(m.xshut_high));
    memset(m.vl53_addr, 0, sizeof(m.vl53_addr));
    assert(cada_vl53l0x_assign_rear_address(&bus, CADA_I2C_ADDR_VL53L0X_REAR));
    assert(!m.xshut_high[0]);
    assert(m.xshut_high[1] && m.vl53_addr[1] == 0x31u);

    /* 3. HDC1080 conversion & SSD1306 4-line status formatting */
    assert(cada_hdc1080_raw_to_deci_c(25800u) == 250);
    assert(cada_hdc1080_raw_to_permille_rh(32768u) == 500u);

    char oled[4][22];
    cada_ssd1306_format_status(oled, (uint8_t)CADA_STATE_ARMED, CADA_FAULT_NONE, 3780u, -195, -52);
    assert(strstr(oled[0], "ARMED") != NULL);
    assert(strstr(oled[1], "3.78V") != NULL || strstr(oled[1], "3780") != NULL);
    assert(strstr(oled[1], "-195") != NULL || strstr(oled[2], "-195") != NULL);
}

static uint8_t g_oled_ram[8][128];
static uint8_t g_oled_page, g_oled_col;

static bool oled_mock_write(void *ctx, uint8_t addr, const uint8_t *data, size_t len) {
    (void)ctx;
    assert(addr == CADA_I2C_ADDR_SSD1306);
    if (len == 4u && data[0] == 0x00u && (data[1] & 0xF0u) == 0xB0u) {
        g_oled_page = data[1] & 0x07u;
        g_oled_col = (uint8_t)((data[2] & 0x0Fu) | ((data[3] & 0x0Fu) << 4u));
    } else if (data[0] == 0x40u) {
        assert((size_t)g_oled_col + len - 1u <= 128u);
        memcpy(&g_oled_ram[g_oled_page][g_oled_col], &data[1], len - 1u);
    }
    return true;
}

static void test_ssd1306_chunked_render(void) {
    const cada_i2c_bus_t bus = {.write_bytes = oled_mock_write};
    memset(g_oled_ram, 0xFF, sizeof(g_oled_ram));
    assert(cada_ssd1306_init(&bus));
    assert(g_oled_ram[7][127] == 0u); /* power-on garbage cleared */

    /* The 6th character straddles the first two 32-column chunks */
    const char lines[4][22] = {"", "     1", "", ""};
    for (uint8_t c = 0u; c < CADA_SSD1306_CHUNKS; ++c) {
        assert(cada_ssd1306_write_chunk(&bus, lines, c));
    }
    static const uint8_t one[5] = {0x00, 0x42, 0x7F, 0x40, 0x00};
    assert(memcmp(&g_oled_ram[2][30], one, sizeof(one)) == 0);
    assert(!cada_ssd1306_write_chunk(&bus, lines, CADA_SSD1306_CHUNKS));
}

static void test_int8_surface_ml_golden_vectors(void) {
    assert(cada_surface_model_flash_bytes() <= 32768u);
    assert(cada_surface_model_flash_bytes() >= 15000u);

    for (unsigned v = 0u; v < 12u; ++v) {
        const cada_ml_golden_case_t *vec = &CADA_ML_GOLDEN_CASES[v];
        cada_sensor_sample_t win[CADA_ML_WINDOW_LEN];
        memset(win, 0, sizeof(win));
        for (unsigned t = 0u; t < CADA_ML_WINDOW_LEN; ++t) {
            win[t].accel_mg[0] = vec->raw_samples[t][0];
            win[t].accel_mg[1] = vec->raw_samples[t][1];
            win[t].accel_mg[2] = vec->raw_samples[t][2];
            win[t].gyro_mdps[2] = vec->raw_samples[t][3];
            win[t].isys_ma = vec->raw_samples[t][4];
            win[t].wheel_delta = (uint16_t)vec->raw_samples[t][5];
        }
        int8_t tensor[CADA_ML_WINDOW_LEN][CADA_ML_IN_CHANNELS];
        cada_surface_quantize_window(win, vec->throttle_pm, tensor);
        assert(memcmp(tensor, vec->expected_tensor, sizeof(tensor)) == 0);

        cada_surface_ml_result_t res;
        cada_surface_infer_int8(&tensor[0][0], &res);
        assert((uint8_t)res.predicted_surface == vec->expected_surface);
        for (unsigned c = 0u; c < 4u; ++c) {
            assert(res.logits[c] == vec->expected_logits[c]);
        }
    }

    /* Verify hysteretic traction limiter caps throttle to 450 permille on >= 2 consecutive SLIP windows */
    cada_surface_tracker_t trk;
    cada_surface_tracker_init(&trk);
    assert(cada_surface_apply_traction_cap(&trk, CADA_SURF_SLIP, 900) == 900);
    assert(cada_surface_apply_traction_cap(&trk, CADA_SURF_SLIP, 900) == CADA_ML_SLIP_CAP_PM);
    assert(cada_surface_apply_traction_cap(&trk, CADA_SURF_SLIP, -850) == -CADA_ML_SLIP_CAP_PM);
}

static void test_guard_coincidence_and_servo_blanking(void) {
    cada_guard_t g;
    cada_guard_init(&g, 1000u);

    /* Single-sensor trigger (cat / Wi-Fi / draft) MUST NOT raise alert */
    cada_guard_step(&g, 1100u, true, CADA_STATE_DISARMED, 0u, 0, true, false);
    assert(!g.alert_active);
    cada_guard_step(&g, 3700u, true, CADA_STATE_DISARMED, 0u, 0, false, false);
    assert(!g.alert_active);

    /* SG-90 camera tilt movement blanks both sensors for 1200 ms */
    cada_guard_step(&g, 4000u, true, CADA_STATE_DISARMED, 0u, -15, true, true);
    assert(!g.alert_active);

    /* True human coincidence after blanking expires */
    cada_guard_step(&g, 5500u, true, CADA_STATE_DISARMED, 0u, -15, true, false);
    assert(!g.alert_active);
    cada_guard_step(&g, 6200u, true, CADA_STATE_DISARMED, 0u, -15, false, true);
    assert(g.alert_active && g.trigger_count == 1u);

    /* Arming chassis immediately cancels guard alert */
    cada_guard_step(&g, 6300u, true, CADA_STATE_ARMED, 0u, -15, true, true);
    assert(!g.alert_active);
}

static void test_inductive_docking_lifecycle(void) {
    /* Closed-loop test coupled directly with cada_fsm to prove Table 1 arming transitions:
       DISARMED -> HEARTBEAT -> ARM -> ARMED -> RAMP_UP/RUNNING -> CHARGING (DISARMED)
       -> HEARTBEAT -> ARM -> ARMED -> UNDOCKING -> COMPLETE (DISARMED) */
    cada_dock_ctrl_t d;
    cada_fsm_t fsm;
    cada_dock_init(&d, 0u);
    cada_fsm_init(&fsm, 0u);

    cada_board_sensors_t fsens;
    memset(&fsens, 0, sizeof(fsens));
    fsens.ina226_ok = true;
    fsens.vsys_mv = 3300u; /* Canonical 3.30 V return-to-dock threshold */
    fsens.isys_ma = 110;
    fsens.range_front_mm = 420u;
    fsens.range_rear_mm = 800u;
    cada_fsm_step(&fsm, &fsens); /* INIT -> DISARMED */
    assert(fsm.state == CADA_STATE_DISARMED);

    /* Operator explicitly grants CADA_CMD_FLAG_AUTO_DOCK standby permission, then goes idle > 1000 ms */
    cada_cmd_frame_t op_grant;
    memset(&op_grant, 0, sizeof(op_grant));
    op_grant.seq = 1u;
    op_grant.client_ms = 10u;
    op_grant.action = CADA_ACT_HEARTBEAT;
    op_grant.source = CADA_SRC_OPERATOR;
    op_grant.flags = CADA_CMD_FLAG_AUTO_DOCK;
    uint8_t wire[CADA_CMD_FRAME_SIZE];
    cada_cmd_encode(&op_grant, wire);
    assert(cada_fsm_on_udp_packet(&fsm, wire, sizeof(wire), 10u));

    cada_dock_inputs_t in;
    memset(&in, 0, sizeof(in));
    in.now_ms = 1200u;
    in.fsm_state = fsm.state;
    in.auto_dock_enabled = true;
    in.vsys_mv = 3850u; /* Above trigger -> stays IDLE */
    in.isys_ma = 110;
    in.temp_deci_c = 250;
    in.range_front_mm = 420u;
    in.range_rear_mm = 800u;
    in.marker_visible = true;
    in.marker_err_permille = -150;

    cada_cmd_frame_t cmd;
    assert(!cada_dock_step(&d, &in, &cmd));
    assert(d.phase == CADA_DOCK_IDLE);

    in.vsys_mv = 3300u; /* Reaches 3.30 V -> enters SEARCH_MARKER */
    assert(cada_dock_step(&d, &in, &cmd));
    assert(d.phase == CADA_DOCK_SEARCH_MARKER);
    assert(cmd.cam_tilt_deg == CADA_DOCK_GIMBAL_DOWN_DEG);

    /* Marker visible -> APPROACH; since fsm is DISARMED, docking primes HEARTBEAT -> ARM -> START */
    in.now_ms = 1250u;
    assert(cada_dock_step(&d, &in, &cmd));
    assert(d.phase == CADA_DOCK_APPROACH);

    for (unsigned step = 0u; step < 4u; ++step) {
        in.now_ms += 20u;
        in.fsm_state = fsm.state;
        assert(cada_dock_step(&d, &in, &cmd));
        cada_cmd_encode(&cmd, wire);
        assert(cada_fsm_on_udp_packet(&fsm, wire, sizeof(wire), in.now_ms));
        fsens.now_ms = in.now_ms;
        cada_fsm_step(&fsm, &fsens);
    }
    assert(fsm.state == CADA_STATE_RAMP_UP || fsm.state == CADA_STATE_RUNNING);
    assert(cmd.action == CADA_ACT_START && cmd.throttle_permille > 0 && cmd.steer_permille < 0);

    /* Enter coil zone: range <= 90 mm and negative charging current detected -> ALIGN_SETTLE */
    in.now_ms = 1500u;
    in.fsm_state = fsm.state;
    in.range_front_mm = 80u;
    in.isys_ma = -140;
    assert(cada_dock_step(&d, &in, &cmd));
    assert(d.phase == CADA_DOCK_ALIGN_SETTLE);

    /* Sweep micro-steps across mutual inductance peak: -140 -> -265 (peak) -> -210 (overshoot drop >= 25 mA) */
    in.now_ms += 200u;
    in.isys_ma = -265;
    assert(cada_dock_step(&d, &in, &cmd)); /* settles at -265, advances to ALIGN_FORWARD */
    assert(d.phase == CADA_DOCK_ALIGN_FORWARD);
    in.now_ms += 100u;
    assert(cada_dock_step(&d, &in, &cmd)); /* finishes 90 ms forward pulse -> ALIGN_SETTLE */
    assert(d.phase == CADA_DOCK_ALIGN_SETTLE);

    in.now_ms += 200u;
    in.isys_ma = -210; /* |I_chg| dropped by 55 mA >= 25 mA -> backs off to peak! */
    assert(cada_dock_step(&d, &in, &cmd));
    assert(d.phase == CADA_DOCK_ALIGN_BACKOFF);
    in.now_ms += 100u;
    assert(cada_dock_step(&d, &in, &cmd)); /* finishes backoff -> ALIGN_SETTLE */
    assert(d.phase == CADA_DOCK_ALIGN_SETTLE);

    in.now_ms += 200u;
    in.isys_ma = -260;
    assert(cada_dock_step(&d, &in, &cmd)); /* enters CHARGING & disarms H-bridges! */
    assert(d.phase == CADA_DOCK_CHARGING);
    assert(d.best_charge_ma == -265);
    assert(cmd.action == CADA_ACT_DISARM && cmd.throttle_permille == 0);
    cada_cmd_encode(&cmd, wire);
    assert(cada_fsm_on_udp_packet(&fsm, wire, sizeof(wire), in.now_ms));
    fsens.now_ms = in.now_ms;
    fsens.isys_ma = -260;
    cada_fsm_step(&fsm, &fsens);
    assert(fsm.state == CADA_STATE_DISARMED);

    /* Verify canonical +42.0 degC boundary (docs/hardware.md): 41.9 degC keeps charging */
    in.now_ms += 5000u;
    in.fsm_state = fsm.state;
    in.temp_deci_c = 419;
    assert(cada_dock_step(&d, &in, &cmd));
    assert(d.phase == CADA_DOCK_CHARGING);

    /* Reach full 3S Ni-MH charge (4420 mV, taper current > -90 mA) -> UNDOCKING */
    in.now_ms += 35000u;
    in.temp_deci_c = 340;
    in.vsys_mv = 4420u;
    in.isys_ma = -65;
    assert(cada_dock_step(&d, &in, &cmd));
    assert(d.phase == CADA_DOCK_UNDOCKING);
    assert(d.done_reason == CADA_DOCK_DONE_FULL_VOLT);
    cada_cmd_encode(&cmd, wire);
    assert(cada_fsm_on_udp_packet(&fsm, wire, sizeof(wire), in.now_ms)); /* HEARTBEAT */

    /* Re-arm from DISARMED sleep and reverse off coil */
    for (unsigned step = 0u; step < 3u; ++step) {
        in.now_ms += 20u;
        in.fsm_state = fsm.state;
        assert(cada_dock_step(&d, &in, &cmd));
        cada_cmd_encode(&cmd, wire);
        assert(cada_fsm_on_udp_packet(&fsm, wire, sizeof(wire), in.now_ms));
        fsens.now_ms = in.now_ms;
        fsens.vsys_mv = 4150u;
        cada_fsm_step(&fsm, &fsens);
    }
    assert(fsm.state == CADA_STATE_RAMP_UP || fsm.state == CADA_STATE_RUNNING);
    assert(cmd.action == CADA_ACT_START && cmd.throttle_permille < 0);

    /* Reverse >= 12 wheel pulses off coil until discharge current returns (> 0 mA) */
    in.now_ms += 500u;
    in.fsm_state = fsm.state;
    in.wheel_pulses += 14u;
    in.isys_ma = 105;
    (void)cada_dock_step(&d, &in, &cmd);
    assert(d.phase == CADA_DOCK_COMPLETE);
    assert(cmd.action == CADA_ACT_DISARM && cmd.throttle_permille == 0);

    /* Verify +42.0 degC thermal cutoff (420 deci-C) & coil-decoupling abort (CADA_DOCK_DONE_COIL_LOST) */
    cada_dock_init(&d, 0u);
    d.phase = CADA_DOCK_CHARGING;
    d.charge_start_ms = 0u;
    in.now_ms = 1000u;
    in.vsys_mv = 3950u;
    in.isys_ma = -200;
    in.temp_deci_c = 420;
    assert(cada_dock_step(&d, &in, &cmd));
    assert(d.phase == CADA_DOCK_UNDOCKING && d.done_reason == CADA_DOCK_DONE_THERMAL);

    cada_dock_init(&d, 0u);
    d.phase = CADA_DOCK_CHARGING;
    d.charge_start_ms = 0u;
    in.temp_deci_c = 280;
    in.vsys_mv = 3850u;
    in.isys_ma = 95; /* Coil knocked off -> positive discharge current */
    in.now_ms = 1000u;
    assert(cada_dock_step(&d, &in, &cmd));
    assert(d.phase == CADA_DOCK_CHARGING);
    in.now_ms = 4100u; /* >= 3000 ms sustained coil loss -> ABORTED */
    assert(cada_dock_step(&d, &in, &cmd));
    assert(d.phase == CADA_DOCK_ABORTED && d.done_reason == CADA_DOCK_DONE_COIL_LOST);
}

static void test_rover_runtime_and_cam_protocol(void) {
    /* Verify H-bridge non-overlapping PWM mapping (0 shoot-through) & SG-90 pulse math */
    cada_pwm_outputs_t pwm;
    cada_rover_permille_to_pwm(1000, -500, &pwm);
    assert(pwm.drv_in1_duty == 1023u && pwm.drv_in2_duty == 0u);
    assert(pwm.str_in3_duty == 512u && pwm.str_in4_duty == 0u);

    cada_rover_permille_to_pwm(-1000, 1000, &pwm);
    assert(pwm.drv_in1_duty == 0u && pwm.drv_in2_duty == 1023u);
    assert(pwm.str_in3_duty == 0u && pwm.str_in4_duty == 1023u);

    assert(cada_rover_tilt_deg_to_pulse_us(0) == 1500u);
    assert(cada_rover_tilt_deg_to_pulse_us(-45) == 1000u);
    assert(cada_rover_tilt_deg_to_pulse_us(45) == 2000u);

    /* Verify Core-1 ISR overcurrent latch forces immediate 0 PWM + FAULT_LOCKOUT */
    cada_rover_runtime_t rt;
    cada_rover_runtime_init(&rt, 0u);
    cada_rover_latch_overcurrent_isr(&rt);

    cada_board_sensors_t sens;
    memset(&sens, 0, sizeof(sens));
    sens.now_ms = 5u;
    sens.ina226_ok = true;
    sens.vsys_mv = 3850u;
    sens.isys_ma = 840;

    cada_telem_frame_t tlm;
    cada_rover_core1_step(&rt, &sens, &tlm);
    assert(rt.fsm.state == CADA_STATE_FAULT_LOCKOUT);
    assert((tlm.fault_flags & CADA_FAULT_OVERCURRENT) != 0u);
    assert(rt.last_pwm.drv_in1_duty == 0u && rt.last_pwm.drv_in2_duty == 0u);

    /* Verify ESP32-CAM 4-byte UART2 stream resynchronizer against line noise & false sync bytes */
    uint8_t uart_wire[4];
    cada_cam_uart_encode(CADA_CAM_MODE_DOCK_MARKER, 14u, uart_wire);
    cada_cam_uart_cmd_t cmd;
    assert(cada_cam_uart_decode(uart_wire, &cmd));
    assert(cmd.mode == CADA_CAM_MODE_DOCK_MARKER && cmd.jpeg_quality == 14u);

    const uint8_t noisy_stream[9] = {
        0xFFu, 0xCAu, 0x09u, 0x11u, 0x22u, /* junk + corrupted 0xCA frame */
        uart_wire[0], uart_wire[1], uart_wire[2], uart_wire[3]
    };
    cada_cam_uart_parser_t parser;
    cada_cam_uart_parser_init(&parser);
    unsigned decoded_count = 0u;
    for (size_t i = 0u; i < sizeof(noisy_stream); ++i) {
        if (cada_cam_uart_stream_feed(&parser, noisy_stream[i], &cmd)) {
            decoded_count++;
        }
    }
    assert(decoded_count == 1u && cmd.mode == CADA_CAM_MODE_DOCK_MARKER && cmd.jpeg_quality == 14u);

    /* Verify 0xCB marker report stream resynchronizer */
    const cada_cam_marker_report_t rpt_in = {
        .marker_visible = true,
        .visual_hazard = false,
        .marker_err_permille = -230
    };
    uint8_t rpt_wire[4];
    cada_cam_marker_encode(&rpt_in, rpt_wire);
    cada_cam_uart_parser_init(&parser);
    cada_cam_marker_report_t rpt_out;
    assert(!cada_cam_marker_stream_feed(&parser, 0x55u, &rpt_out));
    assert(!cada_cam_marker_stream_feed(&parser, 0xCBu, &rpt_out));
    assert(!cada_cam_marker_stream_feed(&parser, 0xFFu, &rpt_out));
    assert(!cada_cam_marker_stream_feed(&parser, 0x00u, &rpt_out));
    assert(!cada_cam_marker_stream_feed(&parser, rpt_wire[0], &rpt_out));
    assert(!cada_cam_marker_stream_feed(&parser, rpt_wire[1], &rpt_out));
    assert(!cada_cam_marker_stream_feed(&parser, rpt_wire[2], &rpt_out));
    assert(cada_cam_marker_stream_feed(&parser, rpt_wire[3], &rpt_out));
    assert(rpt_out.marker_visible && !rpt_out.visual_hazard && rpt_out.marker_err_permille == -230);

    uint8_t img[64 * 48];
    memset(img, 210u, sizeof(img));
    for (uint16_t y = 24u; y < 44u; ++y) {
        for (uint16_t x = 44u; x <= 52u; ++x) {
            img[y * 64u + x] = 20u;
        }
    }
    int16_t err_pm = 0;
    assert(cada_cam_detect_dock_marker_luma(img, 64u, 48u, 50u, &err_pm));
    assert(err_pm > 400 && err_pm < 600);
}

static void test_rear_lights(void) {
    cada_fsm_t fsm;
    cada_rear_lights_t l;
    cada_fsm_init(&fsm, 0u);

    fsm.state = CADA_STATE_DISARMED;
    cada_rover_rear_lights(&fsm, 0u, &l);
    assert(l.tail_permille == 0u && !l.reverse && !l.turn_left && !l.turn_right);

    fsm.cmd_flags = CADA_CMD_FLAG_HEADLIGHT;
    fsm.state = CADA_STATE_RUNNING;
    fsm.applied_throttle_milli = -300000;
    fsm.applied_steer_permille = -500;
    cada_rover_rear_lights(&fsm, 0u, &l);
    assert(l.tail_permille == 300u && l.reverse && l.turn_left && !l.turn_right);
    cada_rover_rear_lights(&fsm, 400u, &l);
    assert(!l.turn_left);

    fsm.state = CADA_STATE_RAMP_DOWN;
    cada_rover_rear_lights(&fsm, 0u, &l);
    assert(l.tail_permille == 1000u);

    fsm.state = CADA_STATE_FAULT_LOCKOUT;
    cada_rover_rear_lights(&fsm, 0u, &l);
    assert(l.tail_permille == 1000u && !l.reverse && l.turn_left && l.turn_right);
}

int main(void) {
    test_i2c_drivers();
    test_ssd1306_chunked_render();
    test_int8_surface_ml_golden_vectors();
    test_guard_coincidence_and_servo_blanking();
    test_inductive_docking_lifecycle();
    test_rover_runtime_and_cam_protocol();
    test_rear_lights();
    printf("All onboard C11 module & ESP32 scaffold tests passed (Flash weights = %zu bytes).\n",
           cada_surface_model_flash_bytes());
    return 0;
}
