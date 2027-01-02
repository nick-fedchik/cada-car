#include "rover_runtime.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/*
 * Dual-core ESP32-DOWD-V3 control logic (ADR-004, ADR-007):
 *   - Core 0 (PRO_CPU): Wi-Fi stack, lwIP UDP :4210 command/telemetry socket, OTA rollback confirmation
 *   - Core 1 (APP_CPU): Deterministic 200 Hz (5 ms) safety loop subscribed to 300 ms TWDT,
 *                       400 kHz I2C bus polling, rear lights, 20 kHz 10-bit LEDC H-bridge PWM
 *   - IRAM_ATTR GPIO34 ISR: Immediate hardware-comparator cutoff on INA226 ALE falling edge (<= 10 ms)
 */

typedef struct {
    uint8_t  wire[CADA_CMD_FRAME_SIZE];
    uint32_t rx_ms;
} cada_rx_cmd_slot_t;

/* Map signed [-1000..+1000] permille into non-overlapping MX1508 complementary H-bridge duties (0..1023).
   Shoot-through invariant: IN1 and IN2 are NEVER simultaneously non-zero. */
void cada_rover_permille_to_pwm(int16_t throttle_pm,
                                int16_t steer_pm,
                                cada_pwm_outputs_t *out) {
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));

    if (throttle_pm > 0) {
        const uint32_t mag = (throttle_pm > 1000) ? 1000u : (uint32_t)throttle_pm;
        out->drv_in1_duty = (uint16_t)((mag * CADA_LEDC_DUTY_MAX + 500u) / 1000u);
    } else if (throttle_pm < 0) {
        const int32_t neg = (throttle_pm < -1000) ? 1000 : -(int32_t)throttle_pm;
        out->drv_in2_duty = (uint16_t)(((uint32_t)neg * CADA_LEDC_DUTY_MAX + 500u) / 1000u);
    }

    if (steer_pm < 0) {
        const int32_t left = (steer_pm < -1000) ? 1000 : -(int32_t)steer_pm;
        out->str_in3_duty = (uint16_t)(((uint32_t)left * CADA_LEDC_DUTY_MAX + 500u) / 1000u);
    } else if (steer_pm > 0) {
        const uint32_t right = (steer_pm > 1000) ? 1000u : (uint32_t)steer_pm;
        out->str_in4_duty = (uint16_t)((right * CADA_LEDC_DUTY_MAX + 500u) / 1000u);
    }
}

void cada_rover_rear_lights(const cada_fsm_t *fsm, uint32_t now_ms, cada_rear_lights_t *out) {
    if (fsm == NULL || out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    const bool blink = (now_ms % 700u) < 350u;

    if (fsm->state == CADA_STATE_FAULT_LOCKOUT) {
        out->tail_permille = 1000u;
        out->turn_left = blink;
        out->turn_right = blink;
        return;
    }
    if (fsm->state == CADA_STATE_RAMP_DOWN) {
        out->tail_permille = 1000u;
    } else if ((fsm->cmd_flags & CADA_CMD_FLAG_HEADLIGHT) != 0u) {
        out->tail_permille = 300u;
    }
    out->reverse = fsm->applied_throttle_milli < 0;
    out->turn_left = blink && fsm->applied_steer_permille < 0;
    out->turn_right = blink && fsm->applied_steer_permille > 0;
}

uint16_t cada_rover_tilt_deg_to_pulse_us(int8_t tilt_deg) {
    int32_t clamped = (int32_t)tilt_deg;
    if (clamped < -45) {
        clamped = -45;
    } else if (clamped > 45) {
        clamped = 45;
    }
    /* SG-90 50 Hz servo: 1500 us neutral, +/-500 us over +/-45 deg -> [1000..2000] us */
    return (uint16_t)(1500 + (clamped * 500) / 45);
}

void cada_rover_runtime_init(cada_rover_runtime_t *rt, uint32_t now_ms) {
    if (rt == NULL) {
        return;
    }
    memset(rt, 0, sizeof(*rt));
    cada_fsm_init(&rt->fsm, now_ms);
    cada_guard_init(&rt->guard, now_ms);
    cada_dock_init(&rt->dock, now_ms);
    cada_surface_tracker_init(&rt->surf_trk);
    rt->temp_deci_c = 250;
    rt->desired_cam_mode = CADA_CAM_MODE_STREAM_VGA;
    rt->servo_pulse_us = 1500u;
    atomic_init(&rt->isr_overcurrent_latched, false);
    rt->ina_cfg.i2c_addr = CADA_I2C_ADDR_INA226;
    rt->ina_cfg.shunt_mohm = 100u;
    rt->ina_cfg.current_lsb_ua = 100u;
    rt->ina_cfg.alert_limit_ma = (uint16_t)CADA_OC_HW_ALERT_MA;
}

void cada_rover_latch_overcurrent_isr(cada_rover_runtime_t *rt) {
    if (rt != NULL) {
        atomic_store_explicit(&rt->isr_overcurrent_latched, true, memory_order_release);
    }
}

/* Core-1 deterministic control step (shared between ESP-IDF task and host verification tests) */
void cada_rover_core1_step(cada_rover_runtime_t *rt,
                           const cada_board_sensors_t *sensors,
                           cada_telem_frame_t *out_tlm) {
    if (rt == NULL || sensors == NULL) {
        return;
    }

    if (atomic_exchange(&rt->isr_overcurrent_latched, false) || sensors->ina_alert_low) {
        cada_fsm_trigger_overcurrent_isr(&rt->fsm);
    }

    /* Autonomous inductive docking generator (Stakeholder Idea; guarded by FSM):
       Feeds validated command frames through cada_fsm_on_udp_packet so all safety invariants hold. */
    const bool auto_dock_req = (rt->fsm.cmd_flags & CADA_CMD_FLAG_AUTO_DOCK) != 0u;
    if (auto_dock_req || rt->dock.phase != CADA_DOCK_IDLE) {
        const cada_dock_inputs_t dock_in = {
            .now_ms              = sensors->now_ms,
            .fsm_state           = rt->fsm.state,
            .auto_dock_enabled   = auto_dock_req,
            .visual_hazard       = rt->cam_rpt.visual_hazard,
            .marker_visible      = rt->cam_rpt.marker_visible,
            .marker_err_permille = rt->cam_rpt.marker_err_permille,
            .range_front_mm      = sensors->range_front_mm,
            .range_rear_mm       = sensors->range_rear_mm,
            .vsys_mv             = sensors->vsys_mv,
            .isys_ma             = sensors->isys_ma,
            .temp_deci_c         = rt->temp_deci_c,
            .wheel_pulses        = sensors->wheel_pulses
        };
        cada_cmd_frame_t dock_cmd;
        if (cada_dock_step(&rt->dock, &dock_in, &dock_cmd)) {
            /* Preserve operator flag bits on synthetic docking frame when still enabled */
            if (auto_dock_req) {
                dock_cmd.flags |= CADA_CMD_FLAG_AUTO_DOCK;
            }
            uint8_t dock_wire[CADA_CMD_FRAME_SIZE];
            cada_cmd_encode(&dock_cmd, dock_wire);
            (void)cada_fsm_on_udp_packet(&rt->fsm, dock_wire, sizeof(dock_wire), sensors->now_ms);
        }
    }
    rt->fsm.obstacle_limit_mm = (rt->dock.phase == CADA_DOCK_APPROACH ||
                                 rt->dock.phase == CADA_DOCK_ALIGN_FORWARD)
                                    ? 55u
                                    : (uint16_t)CADA_MIN_OBSTACLE_MM;

    /* Pre-FSM INT8 surface & slip inference (advisory cap only, never bypasses safety FSM) */
    cada_surface_ml_result_t ml_res;
    const int16_t cur_thr_pm = (int16_t)(rt->fsm.applied_throttle_milli / 1000);
    if (cada_surface_classify_ring(&rt->fsm.ring, cur_thr_pm, &ml_res)) {
        const int16_t req_pm = (int16_t)(rt->fsm.target_throttle_milli / 1000);
        const int16_t capped_pm = cada_surface_apply_traction_cap(
            &rt->surf_trk, ml_res.predicted_surface, req_pm);
        rt->fsm.target_throttle_milli = (int32_t)capped_pm * 1000;
        rt->fsm.surface_class = rt->surf_trk.stable_surface;
    }

    cada_fsm_step(&rt->fsm, sensors);

    /* Silent pet-safe guard coincidence logic (active only when DISARMED & stationary) */
    uint16_t latest_wd = 0u;
    if (rt->fsm.ring.count > 0u) {
        const uint16_t idx = (uint16_t)((rt->fsm.ring.head + CADA_SENSOR_RING_CAPACITY - 1u) %
                                        CADA_SENSOR_RING_CAPACITY);
        latest_wd = rt->fsm.ring.samples[idx].wheel_delta;
    }
    const bool guard_en = (rt->fsm.cmd_flags & CADA_CMD_FLAG_GUARD) != 0u;
    cada_guard_step(&rt->guard,
                    sensors->now_ms,
                    guard_en,
                    rt->fsm.state,
                    latest_wd,
                    rt->fsm.cam_tilt_deg,
                    sensors->rcwl_motion,
                    sensors->pir_motion);
    if (rt->guard.alert_active) {
        rt->fsm.status_flags |= CADA_STATUS_GUARD_ALERT;
    } else {
        rt->fsm.status_flags &= (uint16_t)~CADA_STATUS_GUARD_ALERT;
    }

    if (auto_dock_req) {
        rt->desired_cam_mode = CADA_CAM_MODE_DOCK_MARKER;
    } else if (guard_en && !rt->guard.cam_awake) {
        rt->desired_cam_mode = CADA_CAM_MODE_SLEEP;
    } else {
        rt->desired_cam_mode = CADA_CAM_MODE_STREAM_VGA;
    }
    rt->servo_pulse_us = cada_rover_tilt_deg_to_pulse_us(rt->fsm.cam_tilt_deg);

    if (rt->fsm.state == CADA_STATE_FAULT_LOCKOUT ||
        rt->fsm.state == CADA_STATE_DISARMED ||
        rt->fsm.state == CADA_STATE_INIT) {
        memset(&rt->last_pwm, 0, sizeof(rt->last_pwm));
    } else {
        cada_rover_permille_to_pwm(
            (int16_t)(rt->fsm.applied_throttle_milli / 1000),
            rt->fsm.applied_steer_permille,
            &rt->last_pwm);
    }

    if (out_tlm != NULL) {
        cada_fsm_fill_telemetry(&rt->fsm, sensors, out_tlm);
    }
}

#ifdef ESP_PLATFORM
#include "driver/gpio.h"
#include "driver/i2c.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_rom_sys.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "nvs_flash.h"

static const char *TAG = "cada_rover";
static cada_rover_runtime_t g_rover;
static QueueHandle_t g_cmd_queue;
static QueueHandle_t g_tlm_mailbox;
static portMUX_TYPE g_ledc_mux = portMUX_INITIALIZER_UNLOCKED;

IRAM_ATTR static void apply_ledc_zero_locked(void) {
    for (int ch = 0; ch < 4; ++ch) {
        ledc_set_duty(LEDC_HIGH_SPEED_MODE, (ledc_channel_t)ch, 0u);
        ledc_update_duty(LEDC_HIGH_SPEED_MODE, (ledc_channel_t)ch);
    }
}

IRAM_ATTR static void ina_alert_gpio34_isr(void *arg) {
    cada_rover_runtime_t *rt = (cada_rover_runtime_t *)arg;
    atomic_store_explicit(&rt->isr_overcurrent_latched, true, memory_order_release);
    portENTER_CRITICAL_ISR(&g_ledc_mux);
    apply_ledc_zero_locked();
    portEXIT_CRITICAL_ISR(&g_ledc_mux);
}

static void apply_ledc_pwm(const cada_pwm_outputs_t *pwm) {
    const uint32_t duties[4] = {
        pwm->drv_in1_duty, pwm->drv_in2_duty, pwm->str_in3_duty, pwm->str_in4_duty
    };
    portENTER_CRITICAL(&g_ledc_mux);
    if (atomic_load_explicit(&g_rover.isr_overcurrent_latched, memory_order_acquire) ||
        g_rover.fsm.state == CADA_STATE_FAULT_LOCKOUT) {
        apply_ledc_zero_locked();
    } else {
        for (int ch = 0; ch < 4; ++ch) {
            ledc_set_duty(LEDC_HIGH_SPEED_MODE, (ledc_channel_t)ch, duties[ch]);
            ledc_update_duty(LEDC_HIGH_SPEED_MODE, (ledc_channel_t)ch);
        }
    }
    portEXIT_CRITICAL(&g_ledc_mux);
}

static void apply_rear_lights(const cada_rear_lights_t *l) {
    (void)ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0,
                        ((uint32_t)l->tail_permille * CADA_LEDC_DUTY_MAX + 500u) / 1000u);
    (void)ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    gpio_set_level((gpio_num_t)CADA_PIN_REVERSE, l->reverse ? 1 : 0);
    gpio_set_level((gpio_num_t)CADA_PIN_TURN_RL, l->turn_left ? 1 : 0);
    gpio_set_level((gpio_num_t)CADA_PIN_TURN_RR, l->turn_right ? 1 : 0);
}

static bool esp_i2c_write(void *ctx, uint8_t dev_addr, const uint8_t *data, size_t len) {
    (void)ctx;
    return i2c_master_write_to_device(I2C_NUM_0, dev_addr, data, len, pdMS_TO_TICKS(4)) == ESP_OK;
}

static bool esp_i2c_write_read(void *ctx, uint8_t dev_addr,
                               const uint8_t *tx, size_t tx_len,
                               uint8_t *rx, size_t rx_len) {
    (void)ctx;
    return i2c_master_write_read_device(I2C_NUM_0, dev_addr, tx, tx_len,
                                        rx, rx_len, pdMS_TO_TICKS(4)) == ESP_OK;
}

static void esp_set_xshut(void *ctx, uint8_t idx, bool high) {
    (void)ctx;
    if (idx == 1u) {
        gpio_set_level((gpio_num_t)CADA_PIN_XSHUT_REAR, high ? 1 : 0);
    }
}

static void esp_delay_us(void *ctx, uint32_t us) {
    (void)ctx;
    esp_rom_delay_us(us);
}

static void init_i2c0_master(void) {
    const i2c_config_t icfg = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = CADA_PIN_I2C_SDA,
        .scl_io_num = CADA_PIN_I2C_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = CADA_I2C_FREQ_HZ
    };
    ESP_ERROR_CHECK(i2c_param_config(I2C_NUM_0, &icfg));
    ESP_ERROR_CHECK(i2c_driver_install(I2C_NUM_0, I2C_MODE_MASTER, 0, 0, 0));
}

/* 9-clock SCL recovery if a slave holds SDA low across a brownout/reset */
static void esp_recover_scl_9clocks(void *ctx) {
    (void)ctx;
    (void)i2c_driver_delete(I2C_NUM_0);
    gpio_set_direction((gpio_num_t)CADA_PIN_I2C_SDA, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_direction((gpio_num_t)CADA_PIN_I2C_SCL, GPIO_MODE_INPUT_OUTPUT_OD);
    gpio_set_level((gpio_num_t)CADA_PIN_I2C_SDA, 1);
    for (int i = 0; i < 9; ++i) {
        gpio_set_level((gpio_num_t)CADA_PIN_I2C_SCL, 0);
        esp_rom_delay_us(5u);
        gpio_set_level((gpio_num_t)CADA_PIN_I2C_SCL, 1);
        esp_rom_delay_us(5u);
    }
    /* Generate STOP condition */
    gpio_set_level((gpio_num_t)CADA_PIN_I2C_SDA, 0);
    esp_rom_delay_us(5u);
    gpio_set_level((gpio_num_t)CADA_PIN_I2C_SCL, 1);
    esp_rom_delay_us(5u);
    gpio_set_level((gpio_num_t)CADA_PIN_I2C_SDA, 1);
    esp_rom_delay_us(5u);
    init_i2c0_master();
}

static uint16_t poll_vl53l0x_range_mm(const cada_i2c_bus_t *bus, uint8_t addr) {
    /* Read VL53L0X result range register (0x14 + 10..11) and re-trigger single-shot (0x00 = 0x01) */
    const uint8_t reg_res = 0x1Eu;
    uint8_t rx[2] = {0u, 0u};
    uint16_t mm = CADA_RANGE_UNAVAILABLE;
    if (bus->write_read(bus->ctx, addr, &reg_res, 1u, rx, sizeof(rx))) {
        const uint16_t raw = (uint16_t)(((uint16_t)rx[0] << 8u) | rx[1]);
        if (raw >= 20u && raw <= 2000u) {
            mm = raw;
        }
    }
    const uint8_t trig[2] = {0x00u, 0x01u};
    (void)bus->write_bytes(bus->ctx, addr, trig, sizeof(trig));
    return mm;
}

static void core1_realtime_task(void *arg) {
    (void)arg;
    esp_task_wdt_add(NULL);

    const cada_i2c_bus_t bus = {
        .ctx = NULL,
        .write_bytes = esp_i2c_write,
        .write_read = esp_i2c_write_read,
        .set_xshut = esp_set_xshut,
        .recover_scl_9clocks = esp_recover_scl_9clocks,
        .delay_us = esp_delay_us
    };

    const bool ina_ok = cada_ina226_init(&bus, &g_rover.ina_cfg);
    const bool vl53_ok = cada_vl53l0x_assign_rear_address(&bus, CADA_I2C_ADDR_VL53L0X_REAR);
    bool oled_ok = cada_ssd1306_init(&bus);
    uint8_t oled_fails = 0u;
    char oled_lines[4][22] = {{0}};

    /* Boot-time bus inventory for wiring checks over the USB console */
    ESP_LOGI(TAG, "I2C idle levels: SDA %d, SCL %d (both must be 1)",
             gpio_get_level((gpio_num_t)CADA_PIN_I2C_SDA),
             gpio_get_level((gpio_num_t)CADA_PIN_I2C_SCL));
    for (uint8_t addr = 0x08u; addr < 0x78u; ++addr) {
        const uint8_t zero = 0x00u;
        const esp_err_t err = i2c_master_write_to_device(I2C_NUM_0, addr, &zero, 1u,
                                                         pdMS_TO_TICKS(4));
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "I2C device at 0x%02X", addr);
        } else if (err == ESP_ERR_TIMEOUT) {
            /* A stuck bus would otherwise outlast the 300 ms task watchdog */
            ESP_LOGE(TAG, "I2C bus stuck, scan stopped at 0x%02X", addr);
            break;
        }
    }
    ESP_LOGI(TAG, "INA226 %d, rear ToF %d, OLED %d", ina_ok, vl53_ok, oled_ok);

    cada_cam_uart_parser_t cam_parser;
    cada_cam_uart_parser_init(&cam_parser);
    cada_cam_mode_t sent_cam_mode = (cada_cam_mode_t)0xFFu;
    uint16_t cached_rear_mm = CADA_RANGE_UNAVAILABLE;
    bool hdc_triggered = false;
    uint32_t slow_poll_tick = 0u;

    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000LL);

        cada_rx_cmd_slot_t rx_slot;
        while (xQueueReceive(g_cmd_queue, &rx_slot, 0) == pdTRUE) {
            (void)cada_fsm_on_udp_packet(
                &g_rover.fsm, rx_slot.wire, CADA_CMD_FRAME_SIZE, rx_slot.rx_ms);
        }

        /* v2.0 has no charging coil, wheel sensor or front range on this bus: docking would drive blind */
        g_rover.fsm.cmd_flags &= (uint8_t)~CADA_CMD_FLAG_AUTO_DOCK;

        /* Drain non-blocking 4-byte marker/hazard reports from ESP32-CAM over UART2 */
        uint8_t uart_rx[16];
        const int un = uart_read_bytes(UART_NUM_2, uart_rx, sizeof(uart_rx), 0);
        for (int i = 0; i < un; ++i) {
            (void)cada_cam_marker_stream_feed(&cam_parser, uart_rx[i], &g_rover.cam_rpt);
        }

        cada_board_sensors_t sens;
        memset(&sens, 0, sizeof(sens));
        sens.now_ms = now_ms;
        sens.ina_alert_low = (gpio_get_level((gpio_num_t)CADA_PIN_INA_ALERT) == 0);
        sens.rcwl_motion = (gpio_get_level((gpio_num_t)CADA_PIN_RCWL_OUT) != 0);

        cada_ina226_sample_t ina_s;
        if (ina_ok && cada_ina226_read(&bus, &g_rover.ina_cfg, &ina_s)) {
            sens.ina226_ok = true;
            sens.vsys_mv = ina_s.vsys_mv;
            sens.isys_ma = ina_s.isys_ma;
            if (ina_s.alert_latched) {
                sens.ina_alert_low = true;
            }
        }

        /* Decimate slower I2C sensors across 5 ms ticks to keep loop WCET < 2 ms */
        slow_poll_tick++;
        if (vl53_ok && (slow_poll_tick % 10u) == 0u) { /* 20 Hz ToF polling */
            cached_rear_mm = poll_vl53l0x_range_mm(&bus, CADA_I2C_ADDR_VL53L0X_REAR);
        }
        /* 2 Hz HDC1080 battery temperature check; skipped when INA226 occupies 0x40 */
        if (g_rover.ina_cfg.i2c_addr != CADA_I2C_ADDR_HDC1080 && (slow_poll_tick % 100u) == 0u) {
            if (!hdc_triggered) {
                const uint8_t trig_t = 0x00u;
                hdc_triggered = esp_i2c_write(NULL, CADA_I2C_ADDR_HDC1080, &trig_t, 1u);
            } else {
                uint8_t trx[2] = {0u, 0u};
                if (i2c_master_read_from_device(I2C_NUM_0, CADA_I2C_ADDR_HDC1080,
                                                trx, sizeof(trx), pdMS_TO_TICKS(3)) == ESP_OK) {
                    const uint16_t raw_t = (uint16_t)(((uint16_t)trx[0] << 8u) | trx[1]);
                    g_rover.temp_deci_c = cada_hdc1080_raw_to_deci_c(raw_t);
                }
                hdc_triggered = false;
            }
        }
        sens.range_front_mm = CADA_RANGE_UNAVAILABLE; /* TODO(SW-11): range frames from ESP32-CAM */
        sens.range_rear_mm = cached_rear_mm;
        sens.oled_ok = oled_ok;

        cada_telem_frame_t tlm;
        cada_rover_core1_step(&g_rover, &sens, &tlm);
        apply_ledc_pwm(&g_rover.last_pwm);

        /* One OLED chunk every 25 ms, offset from the ToF tick: full screen in 400 ms */
        if (oled_ok && (slow_poll_tick % 5u) == 3u) {
            const uint8_t chunk = (uint8_t)((slow_poll_tick / 5u) % CADA_SSD1306_CHUNKS);
            if (chunk == 0u) {
                cada_ssd1306_format_status(oled_lines, tlm.fsm_state, tlm.fault_flags,
                                           tlm.vsys_mv, tlm.isys_ma, tlm.rssi_dbm);
            }
            /* Give up on a lost panel; re-init is too slow for this loop, so it needs a reset */
            oled_fails = cada_ssd1306_write_chunk(&bus, (const char (*)[22])oled_lines, chunk)
                             ? 0u : (uint8_t)(oled_fails + 1u);
            oled_ok = oled_fails < 3u;
        }
        cada_rear_lights_t lights;
        cada_rover_rear_lights(&g_rover.fsm, now_ms, &lights);
        apply_rear_lights(&lights);

        if (g_rover.desired_cam_mode != sent_cam_mode) {
            uint8_t cam_wire[4];
            cada_cam_uart_encode(g_rover.desired_cam_mode, 14u, cam_wire);
            (void)uart_write_bytes(UART_NUM_2, cam_wire, sizeof(cam_wire));
            sent_cam_mode = g_rover.desired_cam_mode;
        }

        xQueueOverwrite(g_tlm_mailbox, &tlm);
        esp_task_wdt_reset();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(5));
    }
}

static void core0_udp_task(void *arg) {
    (void)arg;
    const int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        ESP_LOGE(TAG, "UDP socket creation failed");
        vTaskDelete(NULL);
        return;
    }

    struct sockaddr_in bind_addr;
    memset(&bind_addr, 0, sizeof(bind_addr));
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_port = htons(CADA_DEFAULT_UDP_PORT);
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    (void)bind(sock, (struct sockaddr *)&bind_addr, sizeof(bind_addr));

    for (;;) {
        struct sockaddr_in peer_addr;
        socklen_t peer_len = sizeof(peer_addr);
        cada_rx_cmd_slot_t slot;
        const int n = recvfrom(sock, slot.wire, sizeof(slot.wire), 0,
                               (struct sockaddr *)&peer_addr, &peer_len);
        if (n == (int)CADA_CMD_FRAME_SIZE) {
            slot.rx_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
            (void)xQueueSend(g_cmd_queue, &slot, 0);

            cada_telem_frame_t tlm;
            if (xQueuePeek(g_tlm_mailbox, &tlm, 0) == pdTRUE) {
                uint8_t out_wire[CADA_TELEM_FRAME_SIZE];
                cada_telem_encode(&tlm, out_wire);
                (void)sendto(sock, out_wire, sizeof(out_wire), 0,
                             (const struct sockaddr *)&peer_addr, peer_len);
            }
        }
    }
}

static void init_peripherals_and_wifi(void) {
    /* 1. Digital sensor inputs */
    const gpio_config_t in_io = {
        .pin_bit_mask = (1ULL << CADA_PIN_RCWL_OUT) | (1ULL << CADA_PIN_IMU_INT1),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&in_io));

    /* 2. Digital outputs, all low at start: rear XSHUT, reverse and turn lights, buzzer */
    const uint64_t out_mask = (1ULL << CADA_PIN_XSHUT_REAR) | (1ULL << CADA_PIN_REVERSE) |
                              (1ULL << CADA_PIN_TURN_RL) | (1ULL << CADA_PIN_TURN_RR) |
                              (1ULL << CADA_PIN_BUZZER);
    const gpio_config_t out_io = {
        .pin_bit_mask = out_mask,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&out_io));
    for (int pin = 0; pin < 34; ++pin) {
        if ((out_mask >> pin) & 1ULL) {
            gpio_set_level((gpio_num_t)pin, 0);
        }
    }

    /* 3. I2C0 master @ 400 kHz on GPIO21/22 */
    init_i2c0_master();

    /* 4. Tail/stop light PWM on GPIO5 */
    const ledc_timer_config_t tail_tmr = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_1,
        .freq_hz = 1000u,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&tail_tmr));
    const ledc_channel_config_t tail_ch = {
        .gpio_num = CADA_PIN_TAIL_STOP,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_1,
        .duty = 0u,
        .hpoint = 0
    };
    ESP_ERROR_CHECK(ledc_channel_config(&tail_ch));

    /* 5. UART2 @ 115200 8N1 on GPIO17 (TX) / GPIO16 (RX) to ESP32-CAM via R9/R10 = 330 Ohm on FB1 */
    const uart_config_t uart_cfg = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_2, 256, 256, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_2, &uart_cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_2, CADA_PIN_CAM_UART_TX, CADA_PIN_CAM_UART_RX,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    /* 6. Core-0 lwIP & Wi-Fi: WPA2-PSK access point only, never an open one (CSR-01) */
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    (void)esp_netif_create_default_wifi_sta();
    (void)esp_netif_create_default_wifi_ap();
    wifi_init_config_t winit = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&winit));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_FLASH));
    wifi_config_t ap_cfg = {0};
    const size_t pass_len = strlen(CONFIG_CADA_WIFI_AP_PASSWORD);
    if (strlen(CONFIG_CADA_WIFI_AP_SSID) > 0u &&
        pass_len >= 12u && pass_len < sizeof(ap_cfg.ap.password)) {
        strlcpy((char *)ap_cfg.ap.ssid, CONFIG_CADA_WIFI_AP_SSID, sizeof(ap_cfg.ap.ssid));
        memcpy(ap_cfg.ap.password, CONFIG_CADA_WIFI_AP_PASSWORD, pass_len);
        ap_cfg.ap.channel = 1u;
        ap_cfg.ap.max_connection = 4u;
        ap_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
        ap_cfg.ap.pairwise_cipher = WIFI_CIPHER_TYPE_CCMP;
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &ap_cfg));
    } else {
        ESP_LOGE("cada_wifi", "AP disabled: set an SSID and a 12..63 character password in idf.py menuconfig");
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    }
    ESP_ERROR_CHECK(esp_wifi_start());
}

void app_main(void) {
    esp_err_t nvs_rc = nvs_flash_init();
    if (nvs_rc == ESP_ERR_NVS_NO_FREE_PAGES || nvs_rc == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_rc = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_rc);

    const esp_task_wdt_config_t wdt_cfg = {
        .timeout_ms = CADA_TWDT_TIMEOUT_MS,
        .idle_core_mask = (1u << 0),
        .trigger_panic = true
    };
    esp_err_t wdt_rc = esp_task_wdt_reconfigure(&wdt_cfg);
    if (wdt_rc == ESP_ERR_INVALID_STATE) {
        wdt_rc = esp_task_wdt_init(&wdt_cfg);
    }
    ESP_ERROR_CHECK(wdt_rc);

    const uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
    cada_rover_runtime_init(&g_rover, now_ms);

    /* Configure 20 kHz 10-bit LEDC PWM channels, initialized strictly to 0 duty */
    const ledc_timer_config_t tmr = {
        .speed_mode = LEDC_HIGH_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = CADA_LEDC_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&tmr));

    /* Both pin pairs are swapped to match the motors as plugged into J2 and J3:
       IN2 moves the car forward, IN3 steers right. */
    const int pwm_pins[4] = {
        CADA_PIN_DRV_IN2, CADA_PIN_DRV_IN1, CADA_PIN_STR_IN4, CADA_PIN_STR_IN3
    };
    for (int ch = 0; ch < 4; ++ch) {
        const ledc_channel_config_t ch_cfg = {
            .gpio_num = pwm_pins[ch],
            .speed_mode = LEDC_HIGH_SPEED_MODE,
            .channel = (ledc_channel_t)ch,
            .timer_sel = LEDC_TIMER_0,
            .duty = 0u,
            .hpoint = 0
        };
        ESP_ERROR_CHECK(ledc_channel_config(&ch_cfg));
    }

    init_peripherals_and_wifi();

    /* Configure GPIO34 active-low INA_ALERT hardware interrupt in IRAM */
    const gpio_config_t alert_io = {
        .pin_bit_mask = (1ULL << CADA_PIN_INA_ALERT),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE, /* GPIO34 uses external 10 kOhm R3 to +3V3 */
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE
    };
    ESP_ERROR_CHECK(gpio_config(&alert_io));
    ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_IRAM));
    ESP_ERROR_CHECK(gpio_isr_handler_add((gpio_num_t)CADA_PIN_INA_ALERT,
                                         ina_alert_gpio34_isr, &g_rover));

    g_cmd_queue = xQueueCreate(8, sizeof(cada_rx_cmd_slot_t));
    g_tlm_mailbox = xQueueCreate(1, sizeof(cada_telem_frame_t));

    /* Confirm OTA image validity once hardware safety peripherals are armed */
    (void)esp_ota_mark_app_valid_cancel_rollback();

    xTaskCreatePinnedToCore(core1_realtime_task, "cada_core1_rt", 4096, NULL,
                            configMAX_PRIORITIES - 2, NULL, 1);
    xTaskCreatePinnedToCore(core0_udp_task, "cada_core0_udp", 4096, NULL,
                            5, NULL, 0);
}
#endif /* ESP_PLATFORM */
