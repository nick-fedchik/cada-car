#ifndef CADA_FSM_H
#define CADA_FSM_H

#include "cada_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    CADA_VSYS_ARM_MIN_MV        = 3300u, /* >= 3.30 V required for INIT->DISARMED and DISARMED->ARMED */
    CADA_VSYS_CUTOFF_MV         = 3150u, /* < 3.15 V cutoff threshold */
    CADA_VSYS_DEBOUNCE_MS       = 100u,  /* > 100 ms undervoltage triggers FAULT_LOCKOUT */
    CADA_OC_THRESHOLD_MA        = 800,   /* >= 0.80 A shunt overcurrent threshold */
    CADA_OC_INRUSH_MS           = 200u,  /* motor start allowance: trips only when held > 200 ms */
    /* INA_ALERT limit. R100 shunt full scale is ~0.82 A, so it never asserts with this shunt */
    CADA_OC_HW_ALERT_MA         = 1000u,
    CADA_RAMP_UP_SLEW_PER_S     = 2500,  /* 250 %/s = 2500 permille/s (400 ms 0->100%, 240 ms 0->60%) */
    CADA_RAMP_DOWN_SLEW_PER_S   = 5000,  /* 500 %/s = 5000 permille/s (200 ms 100%->0%) */
    CADA_MIN_OBSTACLE_MM        = 180u,  /* VL53L0X admission barrier distance */
    CADA_OPERATOR_HOLDOFF_MS    = 1000u, /* Operator preempts autopilot/docking for 1000 ms */
    CADA_STEER_PULSE_MS         = 220u,  /* Full power pulse on steer change before hold limit */
    CADA_STEER_HOLD_PERMILLE    = 750,   /* Clamped end-stop hold duty (75%) for F130 spring */
    CADA_SENSOR_RING_CAPACITY   = 64u    /* Static window for onboard C sensor ring buffer */
};

typedef struct {
    uint32_t now_ms;
    bool     ina226_ok;
    bool     oled_ok;
    bool     ina_alert_low;    /* Active-low GPIO34 hardware comparator interrupt flag */
    uint16_t vsys_mv;
    int16_t  isys_ma;
    int8_t   rssi_dbm;
    uint16_t range_front_mm;
    uint16_t range_rear_mm;
    uint32_t wheel_pulses;
    int16_t  temp_deci_c;
    int16_t  accel_mg[3];      /* LSM6DS3 linear acceleration [x, y, z] in mg */
    int16_t  gyro_mdps[3];     /* LSM6DS3 angular rate [x, y, z] in mdps */
    bool     rcwl_motion;      /* RCWL-0516 microwave Doppler trigger */
    bool     pir_motion;       /* SR-505 passive IR trigger */
} cada_board_sensors_t;

typedef struct {
    uint32_t timestamp_ms;
    int16_t  accel_mg[3];
    int16_t  gyro_mdps[3];
    int16_t  isys_ma;
    uint16_t vsys_mv;
    uint16_t wheel_delta;
} cada_sensor_sample_t;

typedef struct {
    cada_sensor_sample_t samples[CADA_SENSOR_RING_CAPACITY];
    uint16_t             head;
    uint16_t             count;
    uint32_t             last_wheel_pulses;
} cada_sensor_ring_t;

typedef struct {
    cada_state_t         state;
    cada_intent_source_t active_source;
    uint16_t             fault_flags;
    uint16_t             status_flags;
    uint16_t             proto_err_count;

    bool                 has_valid_rx;
    bool                 has_operator_rx;
    bool                 has_src_seq[CADA_SOURCE_COUNT];
    bool                 last_ina_alert_low;
    uint32_t             last_rx_ms;
    uint32_t             last_src_seq[CADA_SOURCE_COUNT];
    uint32_t             last_operator_rx_ms;
    uint32_t             last_step_ms;
    uint32_t             last_client_ms;
    uint32_t             telem_seq;

    uint32_t             undervolt_accum_ms;
    uint32_t             overcurrent_accum_ms;
    uint32_t             steer_active_ms;
    int16_t              last_steer_sign;

    int32_t              target_throttle_milli;  /* scaled x1000 of permille for exact sub-ms slew */
    int32_t              applied_throttle_milli;
    int16_t              target_steer_permille;
    int16_t              applied_steer_permille;
    int8_t               cam_tilt_deg;
    uint8_t              cmd_flags;
    cada_surface_t       surface_class;

    uint16_t             obstacle_limit_mm;
    cada_sensor_ring_t   ring;
} cada_fsm_t;

void cada_fsm_init(cada_fsm_t *fsm, uint32_t now_ms);

/* Immediate hardware ISR hook (e.g., GPIO34 falling edge in IRAM_ATTR): forces 0/0 & FAULT_LOCKOUT */
void cada_fsm_trigger_overcurrent_isr(cada_fsm_t *fsm);

/* Process raw UDP datagram; invalid CRC/size increments proto_err_count without altering FSM state */
bool cada_fsm_on_udp_packet(cada_fsm_t *fsm, const uint8_t *wire, size_t len, uint32_t now_ms);

/* Advance deterministic safety gate & ramp laws at monotonic time now_ms */
void cada_fsm_step(cada_fsm_t *fsm, const cada_board_sensors_t *sensors);

/* Snapshot current FSM & sensor state into wire-ready telemetry struct */
void cada_fsm_fill_telemetry(
    cada_fsm_t *fsm,
    const cada_board_sensors_t *sensors,
    cada_telem_frame_t *out_tlm
);

#ifdef __cplusplus
}
#endif

#endif /* CADA_FSM_H */
