#ifndef CADA_ROVER_RUNTIME_H
#define CADA_ROVER_RUNTIME_H

#include "board_pins.h"
#include "cada_docking.h"
#include "cada_fsm.h"
#include "cada_guard.h"
#include "cada_i2c_drivers.h"
#include "cada_proto.h"
#include "cada_surface_ml.h"
#include "cam_protocol.h"

#ifdef __cplusplus
#include <atomic>
typedef std::atomic<bool> cada_atomic_bool_t;
extern "C" {
#else
#include <stdatomic.h>
typedef atomic_bool cada_atomic_bool_t;
#endif

#include <stdint.h>

typedef struct {
    uint16_t drv_in1_duty; /* 0..1023 on GPIO25 */
    uint16_t drv_in2_duty; /* 0..1023 on GPIO26 */
    uint16_t str_in3_duty; /* 0..1023 on GPIO27 */
    uint16_t str_in4_duty; /* 0..1023 on GPIO33 */
} cada_pwm_outputs_t;

typedef struct {
    uint16_t tail_permille; /* 0 off, 300 marker, 1000 stop */
    bool     reverse;
    bool     turn_left;
    bool     turn_right;
} cada_rear_lights_t;

typedef struct {
    cada_fsm_t               fsm;
    cada_ina226_cfg_t        ina_cfg;
    cada_guard_t             guard;
    cada_dock_ctrl_t         dock;
    cada_surface_tracker_t   surf_trk;
    cada_cam_marker_report_t cam_rpt;
    int16_t                  temp_deci_c;
    cada_cam_mode_t          desired_cam_mode;
    uint16_t                 servo_pulse_us;
    cada_atomic_bool_t       isr_overcurrent_latched;
    cada_pwm_outputs_t       last_pwm;
} cada_rover_runtime_t;

void cada_rover_permille_to_pwm(int16_t throttle_pm,
                                int16_t steer_pm,
                                cada_pwm_outputs_t *out);

void cada_rover_rear_lights(const cada_fsm_t *fsm, uint32_t now_ms, cada_rear_lights_t *out);

uint16_t cada_rover_tilt_deg_to_pulse_us(int8_t tilt_deg);

void cada_rover_runtime_init(cada_rover_runtime_t *rt, uint32_t now_ms);

void cada_rover_latch_overcurrent_isr(cada_rover_runtime_t *rt);

void cada_rover_core1_step(cada_rover_runtime_t *rt,
                           const cada_board_sensors_t *sensors,
                           cada_telem_frame_t *out_tlm);

#ifdef __cplusplus
}
#endif

#endif /* CADA_ROVER_RUNTIME_H */
