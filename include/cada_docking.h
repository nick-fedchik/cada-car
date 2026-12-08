#ifndef CADA_DOCKING_H
#define CADA_DOCKING_H

#include "cada_proto.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    CADA_DOCK_TRIGGER_MV        = 3350u, /* Return-to-dock threshold (50 mV margin above 3.30 V arm floor) */
    CADA_DOCK_SATURATION_MV     = 4400u, /* Full-charge voltage shelf (4.40 V) */
    CADA_DOCK_HARD_CAP_MV       = 4450u, /* Upper voltage ceiling (4.45 V) */
    CADA_DOCK_MAX_TEMP_DECI_C   = 420,   /* +42.0 degC thermal cutoff via HDC1080 */
    CADA_DOCK_MAX_CHARGE_MS     = 14400000u, /* 4 hours safety timeout */
    CADA_DOCK_MIN_CHG_MA        = -30,   /* INA226 negative current entry into coil field */
    CADA_DOCK_COIL_DROP_MA      = 25,    /* Drop from peak |I_chg| indicating coil overshoot */
    CADA_DOCK_MICROSTEP_MS      = 90u,   /* ~3-5 mm pulse duration at low creep throttle */
    CADA_DOCK_SETTLE_MS         = 160u,  /* Shunt current settle window with H-bridge at 0 */
    CADA_DOCK_UNDOCK_PULSES     = 12u,   /* ~8-10 cm reverse roll-off to break Qi coupling */
    CADA_DOCK_GIMBAL_DOWN_DEG   = -25    /* SG-90 downward pitch to view floor marker */
};

typedef enum {
    CADA_DOCK_IDLE          = 0u,
    CADA_DOCK_SEARCH_MARKER = 1u,
    CADA_DOCK_APPROACH      = 2u,
    CADA_DOCK_ALIGN_FORWARD = 3u,
    CADA_DOCK_ALIGN_SETTLE  = 4u,
    CADA_DOCK_ALIGN_BACKOFF = 5u,
    CADA_DOCK_CHARGING      = 6u,
    CADA_DOCK_UNDOCKING     = 7u,
    CADA_DOCK_COMPLETE      = 8u,
    CADA_DOCK_ABORTED       = 9u
} cada_dock_phase_t;

typedef enum {
    CADA_DOCK_DONE_NONE        = 0u,
    CADA_DOCK_DONE_FULL_VOLT   = 1u,
    CADA_DOCK_DONE_NEG_DV      = 2u,
    CADA_DOCK_DONE_THERMAL     = 3u,
    CADA_DOCK_DONE_TIMEOUT     = 4u,
    CADA_DOCK_DONE_COIL_LOST   = 5u
} cada_dock_done_reason_t;

typedef struct {
    uint32_t     now_ms;
    cada_state_t fsm_state;          /* Current cada_fsm state so motion phases arm cleanly */
    bool         auto_dock_enabled;
    bool         visual_hazard;      /* Pet or obstacle detected -> immediate zero motion */
    bool         marker_visible;
    int16_t      marker_err_permille;/* -1000 (left) .. +1000 (right) */
    uint16_t     range_front_mm;
    uint16_t     range_rear_mm;
    uint16_t     vsys_mv;
    int16_t      isys_ma;            /* < 0 means charging current into 3S Ni-MH */
    int16_t      temp_deci_c;        /* 0.1 degC from HDC1080 */
    uint32_t     wheel_pulses;
} cada_dock_inputs_t;

typedef struct {
    cada_dock_phase_t       phase;
    cada_dock_done_reason_t done_reason;
    uint32_t                seq;
    uint32_t                phase_enter_ms;
    uint32_t                charge_start_ms;
    uint32_t                last_dv_check_ms;
    uint32_t                coil_lost_since_ms;
    uint16_t                peak_vsys_mv;
    int16_t                 best_charge_ma; /* Most negative INA226 current (e.g., -365 mA) */
    uint8_t                 microstep_count;
    bool                    backing_to_peak;
    bool                    coil_loss_active;
    bool                    arm_hb_primed;
    uint32_t                undock_start_pulses;
} cada_dock_ctrl_t;

void cada_dock_init(cada_dock_ctrl_t *d, uint32_t now_ms);

/* Step inductive docking & 3S Ni-MH charging state machine.
   Emits a CADA_SRC_DOCKING command frame intended to pass through cada_fsm.c safety gate.
   Returns true when docking controller actively claims CADA_SRC_DOCKING intent. */
bool cada_dock_step(cada_dock_ctrl_t *d,
                    const cada_dock_inputs_t *in,
                    cada_cmd_frame_t *out_cmd);

#ifdef __cplusplus
}
#endif

#endif /* CADA_DOCKING_H */
