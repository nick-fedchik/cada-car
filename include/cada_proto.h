#ifndef CADA_PROTO_H
#define CADA_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    CADA_PROTO_VERSION       = 1u,
    CADA_CMD_MAGIC           = 0x4344u, /* 'D','C' in little-endian */
    CADA_TELEM_MAGIC         = 0x4354u, /* 'T','C' in little-endian */
    CADA_MSG_CMD             = 0x01u,
    CADA_MSG_TELEM           = 0x02u,
    CADA_CMD_FRAME_SIZE      = 24u,
    CADA_TELEM_FRAME_SIZE    = 48u,
    CADA_DEFAULT_UDP_PORT    = 4210u,
    CADA_DEFAULT_SIM_PORT    = 4211u,
    CADA_DEFAULT_MJPEG_PORT  = 8081u,
    CADA_HEARTBEAT_PERIOD_MS = 100u,
    CADA_DRIVE_TTL_MS        = 250u,
    CADA_DEADMAN_TIMEOUT_MS  = 300u,
    CADA_PWM_PERMILLE_MAX    = 1000,
    CADA_SOURCE_COUNT        = 3u,
    CADA_RANGE_UNAVAILABLE   = 0xFFFFu
};

typedef enum {
    CADA_ACT_HEARTBEAT   = 0u,
    CADA_ACT_ARM         = 1u,
    CADA_ACT_DISARM      = 2u,
    CADA_ACT_START       = 3u,
    CADA_ACT_STOP        = 4u,
    CADA_ACT_ESTOP       = 5u,
    CADA_ACT_CLEAR_FAULT = 6u
} cada_action_t;

typedef enum {
    CADA_SRC_OPERATOR  = 0u,
    CADA_SRC_AUTOPILOT = 1u,
    CADA_SRC_DOCKING   = 2u
} cada_intent_source_t;

typedef enum {
    CADA_STATE_INIT          = 0u,
    CADA_STATE_DISARMED      = 1u,
    CADA_STATE_ARMED         = 2u,
    CADA_STATE_RAMP_UP       = 3u,
    CADA_STATE_RUNNING       = 4u,
    CADA_STATE_RAMP_DOWN     = 5u,
    CADA_STATE_FAULT_LOCKOUT = 6u
} cada_state_t;

enum {
    CADA_FAULT_NONE        = 0u,
    CADA_FAULT_ESTOP       = (1u << 0),
    CADA_FAULT_DEADMAN     = (1u << 1),
    CADA_FAULT_OVERCURRENT = (1u << 2),
    CADA_FAULT_UNDERVOLT   = (1u << 3),
    CADA_FAULT_I2C_INA     = (1u << 4)
};

enum {
    CADA_CMD_FLAG_HEADLIGHT = (1u << 0),
    CADA_CMD_FLAG_GUARD     = (1u << 1),
    CADA_CMD_FLAG_AUTO_DOCK = (1u << 2)
};

enum {
    CADA_STATUS_INA_OK         = (1u << 0),
    CADA_STATUS_OLED_OK        = (1u << 1),
    CADA_STATUS_GUARD_ALERT    = (1u << 2),
    CADA_STATUS_CHARGING       = (1u << 3),
    CADA_STATUS_BARRIER_FRONT  = (1u << 4),
    CADA_STATUS_BARRIER_REAR   = (1u << 5),
    CADA_STATUS_STEER_HOLD_LIM = (1u << 6)
};

typedef enum {
    CADA_SURF_UNKNOWN  = 0u,
    CADA_SURF_TILE     = 1u,
    CADA_SURF_LAMINATE = 2u,
    CADA_SURF_CARPET   = 3u,
    CADA_SURF_SLIP     = 4u
} cada_surface_t;

typedef struct {
    uint16_t magic;
    uint8_t  version;
    uint8_t  msg_type;
    uint32_t seq;
    uint32_t client_ms;
    uint8_t  action;
    uint8_t  source;
    int16_t  throttle_permille;
    int16_t  steer_permille;
    int8_t   cam_tilt_deg;
    uint8_t  flags;
    uint16_t reserved;
    uint16_t crc16;
} cada_cmd_frame_t;

typedef struct {
    uint16_t magic;
    uint8_t  version;
    uint8_t  msg_type;
    uint32_t seq;
    uint32_t uptime_ms;
    uint32_t echo_client_ms;
    uint8_t  fsm_state;
    uint8_t  active_source;
    uint16_t fault_flags;
    int16_t  applied_throttle_permille;
    int16_t  applied_steer_permille;
    uint16_t vsys_mv;
    int16_t  isys_ma;
    int8_t   rssi_dbm;
    uint8_t  surface_class;
    uint16_t proto_err_count;
    uint16_t range_front_mm;
    uint16_t range_rear_mm;
    uint32_t wheel_pulses;
    int16_t  temp_deci_c;
    uint16_t status_flags;
    uint16_t reserved;
    uint16_t crc16;
} cada_telem_frame_t;

#if defined(__cplusplus)
static_assert(sizeof(cada_cmd_frame_t) == CADA_CMD_FRAME_SIZE, "cada_cmd_frame_t must be 24 bytes");
static_assert(sizeof(cada_telem_frame_t) == CADA_TELEM_FRAME_SIZE, "cada_telem_frame_t must be 48 bytes");
#else
_Static_assert(sizeof(cada_cmd_frame_t) == CADA_CMD_FRAME_SIZE, "cada_cmd_frame_t must be 24 bytes");
_Static_assert(sizeof(cada_telem_frame_t) == CADA_TELEM_FRAME_SIZE, "cada_telem_frame_t must be 48 bytes");
#endif

/* CRC-16/CCITT-FALSE: poly=0x1021, init=0xFFFF, refin=false, refout=false, xorout=0x0000 */
static inline uint16_t cada_crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8u);
        for (unsigned bit = 0; bit < 8u; ++bit) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((uint16_t)(crc << 1u) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1u);
            }
        }
    }
    return crc;
}

static inline void cada_put_u16_le(uint8_t *dst, uint16_t v) {
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8u) & 0xFFu);
}

static inline void cada_put_u32_le(uint8_t *dst, uint32_t v) {
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8u) & 0xFFu);
    dst[2] = (uint8_t)((v >> 16u) & 0xFFu);
    dst[3] = (uint8_t)((v >> 24u) & 0xFFu);
}

static inline uint16_t cada_get_u16_le(const uint8_t *src) {
    return (uint16_t)((uint16_t)src[0] | ((uint16_t)src[1] << 8u));
}

static inline uint32_t cada_get_u32_le(const uint8_t *src) {
    return (uint32_t)src[0] |
           ((uint32_t)src[1] << 8u) |
           ((uint32_t)src[2] << 16u) |
           ((uint32_t)src[3] << 24u);
}

static inline void cada_cmd_encode(cada_cmd_frame_t *cmd, uint8_t out_wire[CADA_CMD_FRAME_SIZE]) {
    cmd->magic = CADA_CMD_MAGIC;
    cmd->version = CADA_PROTO_VERSION;
    cmd->msg_type = CADA_MSG_CMD;
    cmd->reserved = 0u;

    cada_put_u16_le(&out_wire[0], cmd->magic);
    out_wire[2] = cmd->version;
    out_wire[3] = cmd->msg_type;
    cada_put_u32_le(&out_wire[4], cmd->seq);
    cada_put_u32_le(&out_wire[8], cmd->client_ms);
    out_wire[12] = cmd->action;
    out_wire[13] = cmd->source;
    cada_put_u16_le(&out_wire[14], (uint16_t)cmd->throttle_permille);
    cada_put_u16_le(&out_wire[16], (uint16_t)cmd->steer_permille);
    out_wire[18] = (uint8_t)cmd->cam_tilt_deg;
    out_wire[19] = cmd->flags;
    cada_put_u16_le(&out_wire[20], cmd->reserved);

    cmd->crc16 = cada_crc16_ccitt(out_wire, CADA_CMD_FRAME_SIZE - 2u);
    cada_put_u16_le(&out_wire[22], cmd->crc16);
}

static inline bool cada_cmd_decode(const uint8_t *wire, size_t len, cada_cmd_frame_t *out_cmd) {
    if (wire == NULL || out_cmd == NULL || len != CADA_CMD_FRAME_SIZE) {
        return false;
    }
    const uint16_t magic = cada_get_u16_le(&wire[0]);
    if (magic != CADA_CMD_MAGIC || wire[2] != CADA_PROTO_VERSION || wire[3] != CADA_MSG_CMD) {
        return false;
    }
    const uint16_t expected_crc = cada_crc16_ccitt(wire, CADA_CMD_FRAME_SIZE - 2u);
    const uint16_t actual_crc = cada_get_u16_le(&wire[22]);
    if (expected_crc != actual_crc) {
        return false;
    }
    if (wire[12] > (uint8_t)CADA_ACT_CLEAR_FAULT || wire[13] > (uint8_t)CADA_SRC_DOCKING) {
        return false;
    }

    out_cmd->magic = magic;
    out_cmd->version = wire[2];
    out_cmd->msg_type = wire[3];
    out_cmd->seq = cada_get_u32_le(&wire[4]);
    out_cmd->client_ms = cada_get_u32_le(&wire[8]);
    out_cmd->action = wire[12];
    out_cmd->source = wire[13];
    out_cmd->throttle_permille = (int16_t)cada_get_u16_le(&wire[14]);
    out_cmd->steer_permille = (int16_t)cada_get_u16_le(&wire[16]);
    out_cmd->cam_tilt_deg = (int8_t)wire[18];
    out_cmd->flags = wire[19];
    out_cmd->reserved = cada_get_u16_le(&wire[20]);
    out_cmd->crc16 = actual_crc;
    return true;
}

static inline void cada_telem_encode(cada_telem_frame_t *tlm, uint8_t out_wire[CADA_TELEM_FRAME_SIZE]) {
    tlm->magic = CADA_TELEM_MAGIC;
    tlm->version = CADA_PROTO_VERSION;
    tlm->msg_type = CADA_MSG_TELEM;
    tlm->reserved = 0u;

    cada_put_u16_le(&out_wire[0], tlm->magic);
    out_wire[2] = tlm->version;
    out_wire[3] = tlm->msg_type;
    cada_put_u32_le(&out_wire[4], tlm->seq);
    cada_put_u32_le(&out_wire[8], tlm->uptime_ms);
    cada_put_u32_le(&out_wire[12], tlm->echo_client_ms);
    out_wire[16] = tlm->fsm_state;
    out_wire[17] = tlm->active_source;
    cada_put_u16_le(&out_wire[18], tlm->fault_flags);
    cada_put_u16_le(&out_wire[20], (uint16_t)tlm->applied_throttle_permille);
    cada_put_u16_le(&out_wire[22], (uint16_t)tlm->applied_steer_permille);
    cada_put_u16_le(&out_wire[24], tlm->vsys_mv);
    cada_put_u16_le(&out_wire[26], (uint16_t)tlm->isys_ma);
    out_wire[28] = (uint8_t)tlm->rssi_dbm;
    out_wire[29] = tlm->surface_class;
    cada_put_u16_le(&out_wire[30], tlm->proto_err_count);
    cada_put_u16_le(&out_wire[32], tlm->range_front_mm);
    cada_put_u16_le(&out_wire[34], tlm->range_rear_mm);
    cada_put_u32_le(&out_wire[36], tlm->wheel_pulses);
    cada_put_u16_le(&out_wire[40], (uint16_t)tlm->temp_deci_c);
    cada_put_u16_le(&out_wire[42], tlm->status_flags);
    cada_put_u16_le(&out_wire[44], tlm->reserved);

    tlm->crc16 = cada_crc16_ccitt(out_wire, CADA_TELEM_FRAME_SIZE - 2u);
    cada_put_u16_le(&out_wire[46], tlm->crc16);
}

static inline bool cada_telem_decode(const uint8_t *wire, size_t len, cada_telem_frame_t *out_tlm) {
    if (wire == NULL || out_tlm == NULL || len != CADA_TELEM_FRAME_SIZE) {
        return false;
    }
    const uint16_t magic = cada_get_u16_le(&wire[0]);
    if (magic != CADA_TELEM_MAGIC || wire[2] != CADA_PROTO_VERSION || wire[3] != CADA_MSG_TELEM) {
        return false;
    }
    if (wire[16] > (uint8_t)CADA_STATE_FAULT_LOCKOUT || wire[17] > (uint8_t)CADA_SRC_DOCKING) {
        return false;
    }
    const uint16_t expected_crc = cada_crc16_ccitt(wire, CADA_TELEM_FRAME_SIZE - 2u);
    const uint16_t actual_crc = cada_get_u16_le(&wire[46]);
    if (expected_crc != actual_crc) {
        return false;
    }

    out_tlm->magic = magic;
    out_tlm->version = wire[2];
    out_tlm->msg_type = wire[3];
    out_tlm->seq = cada_get_u32_le(&wire[4]);
    out_tlm->uptime_ms = cada_get_u32_le(&wire[8]);
    out_tlm->echo_client_ms = cada_get_u32_le(&wire[12]);
    out_tlm->fsm_state = wire[16];
    out_tlm->active_source = wire[17];
    out_tlm->fault_flags = cada_get_u16_le(&wire[18]);
    out_tlm->applied_throttle_permille = (int16_t)cada_get_u16_le(&wire[20]);
    out_tlm->applied_steer_permille = (int16_t)cada_get_u16_le(&wire[22]);
    out_tlm->vsys_mv = cada_get_u16_le(&wire[24]);
    out_tlm->isys_ma = (int16_t)cada_get_u16_le(&wire[26]);
    out_tlm->rssi_dbm = (int8_t)wire[28];
    out_tlm->surface_class = wire[29];
    out_tlm->proto_err_count = cada_get_u16_le(&wire[30]);
    out_tlm->range_front_mm = cada_get_u16_le(&wire[32]);
    out_tlm->range_rear_mm = cada_get_u16_le(&wire[34]);
    out_tlm->wheel_pulses = cada_get_u32_le(&wire[36]);
    out_tlm->temp_deci_c = (int16_t)cada_get_u16_le(&wire[40]);
    out_tlm->status_flags = cada_get_u16_le(&wire[42]);
    out_tlm->reserved = cada_get_u16_le(&wire[44]);
    out_tlm->crc16 = actual_crc;
    return true;
}

static inline const char *cada_state_name(cada_state_t st) {
    switch (st) {
        case CADA_STATE_INIT:          return "INIT";
        case CADA_STATE_DISARMED:      return "DISARMED";
        case CADA_STATE_ARMED:         return "ARMED";
        case CADA_STATE_RAMP_UP:       return "RAMP_UP";
        case CADA_STATE_RUNNING:       return "RUNNING";
        case CADA_STATE_RAMP_DOWN:     return "RAMP_DOWN";
        case CADA_STATE_FAULT_LOCKOUT: return "FAULT_LOCKOUT";
        default:                       return "UNKNOWN";
    }
}

static inline const char *cada_action_name(cada_action_t act) {
    switch (act) {
        case CADA_ACT_HEARTBEAT:   return "HEARTBEAT";
        case CADA_ACT_ARM:         return "ARM";
        case CADA_ACT_DISARM:      return "DISARM";
        case CADA_ACT_START:       return "START";
        case CADA_ACT_STOP:        return "STOP";
        case CADA_ACT_ESTOP:       return "ESTOP";
        case CADA_ACT_CLEAR_FAULT: return "CLEAR_FAULT";
        default:                   return "UNKNOWN";
    }
}

#ifdef __cplusplus
}
#endif

#endif /* CADA_PROTO_H */
