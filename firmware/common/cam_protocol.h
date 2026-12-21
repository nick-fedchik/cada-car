#ifndef CADA_CAM_PROTOCOL_H
#define CADA_CAM_PROTOCOL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    CADA_CAM_UART_CMD_SYNC = 0xCAu, /* Rover -> ESP32-CAM 4-byte command */
    CADA_CAM_UART_RPT_SYNC = 0xCBu  /* ESP32-CAM -> Rover 4-byte marker/hazard report */
};

typedef enum {
    CADA_CAM_MODE_SLEEP       = 0u,
    CADA_CAM_MODE_STREAM_VGA  = 1u,
    CADA_CAM_MODE_DOCK_MARKER = 2u
} cada_cam_mode_t;

typedef struct {
    cada_cam_mode_t mode;
    uint8_t         jpeg_quality;
} cada_cam_uart_cmd_t;

typedef struct {
    bool    marker_visible;
    bool    visual_hazard;
    int16_t marker_err_permille; /* Quantized in 10-permille steps [-1000..+1000] */
} cada_cam_marker_report_t;

typedef struct {
    uint8_t buf[4];
    uint8_t idx;
} cada_cam_uart_parser_t;

static inline void cada_cam_uart_parser_init(cada_cam_uart_parser_t *p) {
    if (p != NULL) {
        p->idx = 0u;
    }
}

static inline void cada_cam_uart_encode(cada_cam_mode_t mode,
                                        uint8_t jpeg_quality,
                                        uint8_t out_frame[4]) {
    if (out_frame == NULL) {
        return;
    }
    const uint8_t q = (jpeg_quality < 10u) ? 10u : ((jpeg_quality > 63u) ? 63u : jpeg_quality);
    out_frame[0] = CADA_CAM_UART_CMD_SYNC;
    out_frame[1] = (uint8_t)mode;
    out_frame[2] = q;
    out_frame[3] = (uint8_t)(out_frame[0] ^ out_frame[1] ^ out_frame[2] ^ 0x5Au);
}

static inline bool cada_cam_uart_decode(const uint8_t frame[4], cada_cam_uart_cmd_t *out) {
    if (frame == NULL || out == NULL) {
        return false;
    }
    if (frame[0] != CADA_CAM_UART_CMD_SYNC || frame[1] > (uint8_t)CADA_CAM_MODE_DOCK_MARKER) {
        return false;
    }
    const uint8_t expected = (uint8_t)(frame[0] ^ frame[1] ^ frame[2] ^ 0x5Au);
    if (frame[3] != expected || frame[2] < 10u || frame[2] > 63u) {
        return false;
    }
    out->mode = (cada_cam_mode_t)frame[1];
    out->jpeg_quality = frame[2];
    return true;
}

/* Byte-by-byte stream resynchronizer tolerant to UART line noise / framing drops */
static inline bool cada_cam_uart_stream_feed(cada_cam_uart_parser_t *p,
                                             uint8_t byte,
                                             cada_cam_uart_cmd_t *out) {
    if (p == NULL || out == NULL) {
        return false;
    }
    if (p->idx == 0u) {
        if (byte == CADA_CAM_UART_CMD_SYNC) {
            p->buf[0] = byte;
            p->idx = 1u;
        }
        return false;
    }
    p->buf[p->idx++] = byte;
    if (p->idx < 4u) {
        return false;
    }
    if (cada_cam_uart_decode(p->buf, out)) {
        p->idx = 0u;
        return true;
    }
    /* Slide window in case a fresh 0xCA sync byte appeared inside the rejected 4-byte window */
    uint8_t shift = 1u;
    while (shift < 4u && p->buf[shift] != CADA_CAM_UART_CMD_SYNC) {
        shift++;
    }
    const uint8_t rem = (uint8_t)(4u - shift);
    for (uint8_t i = 0u; i < rem; ++i) {
        p->buf[i] = p->buf[shift + i];
    }
    p->idx = rem;
    return false;
}

static inline void cada_cam_marker_encode(const cada_cam_marker_report_t *rpt,
                                          uint8_t out_frame[4]) {
    if (rpt == NULL || out_frame == NULL) {
        return;
    }
    int32_t c = (int32_t)rpt->marker_err_permille / 10;
    if (c < -100) {
        c = -100;
    } else if (c > 100) {
        c = 100;
    }
    out_frame[0] = CADA_CAM_UART_RPT_SYNC;
    out_frame[1] = (uint8_t)((rpt->marker_visible ? 0x01u : 0x00u) |
                             (rpt->visual_hazard ? 0x02u : 0x00u));
    out_frame[2] = (uint8_t)(int8_t)c;
    out_frame[3] = (uint8_t)(out_frame[0] ^ out_frame[1] ^ out_frame[2] ^ 0xA5u);
}

static inline bool cada_cam_marker_stream_feed(cada_cam_uart_parser_t *p,
                                               uint8_t byte,
                                               cada_cam_marker_report_t *out) {
    if (p == NULL || out == NULL) {
        return false;
    }
    if (p->idx == 0u) {
        if (byte == CADA_CAM_UART_RPT_SYNC) {
            p->buf[0] = byte;
            p->idx = 1u;
        }
        return false;
    }
    p->buf[p->idx++] = byte;
    if (p->idx < 4u) {
        return false;
    }
    const uint8_t expected = (uint8_t)(p->buf[0] ^ p->buf[1] ^ p->buf[2] ^ 0xA5u);
    const int8_t err_c = (int8_t)p->buf[2];
    if (p->buf[0] == CADA_CAM_UART_RPT_SYNC && p->buf[3] == expected &&
        (p->buf[1] & 0xFCu) == 0u && err_c >= -100 && err_c <= 100) {
        out->marker_visible = (p->buf[1] & 0x01u) != 0u;
        out->visual_hazard = (p->buf[1] & 0x02u) != 0u;
        out->marker_err_permille = (int16_t)err_c * 10;
        p->idx = 0u;
        return true;
    }
    uint8_t shift = 1u;
    while (shift < 4u && p->buf[shift] != CADA_CAM_UART_RPT_SYNC) {
        shift++;
    }
    const uint8_t rem = (uint8_t)(4u - shift);
    for (uint8_t i = 0u; i < rem; ++i) {
        p->buf[i] = p->buf[shift + i];
    }
    p->idx = rem;
    return false;
}

bool cada_cam_detect_dock_marker_luma(const uint8_t *luma,
                                      uint16_t width,
                                      uint16_t height,
                                      uint8_t dark_thresh,
                                      int16_t *out_err_permille);

#ifdef __cplusplus
}
#endif

#endif /* CADA_CAM_PROTOCOL_H */
