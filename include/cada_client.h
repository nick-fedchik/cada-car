#ifndef CADA_CLIENT_H
#define CADA_CLIENT_H

#include "cada_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    CADA_OSC_HISTORY_CAP = 1024u
};

typedef struct {
    float time_s;
    float vsys_v;
    float isys_ma;
    float throttle_pct;
    float steer_pct;
    float rssi_dbm;
} cada_osc_sample_t;

typedef struct {
    const char          *host;
    uint16_t             port;
    uint32_t             heartbeat_ms;
    cada_intent_source_t source;
    const char          *csv_log_path;
} cada_client_config_t;

typedef struct {
    bool               connected;
    bool               has_telem;
    cada_telem_frame_t last_telem;
    uint32_t           tx_packets;
    uint32_t           rx_packets;
    uint32_t           rx_crc_errors;
    float              last_rtt_ms;
    float              avg_rtt_ms;
    float              last_tx_dt_ms;
    float              max_tx_dt_ms;
} cada_client_snapshot_t;

typedef struct cada_client cada_client_t;

cada_client_t *cada_client_create(const cada_client_config_t *cfg);
bool           cada_client_start(cada_client_t *cli);
void           cada_client_stop(cada_client_t *cli);
void           cada_client_destroy(cada_client_t *cli);

void cada_client_set_source(cada_client_t *cli, cada_intent_source_t source);

void cada_client_set_drive(
    cada_client_t *cli,
    int16_t throttle_permille,
    int16_t steer_permille,
    int8_t cam_tilt_deg,
    uint8_t flags
);

bool cada_client_send_action(
    cada_client_t *cli,
    cada_action_t action,
    int16_t throttle_permille,
    int16_t steer_permille
);

bool   cada_client_set_csv_log(cada_client_t *cli, const char *csv_path);
bool   cada_client_is_logging(cada_client_t *cli);
void   cada_client_get_snapshot(cada_client_t *cli, cada_client_snapshot_t *out_snap);
size_t cada_client_copy_history(cada_client_t *cli, cada_osc_sample_t *out_samples, size_t max_count);

#ifdef __cplusplus
}
#endif

#endif /* CADA_CLIENT_H */
