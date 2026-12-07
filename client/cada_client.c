#define _POSIX_C_SOURCE 200809L

#include "cada_client.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

struct cada_client {
    char                 host[64];
    uint16_t             port;
    uint32_t             heartbeat_ms;
    cada_intent_source_t source;

    int                  sock_fd;
    struct sockaddr_in   server_addr;

    pthread_t            thread;
    pthread_mutex_t      mu;
    pthread_mutex_t      csv_mu;
    bool                 running;
    bool                 thread_started;

    uint32_t             t0_ms;
    uint32_t             tx_seq;
    uint32_t             last_tx_ms;
    uint32_t             last_rx_ms;
    uint32_t             last_drive_ms;

    int16_t              throttle_permille;
    int16_t              steer_permille;
    int8_t               cam_tilt_deg;
    uint8_t              flags;

    cada_client_snapshot_t snap;
    cada_osc_sample_t      hist[CADA_OSC_HISTORY_CAP];
    size_t                 hist_head;
    size_t                 hist_count;

    FILE                  *csv_fp;
};

static uint64_t monotonic_ns(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static uint32_t rel_ms(const cada_client_t *cli) {
    return (uint32_t)(monotonic_ns() / 1000000ULL) - cli->t0_ms;
}

static void send_cmd_locked(
    cada_client_t *cli,
    cada_action_t action,
    int16_t thr,
    int16_t steer
) {
    const uint32_t now_ms = rel_ms(cli);
    if (cli->snap.tx_packets > 0u && action == CADA_ACT_HEARTBEAT) {
        const float dt = (float)(now_ms - cli->last_tx_ms);
        cli->snap.last_tx_dt_ms = dt;
        if (dt > cli->snap.max_tx_dt_ms) {
            cli->snap.max_tx_dt_ms = dt;
        }
    }
    cli->last_tx_ms = now_ms;

    cada_cmd_frame_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.seq = ++cli->tx_seq;
    cmd.client_ms = now_ms;
    cmd.action = (uint8_t)action;
    cmd.source = (uint8_t)cli->source;
    cmd.throttle_permille = thr;
    cmd.steer_permille = steer;
    cmd.cam_tilt_deg = cli->cam_tilt_deg;
    cmd.flags = cli->flags;

    uint8_t wire[CADA_CMD_FRAME_SIZE];
    cada_cmd_encode(&cmd, wire);
    (void)sendto(
        cli->sock_fd,
        wire,
        sizeof(wire),
        0,
        (const struct sockaddr *)&cli->server_addr,
        sizeof(cli->server_addr)
    );
    cli->snap.tx_packets++;
}

typedef struct {
    uint32_t now_ms;
    cada_telem_frame_t tlm;
} csv_pending_row_t;

static size_t drain_rx_locked(cada_client_t *cli, csv_pending_row_t *out_rows, size_t max_rows) {
    size_t row_count = 0u;
    uint8_t buf[256];
    ssize_t n = recv(cli->sock_fd, buf, sizeof(buf), 0);
    while (n > 0) {
        cada_telem_frame_t tlm;
        if (cada_telem_decode(buf, (size_t)n, &tlm)) {
            const uint32_t now_ms = rel_ms(cli);
            cli->last_rx_ms = now_ms;
            cli->snap.connected = true;
            cli->snap.has_telem = true;
            cli->snap.last_telem = tlm;
            cli->snap.rx_packets++;

            if (now_ms >= tlm.echo_client_ms) {
                const float rtt = (float)(now_ms - tlm.echo_client_ms);
                cli->snap.last_rtt_ms = rtt;
                if (cli->snap.rx_packets == 1u) {
                    cli->snap.avg_rtt_ms = rtt;
                } else {
                    cli->snap.avg_rtt_ms = 0.9f * cli->snap.avg_rtt_ms + 0.1f * rtt;
                }
            }

            cada_osc_sample_t *dst = &cli->hist[cli->hist_head];
            dst->time_s = (float)now_ms * 0.001f;
            dst->vsys_v = (float)tlm.vsys_mv * 0.001f;
            dst->isys_ma = (float)tlm.isys_ma;
            dst->throttle_pct = (float)tlm.applied_throttle_permille * 0.1f;
            dst->steer_pct = (float)tlm.applied_steer_permille * 0.1f;
            dst->rssi_dbm = (float)tlm.rssi_dbm;

            cli->hist_head = (cli->hist_head + 1u) % CADA_OSC_HISTORY_CAP;
            if (cli->hist_count < CADA_OSC_HISTORY_CAP) {
                cli->hist_count++;
            }

            if (row_count < max_rows) {
                out_rows[row_count].now_ms = now_ms;
                out_rows[row_count].tlm = tlm;
                row_count++;
            }
        } else {
            cli->snap.rx_crc_errors++;
        }
        n = recv(cli->sock_fd, buf, sizeof(buf), 0);
    }
    return row_count;
}

static void flush_csv_rows(cada_client_t *cli, const csv_pending_row_t *rows, size_t count) {
    if (count == 0u) {
        return;
    }
    pthread_mutex_lock(&cli->csv_mu);
    if (cli->csv_fp != NULL) {
        for (size_t i = 0u; i < count; ++i) {
            const cada_telem_frame_t *tlm = &rows[i].tlm;
            fprintf(
                cli->csv_fp,
                "%u,%u,%s,0x%04X,%d,%d,%u,%d,%d,%u,%u,%u,%d\n",
                rows[i].now_ms,
                tlm->seq,
                cada_state_name((cada_state_t)tlm->fsm_state),
                tlm->fault_flags,
                (int)tlm->applied_throttle_permille,
                (int)tlm->applied_steer_permille,
                (unsigned)tlm->vsys_mv,
                (int)tlm->isys_ma,
                (int)tlm->rssi_dbm,
                (unsigned)tlm->range_front_mm,
                (unsigned)tlm->range_rear_mm,
                tlm->wheel_pulses,
                (int)tlm->temp_deci_c
            );
        }
        fflush(cli->csv_fp);
    }
    pthread_mutex_unlock(&cli->csv_mu);
}

static void *client_loop(void *arg) {
    cada_client_t *cli = (cada_client_t *)arg;
    const uint64_t period_ns = (uint64_t)cli->heartbeat_ms * 1000000ULL;
    uint64_t next_tx_ns = monotonic_ns();

    while (true) {
        uint64_t now_ns = monotonic_ns();
        int sock_fd = -1;
        csv_pending_row_t csv_rows[16];
        size_t csv_count = 0u;

        pthread_mutex_lock(&cli->mu);
        if (!cli->running) {
            pthread_mutex_unlock(&cli->mu);
            break;
        }
        sock_fd = cli->sock_fd;

        csv_count = drain_rx_locked(cli, csv_rows, 16u);

        const uint32_t cur_ms = rel_ms(cli);
        /* UI/Control thread liveness watchdog: immediately zero & transmit if caller stalls > 250 ms */
        if ((cur_ms - cli->last_drive_ms) > CADA_DRIVE_TTL_MS) {
            const bool had_drive = (cli->throttle_permille != 0 || cli->steer_permille != 0);
            cli->throttle_permille = 0;
            cli->steer_permille = 0;
            if (had_drive) {
                send_cmd_locked(cli, CADA_ACT_HEARTBEAT, 0, 0);
            }
        }

        if (now_ns >= next_tx_ns) {
            send_cmd_locked(cli, CADA_ACT_HEARTBEAT, cli->throttle_permille, cli->steer_permille);
            next_tx_ns += period_ns;
            if (now_ns >= next_tx_ns) {
                next_tx_ns = now_ns + period_ns;
            }
        }

        if (cli->snap.has_telem && (cur_ms - cli->last_rx_ms) > 400u) {
            cli->snap.connected = false;
        }
        pthread_mutex_unlock(&cli->mu);

        flush_csv_rows(cli, csv_rows, csv_count);

        now_ns = monotonic_ns();
        int wait_ms = 0;
        if (next_tx_ns > now_ns) {
            uint64_t rem_ms = (next_tx_ns - now_ns + 999999ULL) / 1000000ULL;
            if (rem_ms > 20ULL) {
                rem_ms = 20ULL;
            }
            wait_ms = (int)rem_ms;
        }
        if (wait_ms > 0 && sock_fd >= 0) {
            struct pollfd pfd = {.fd = sock_fd, .events = POLLIN, .revents = 0};
            (void)poll(&pfd, 1u, wait_ms);
        }
    }
    return NULL;
}

cada_client_t *cada_client_create(const cada_client_config_t *cfg) {
    cada_client_t *cli = (cada_client_t *)calloc(1u, sizeof(*cli));
    if (cli == NULL) {
        return NULL;
    }
    const char *host = (cfg != NULL && cfg->host != NULL) ? cfg->host : "127.0.0.1";
    snprintf(cli->host, sizeof(cli->host), "%s", host);
    cli->port = (cfg != NULL && cfg->port != 0u) ? cfg->port : CADA_DEFAULT_UDP_PORT;
    cli->heartbeat_ms = (cfg != NULL && cfg->heartbeat_ms != 0u)
                            ? cfg->heartbeat_ms
                            : CADA_HEARTBEAT_PERIOD_MS;
    cli->source = (cfg != NULL) ? cfg->source : CADA_SRC_OPERATOR;
    cli->sock_fd = -1;
    cli->tx_seq = (uint32_t)(((monotonic_ns() / 1000ULL) ^ ((uint64_t)getpid() << 16)) & 0x3FFFFFFFULL);
    pthread_mutex_init(&cli->mu, NULL);
    pthread_mutex_init(&cli->csv_mu, NULL);

    if (cfg != NULL && cfg->csv_log_path != NULL && cfg->csv_log_path[0] != '\0') {
        (void)cada_client_set_csv_log(cli, cfg->csv_log_path);
    }
    return cli;
}

bool cada_client_start(cada_client_t *cli) {
    if (cli == NULL || cli->thread_started) {
        return false;
    }
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        return false;
    }
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) {
        (void)fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    }

    memset(&cli->server_addr, 0, sizeof(cli->server_addr));
    cli->server_addr.sin_family = AF_INET;
    cli->server_addr.sin_port = htons(cli->port);
    if (inet_pton(AF_INET, cli->host, &cli->server_addr.sin_addr) != 1) {
        close(fd);
        return false;
    }

    cli->sock_fd = fd;
    cli->t0_ms = (uint32_t)(monotonic_ns() / 1000000ULL);
    cli->running = true;

    if (pthread_create(&cli->thread, NULL, client_loop, cli) != 0) {
        cli->running = false;
        close(fd);
        cli->sock_fd = -1;
        return false;
    }
    cli->thread_started = true;
    return true;
}

void cada_client_stop(cada_client_t *cli) {
    if (cli == NULL || !cli->thread_started) {
        return;
    }
    pthread_mutex_lock(&cli->mu);
    cli->running = false;
    pthread_mutex_unlock(&cli->mu);

    (void)pthread_join(cli->thread, NULL);
    cli->thread_started = false;

    if (cli->sock_fd >= 0) {
        close(cli->sock_fd);
        cli->sock_fd = -1;
    }
}

void cada_client_destroy(cada_client_t *cli) {
    if (cli == NULL) {
        return;
    }
    cada_client_stop(cli);
    pthread_mutex_lock(&cli->csv_mu);
    if (cli->csv_fp != NULL) {
        fclose(cli->csv_fp);
        cli->csv_fp = NULL;
    }
    pthread_mutex_unlock(&cli->csv_mu);
    pthread_mutex_destroy(&cli->csv_mu);
    pthread_mutex_destroy(&cli->mu);
    free(cli);
}

void cada_client_set_source(cada_client_t *cli, cada_intent_source_t source) {
    if (cli == NULL) {
        return;
    }
    pthread_mutex_lock(&cli->mu);
    cli->source = source;
    pthread_mutex_unlock(&cli->mu);
}

void cada_client_set_drive(
    cada_client_t *cli,
    int16_t throttle_permille,
    int16_t steer_permille,
    int8_t cam_tilt_deg,
    uint8_t flags
) {
    if (cli == NULL) {
        return;
    }
    pthread_mutex_lock(&cli->mu);
    cli->throttle_permille = throttle_permille;
    cli->steer_permille = steer_permille;
    cli->cam_tilt_deg = cam_tilt_deg;
    cli->flags = flags;
    cli->last_drive_ms = rel_ms(cli);
    pthread_mutex_unlock(&cli->mu);
}

bool cada_client_send_action(
    cada_client_t *cli,
    cada_action_t action,
    int16_t throttle_permille,
    int16_t steer_permille
) {
    if (cli == NULL) {
        return false;
    }
    pthread_mutex_lock(&cli->mu);
    if (!cli->running || cli->sock_fd < 0) {
        pthread_mutex_unlock(&cli->mu);
        return false;
    }
    cli->throttle_permille = throttle_permille;
    cli->steer_permille = steer_permille;
    cli->last_drive_ms = rel_ms(cli);
    const int bursts = (action == CADA_ACT_ESTOP || action == CADA_ACT_DISARM) ? 3 : 1;
    for (int i = 0; i < bursts; ++i) {
        send_cmd_locked(cli, action, throttle_permille, steer_permille);
    }
    pthread_mutex_unlock(&cli->mu);
    return true;
}

bool cada_client_set_csv_log(cada_client_t *cli, const char *csv_path) {
    if (cli == NULL) {
        return false;
    }
    pthread_mutex_lock(&cli->csv_mu);
    if (cli->csv_fp != NULL) {
        fclose(cli->csv_fp);
        cli->csv_fp = NULL;
    }
    bool ok = true;
    if (csv_path != NULL && csv_path[0] != '\0') {
        cli->csv_fp = fopen(csv_path, "w");
        if (cli->csv_fp == NULL) {
            ok = false;
        } else {
            fprintf(
                cli->csv_fp,
                "client_ms,seq,state,fault_hex,throttle_permille,steer_permille,vsys_mv,isys_ma,rssi_dbm,front_mm,rear_mm,wheel_pulses,temp_deci_c\n"
            );
            fflush(cli->csv_fp);
        }
    }
    pthread_mutex_unlock(&cli->csv_mu);
    return ok;
}

bool cada_client_is_logging(cada_client_t *cli) {
    if (cli == NULL) {
        return false;
    }
    pthread_mutex_lock(&cli->csv_mu);
    const bool active = (cli->csv_fp != NULL);
    pthread_mutex_unlock(&cli->csv_mu);
    return active;
}

void cada_client_get_snapshot(cada_client_t *cli, cada_client_snapshot_t *out_snap) {
    if (cli == NULL || out_snap == NULL) {
        return;
    }
    pthread_mutex_lock(&cli->mu);
    *out_snap = cli->snap;
    pthread_mutex_unlock(&cli->mu);
}

size_t cada_client_copy_history(
    cada_client_t *cli,
    cada_osc_sample_t *out_samples,
    size_t max_count
) {
    if (cli == NULL || out_samples == NULL || max_count == 0u) {
        return 0u;
    }
    pthread_mutex_lock(&cli->mu);
    size_t n = cli->hist_count;
    if (n > max_count) {
        n = max_count;
    }
    const size_t start = (cli->hist_head + CADA_OSC_HISTORY_CAP - n) % CADA_OSC_HISTORY_CAP;
    for (size_t i = 0; i < n; ++i) {
        out_samples[i] = cli->hist[(start + i) % CADA_OSC_HISTORY_CAP];
    }
    pthread_mutex_unlock(&cli->mu);
    return n;
}
