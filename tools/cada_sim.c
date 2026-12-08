#define _POSIX_C_SOURCE 200809L

#include "cada_fsm.h"
#include "cada_surface_ml.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static volatile sig_atomic_t g_stop = 0;

static void on_sigint(int sig) {
    (void)sig;
    g_stop = 1;
}

static uint32_t monotonic_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL);
}

static int open_udp_nonblock(const char *bind_ip, uint16_t port) {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        return -1;
    }
    int yes = 1;
    (void)setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    if (inet_pton(AF_INET, bind_ip, &addr.sin_addr) != 1) {
        close(fd);
        return -1;
    }
    if (bind(fd, (const struct sockaddr *)&addr, sizeof(addr)) != 0) {
        close(fd);
        return -1;
    }
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) {
        (void)fcntl(fd, F_SETFL, flags | O_NONBLOCK);
    }
    return fd;
}

typedef struct {
    uint16_t base_vsys_mv;
    bool     ina226_ok;
    bool     fault_ocp;
    uint32_t drop_rx_until_ms;
    uint16_t range_front_mm;
    uint16_t range_rear_mm;
    int8_t   rssi_dbm;
    int32_t  prev_applied_permille;
    uint32_t pulse_accum_milli;
} sim_plant_t;

static void handle_sim_ctrl_cmd(
    sim_plant_t *plant,
    cada_fsm_t *fsm,
    uint32_t now_ms,
    const char *line,
    char *reply,
    size_t reply_cap
) {
    unsigned uval = 0u;
    if (strncmp(line, "fault_ocp", 9) == 0) {
        plant->fault_ocp = true;
        cada_fsm_trigger_overcurrent_isr(fsm);
        snprintf(reply, reply_cap, "OK fault_ocp=1 state=%s\n", cada_state_name(fsm->state));
    } else if (strncmp(line, "clear_ocp", 9) == 0) {
        plant->fault_ocp = false;
        fsm->last_ina_alert_low = false;
        snprintf(reply, reply_cap, "OK fault_ocp=0 state=%s\n", cada_state_name(fsm->state));
    } else if (sscanf(line, "drop_vsys %u", &uval) == 1 || sscanf(line, "set_vsys %u", &uval) == 1) {
        if (uval > 6000u) {
            uval = 6000u;
        }
        plant->base_vsys_mv = (uint16_t)uval;
        snprintf(reply, reply_cap, "OK base_vsys_mv=%u\n", uval);
    } else if (sscanf(line, "drop_rx %u", &uval) == 1) {
        plant->drop_rx_until_ms = now_ms + (uint32_t)uval;
        snprintf(reply, reply_cap, "OK drop_rx_ms=%u\n", uval);
    } else if (sscanf(line, "set_front_mm %u", &uval) == 1) {
        plant->range_front_mm = (uint16_t)uval;
        snprintf(reply, reply_cap, "OK range_front_mm=%u\n", uval);
    } else if (sscanf(line, "set_rear_mm %u", &uval) == 1) {
        plant->range_rear_mm = (uint16_t)uval;
        snprintf(reply, reply_cap, "OK range_rear_mm=%u\n", uval);
    } else if (sscanf(line, "set_ina_ok %u", &uval) == 1) {
        plant->ina226_ok = (uval != 0u);
        snprintf(reply, reply_cap, "OK ina226_ok=%u\n", (unsigned)plant->ina226_ok);
    } else if (strncmp(line, "status", 6) == 0) {
        snprintf(
            reply,
            reply_cap,
            "STATE=%s FAULT=0x%04X THR=%d STEER=%d VSYS=%u ERR=%u\n",
            cada_state_name(fsm->state),
            fsm->fault_flags,
            (int)(fsm->applied_throttle_milli / 1000),
            (int)fsm->applied_steer_permille,
            (unsigned)plant->base_vsys_mv,
            (unsigned)fsm->proto_err_count
        );
    } else if (strncmp(line, "quit", 4) == 0) {
        g_stop = 1;
        snprintf(reply, reply_cap, "OK bye\n");
    } else {
        snprintf(
            reply,
            reply_cap,
            "ERR unknown cmd (use: status|fault_ocp|clear_ocp|set_vsys <mV>|drop_rx <ms>|set_front_mm <mm>|set_rear_mm <mm>|quit)\n"
        );
    }
}

int main(int argc, char **argv) {
    const char *bind_ip = "0.0.0.0";
    uint16_t udp_port = CADA_DEFAULT_UDP_PORT;
    uint16_t ctrl_port = CADA_DEFAULT_SIM_PORT;
    uint32_t duration_ms = 0u;
    int rt_prio = 0;
    bool quiet = false;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--bind") == 0 && i + 1 < argc) {
            bind_ip = argv[++i];
        } else if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            udp_port = (uint16_t)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--ctrl-port") == 0 && i + 1 < argc) {
            ctrl_port = (uint16_t)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--duration-ms") == 0 && i + 1 < argc) {
            duration_ms = (uint32_t)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--rt-prio") == 0 && i + 1 < argc) {
            rt_prio = (int)strtol(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--quiet") == 0) {
            quiet = true;
        } else if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            printf("Usage: %s [--bind IP] [--port 4210] [--ctrl-port 4211] [--duration-ms N] [--rt-prio 1..90] [--quiet]\n", argv[0]);
            return 0;
        }
    }

    if (rt_prio > 0) {
        struct sched_param sp;
        memset(&sp, 0, sizeof(sp));
        sp.sched_priority = (rt_prio > 90) ? 90 : rt_prio;
        if (sched_setscheduler(0, SCHED_FIFO, &sp) != 0 && !quiet) {
            perror("cada_sim: SCHED_FIFO (continuing with SCHED_OTHER)");
        }
    }

    signal(SIGINT, on_sigint);
    signal(SIGTERM, on_sigint);

    int udp_fd = open_udp_nonblock(bind_ip, udp_port);
    if (udp_fd < 0) {
        perror("cada_sim: bind udp_port");
        return 1;
    }
    int ctrl_fd = open_udp_nonblock("127.0.0.1", ctrl_port);
    if (ctrl_fd < 0) {
        perror("cada_sim: bind ctrl_port");
        close(udp_fd);
        return 1;
    }

    const uint32_t t0 = monotonic_ms();
    cada_fsm_t fsm;
    cada_fsm_init(&fsm, 0u);

    sim_plant_t plant;
    memset(&plant, 0, sizeof(plant));
    plant.base_vsys_mv = 3850u; /* Charged 3S Ni-MH nominal bench voltage */
    plant.ina226_ok = true;
    plant.range_front_mm = 1200u;
    plant.range_rear_mm = 1200u;
    plant.rssi_dbm = -51;

    struct sockaddr_in peer_addr;
    memset(&peer_addr, 0, sizeof(peer_addr));
    bool has_peer = false;

    uint32_t last_step_ms = 0u;
    uint32_t last_telem_ms = 0u;
    uint32_t last_log_ms = 0u;
    bool rx_triggered_telem = false;
    cada_board_sensors_t last_sensors;
    memset(&last_sensors, 0, sizeof(last_sensors));
    last_sensors.ina226_ok = true;
    last_sensors.oled_ok = true;
    last_sensors.vsys_mv = plant.base_vsys_mv;
    last_sensors.isys_ma = 105;
    last_sensors.rssi_dbm = plant.rssi_dbm;
    last_sensors.range_front_mm = plant.range_front_mm;
    last_sensors.range_rear_mm = plant.range_rear_mm;
    last_sensors.temp_deci_c = 248;

    if (!quiet) {
        printf(
            "[cada_sim] listening UDP %s:%u (fault-injection UDP 127.0.0.1:%u)\n",
            bind_ip,
            (unsigned)udp_port,
            (unsigned)ctrl_port
        );
        fflush(stdout);
    }

    while (!g_stop) {
        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(udp_fd, &rfds);
        FD_SET(ctrl_fd, &rfds);
        int max_fd = (udp_fd > ctrl_fd) ? udp_fd : ctrl_fd;

        struct timeval tv;
        tv.tv_sec = 0;
        tv.tv_usec = 5000; /* 5 ms poll quantum for 10 ms FSM tick precision */

        (void)select(max_fd + 1, &rfds, NULL, NULL, &tv);
        const uint32_t now_ms = monotonic_ms() - t0;

        if (FD_ISSET(udp_fd, &rfds)) {
            uint8_t buf[256];
            struct sockaddr_in src;
            socklen_t slen = sizeof(src);
            ssize_t n = recvfrom(udp_fd, buf, sizeof(buf), 0, (struct sockaddr *)&src, &slen);
            while (n > 0) {
                if (now_ms >= plant.drop_rx_until_ms) {
                    if (cada_fsm_on_udp_packet(&fsm, buf, (size_t)n, now_ms)) {
                        peer_addr = src;
                        has_peer = true;
                        rx_triggered_telem = true;
                    }
                }
                slen = sizeof(src);
                n = recvfrom(udp_fd, buf, sizeof(buf), 0, (struct sockaddr *)&src, &slen);
            }
        }

        if (FD_ISSET(ctrl_fd, &rfds)) {
            char cbuf[256];
            struct sockaddr_in csrc;
            socklen_t clen = sizeof(csrc);
            ssize_t n = recvfrom(ctrl_fd, cbuf, sizeof(cbuf) - 1u, 0, (struct sockaddr *)&csrc, &clen);
            if (n > 0) {
                cbuf[n] = '\0';
                char reply[256];
                handle_sim_ctrl_cmd(&plant, &fsm, now_ms, cbuf, reply, sizeof(reply));
                (void)sendto(ctrl_fd, reply, strlen(reply), 0, (const struct sockaddr *)&csrc, clen);
            }
        }

        if ((now_ms - last_step_ms) >= 10u) {
            const uint32_t dt_ms = now_ms - last_step_ms;
            last_step_ms = now_ms;

            /* Electro-mechanical plant model:
               logic quiescent ~105 mA + 260SC load + transient inrush proportional to d(duty)/dt */
            const int32_t applied_permille = fsm.applied_throttle_milli / 1000;
            const int32_t abs_thr = (applied_permille < 0) ? -applied_permille : applied_permille;
            const int32_t abs_str = (fsm.applied_steer_permille < 0)
                                        ? -fsm.applied_steer_permille
                                        : fsm.applied_steer_permille;
            const int32_t d_thr = abs_thr - ((plant.prev_applied_permille < 0)
                                                 ? -plant.prev_applied_permille
                                                 : plant.prev_applied_permille);
            plant.prev_applied_permille = applied_permille;

            int32_t isys_ma = 105 + (abs_thr * 240) / 1000 + (abs_str * 140) / 1000;
            if (d_thr > 0) {
                isys_ma += d_thr * 3; /* startup inrush spike */
            }
            if (plant.fault_ocp) {
                isys_ma = 860; /* >= 0.80 A rotor stall */
            }

            /* 3S Ni-MH internal resistance voltage sag (~0.22 Ohm equivalent) */
            int32_t vsys_mv = (int32_t)plant.base_vsys_mv - (isys_ma * 220) / 1000;
            if (vsys_mv < 0) {
                vsys_mv = 0;
            }

            /* Wheel Hall sensor SS41F pulse accumulation (~24 pulses/s at 100% duty) */
            plant.pulse_accum_milli += (uint32_t)(abs_thr * (int32_t)dt_ms * 24) / 1000u;
            const uint32_t total_pulses = plant.pulse_accum_milli / 1000u;

            cada_board_sensors_t s;
            memset(&s, 0, sizeof(s));
            s.now_ms = now_ms;
            s.ina226_ok = plant.ina226_ok;
            s.oled_ok = true;
            s.ina_alert_low = plant.fault_ocp;
            s.vsys_mv = (uint16_t)vsys_mv;
            s.isys_ma = (int16_t)isys_ma;
            s.rssi_dbm = plant.rssi_dbm;
            s.range_front_mm = plant.range_front_mm;
            s.range_rear_mm = plant.range_rear_mm;
            s.wheel_pulses = total_pulses;
            s.temp_deci_c = 248; /* 24.8 C */
            s.accel_mg[0] = (int16_t)((applied_permille * 120) / 1000);
            s.accel_mg[2] = 1000;
            last_sensors = s;

            cada_fsm_step(&fsm, &s);

            cada_surface_ml_result_t ml_res;
            if (cada_surface_classify_ring(&fsm.ring, (int16_t)applied_permille, &ml_res)) {
                fsm.surface_class = ml_res.predicted_surface;
            }
        }

        if (has_peer &&
            ((rx_triggered_telem && (now_ms - last_telem_ms) >= 25u) ||
             (now_ms - last_telem_ms) >= CADA_HEARTBEAT_PERIOD_MS)) {
            rx_triggered_telem = false;
            last_telem_ms = now_ms;
            cada_telem_frame_t tlm;
            uint8_t wire[CADA_TELEM_FRAME_SIZE];
            cada_fsm_fill_telemetry(&fsm, &last_sensors, &tlm);
            cada_telem_encode(&tlm, wire);
            (void)sendto(
                udp_fd,
                wire,
                sizeof(wire),
                0,
                (const struct sockaddr *)&peer_addr,
                sizeof(peer_addr)
            );
        }

        if (!quiet && (now_ms - last_log_ms) >= 1000u) {
            last_log_ms = now_ms;
            printf(
                "[cada_sim t=%6" PRIu32 " ms] state=%-13s fault=0x%04X thr=%5d‰ steer=%5d‰ V_SYS=%4u mV I=%4d mA pulses=%" PRIu32 "\n",
                now_ms,
                cada_state_name(fsm.state),
                fsm.fault_flags,
                (int)(fsm.applied_throttle_milli / 1000),
                (int)fsm.applied_steer_permille,
                (unsigned)last_sensors.vsys_mv,
                (int)last_sensors.isys_ma,
                last_sensors.wheel_pulses
            );
            fflush(stdout);
        }

        if (duration_ms != 0u && now_ms >= duration_ms) {
            break;
        }
    }

    close(ctrl_fd);
    close(udp_fd);
    return 0;
}
