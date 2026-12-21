/*
 * cada_ctl.c — Console Wi-Fi UDP controller & scripted test runner for CaDA Rover.
 *
 * Architecture:
 *   - Uses libcada_client (client/cada_client.c) for background 100 ms monotonic UDP
 *     heartbeats (24-byte command frames with CRC-16) and 48-byte telemetry reception.
 *   - Supports four operating modes:
 *       1) Interactive terminal (raw non-blocking TTY) + optional Linux joystick (/dev/input/js0)
 *       2) Scripted batch sequences via --exec "clear,arm,start,drive:T:S:MS,stop,disarm"
 *       3) Standard acceptance sequence TC-POC-01 via --demo-poc01
 *       4) Timed constant-throttle bench run via --auto-run-throttle + --duration-ms
 *   - Safety invariant: on normal exit or SIGINT/SIGTERM, explicitly commands zero drive,
 *     STOP, and DISARM before closing the UDP socket.
 *
 * See tools/README.md and docs/protocol-and-cada-ctl.md for CLI reference and wire format.
 */
#define _POSIX_C_SOURCE 200809L

#include "cada_client.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/joystick.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define CADA_CTL_VERSION "1.3.1"

static volatile sig_atomic_t g_stop = 0;
static struct termios g_orig_termios;
static bool g_raw_tty = false;

/* Mark main loop for graceful STOP + DISARM shutdown on Ctrl+C / SIGTERM. */
static void on_sigint(int sig) {
    (void)sig;
    g_stop = 1;
}

/* Restore original terminal attributes registered with atexit(). */
static void restore_tty(void) {
    if (g_raw_tty) {
        tcsetattr(STDIN_FILENO, TCSANOW, &g_orig_termios);
        g_raw_tty = false;
    }
}

/* Put interactive stdin into non-blocking, non-canonical raw mode for single-key control. */
static void setup_raw_tty(void) {
    if (!isatty(STDIN_FILENO)) {
        return;
    }
    if (tcgetattr(STDIN_FILENO, &g_orig_termios) != 0) {
        return;
    }
    struct termios raw = g_orig_termios;
    raw.c_lflag &= (tcflag_t)~(ICANON | ECHO);
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;
    if (tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0) {
        g_raw_tty = true;
        atexit(restore_tty);
    }
}

/* EINTR-safe millisecond sleep using POSIX nanosleep(). */
static void sleep_ms(uint32_t ms) {
    struct timespec ts;
    ts.tv_sec = (time_t)(ms / 1000u);
    ts.tv_nsec = (long)((ms % 1000u) * 1000000u);
    while (nanosleep(&ts, &ts) == -1 && errno == EINTR) {
    }
}

/* Decode telemetry fault bitmask (CADA_FAULT_*) into a pipe-delimited string. */
static void format_fault_flags(uint16_t flags, char *buf, size_t len) {
    if (flags == 0u) {
        snprintf(buf, len, "NONE");
        return;
    }
    buf[0] = '\0';
    struct {
        uint16_t mask;
        const char *name;
    } const map[] = {
        {CADA_FAULT_ESTOP, "ESTOP"},
        {CADA_FAULT_DEADMAN, "DEADMAN"},
        {CADA_FAULT_OVERCURRENT, "OVERCURRENT"},
        {CADA_FAULT_UNDERVOLT, "UNDERVOLT"},
        {CADA_FAULT_I2C_INA, "I2C_INA"},
    };
    size_t used = 0u;
    for (size_t i = 0u; i < sizeof(map) / sizeof(map[0]); ++i) {
        if ((flags & map[i].mask) != 0u && used + 1u < len) {
            int n = snprintf(buf + used, len - used, "%s%s", (used > 0u) ? "|" : "", map[i].name);
            if (n > 0) {
                used += (size_t)n;
            }
        }
    }
}

/* Normalize raw Linux joystick axis [-32767..+32767] into [-1000..+1000] permille with deadzone. */
static int16_t apply_deadzone_permille(int16_t raw_js, int16_t dz_permille) {
    int32_t norm = ((int32_t)raw_js * 1000) / 32767;
    if (norm > 1000) {
        norm = 1000;
    }
    if (norm < -1000) {
        norm = -1000;
    }
    const int32_t mag = (norm < 0) ? -norm : norm;
    if (mag <= dz_permille) {
        return 0;
    }
    const int32_t scaled = ((mag - dz_permille) * 1000) / (1000 - dz_permille);
    return (int16_t)((norm < 0) ? -scaled : scaled);
}

/* Parse and range-validate a signed 16-bit CLI option value. */
static bool parse_i16_range(const char *opt, const char *s, int16_t min_v, int16_t max_v, int16_t *out) {
    if (s == NULL || *s == '\0') {
        fprintf(stderr, "cada_ctl: empty argument for %s\n", opt);
        return false;
    }
    errno = 0;
    char *end = NULL;
    long v = strtol(s, &end, 10);
    if (errno != 0 || end == s || *end != '\0' || v < (long)min_v || v > (long)max_v) {
        fprintf(stderr, "cada_ctl: %s must be an integer in [%d, %d], got '%s'\n", opt, (int)min_v, (int)max_v, s);
        return false;
    }
    *out = (int16_t)v;
    return true;
}

/* Refresh drive setpoint every 50 ms for total_ms while background thread maintains UDP heartbeat. */
static void hold_drive_ms(cada_client_t *cli, int16_t thr, int16_t steer, uint32_t total_ms) {
    uint32_t done = 0u;
    while (done < total_ms) {
        cada_client_set_drive(cli, thr, steer, 0, 0u);
        const uint32_t step = (total_ms - done > 50u) ? 50u : (total_ms - done);
        sleep_ms(step);
        done += step;
    }
}

/* Execute built-in acceptance sequence TC-POC-01 (+60% 3s, -60% 3s, clean DISARM). */
static int run_demo_poc01(cada_client_t *cli) {
    printf("[cada_ctl] Running TC-POC-01 sequence: ARM -> START +60%% (3s) -> STOP -> START -60%% (3s) -> STOP -> DISARM\n");
    sleep_ms(250u); /* establish steady 100 ms heartbeat stream */

    cada_client_send_action(cli, CADA_ACT_ARM, 0, 0);
    sleep_ms(200u);

    cada_client_send_action(cli, CADA_ACT_START, 600, 0);
    hold_drive_ms(cli, 600, 0, 3000u);

    cada_client_send_action(cli, CADA_ACT_STOP, 0, 0);
    hold_drive_ms(cli, 0, 0, 400u);

    cada_client_send_action(cli, CADA_ACT_START, -600, 0);
    hold_drive_ms(cli, -600, 0, 3000u);

    cada_client_send_action(cli, CADA_ACT_STOP, 0, 0);
    hold_drive_ms(cli, 0, 0, 400u);

    cada_client_send_action(cli, CADA_ACT_DISARM, 0, 0);
    sleep_ms(250u);

    cada_client_snapshot_t snap;
    cada_client_get_snapshot(cli, &snap);
    printf(
        "[cada_ctl] TC-POC-01 complete: connected=%d state=%s fault=0x%04X tx=%u rx=%u crc_err=%u avg_rtt=%.2f ms\n",
        (int)snap.connected,
        cada_state_name((cada_state_t)snap.last_telem.fsm_state),
        snap.last_telem.fault_flags,
        snap.tx_packets,
        snap.rx_packets,
        snap.rx_crc_errors,
        (double)snap.avg_rtt_ms
    );
    return (!snap.connected || snap.last_telem.fault_flags != 0u ||
            snap.last_telem.fsm_state != CADA_STATE_DISARMED)
               ? 1
               : 0;
}

/*
 * Execute a comma/semicolon-delimited batch command sequence from --exec.
 * Supported tokens: clear, arm, disarm, start, stop, estop, drive:THR:STEER[:MS], wait:MS.
 * Prints a telemetry snapshot after every step and returns non-zero on unknown token.
 */
static int run_exec_script(cada_client_t *cli, const char *script) {
    char buf[512];
    snprintf(buf, sizeof(buf), "%s", script);

    sleep_ms(120u);
    int16_t cur_thr = 0;
    int16_t cur_steer = 0;

    char *saveptr = NULL;
    for (char *tok = strtok_r(buf, ",;", &saveptr); tok != NULL; tok = strtok_r(NULL, ",;", &saveptr)) {
        while (*tok == ' ' || *tok == '\t') {
            tok++;
        }
        if (*tok == '\0') {
            continue;
        }
        if (strcmp(tok, "clear") == 0) {
            printf("[EXEC] CLEAR_FAULT\n");
            cada_client_send_action(cli, CADA_ACT_CLEAR_FAULT, 0, 0);
            sleep_ms(120u);
        } else if (strcmp(tok, "arm") == 0) {
            printf("[EXEC] ARM\n");
            cada_client_send_action(cli, CADA_ACT_ARM, 0, 0);
            sleep_ms(120u);
        } else if (strcmp(tok, "disarm") == 0) {
            cur_thr = 0; cur_steer = 0;
            printf("[EXEC] DISARM\n");
            cada_client_send_action(cli, CADA_ACT_DISARM, 0, 0);
            sleep_ms(120u);
        } else if (strcmp(tok, "start") == 0) {
            printf("[EXEC] START set=(%+d,%+d)\n", (int)cur_thr, (int)cur_steer);
            cada_client_send_action(cli, CADA_ACT_START, cur_thr, cur_steer);
            sleep_ms(120u);
        } else if (strcmp(tok, "stop") == 0) {
            cur_thr = 0; cur_steer = 0;
            printf("[EXEC] STOP\n");
            cada_client_send_action(cli, CADA_ACT_STOP, 0, 0);
            sleep_ms(250u);
        } else if (strcmp(tok, "estop") == 0) {
            cur_thr = 0; cur_steer = 0;
            printf("[EXEC] ESTOP\n");
            cada_client_send_action(cli, CADA_ACT_ESTOP, 0, 0);
            sleep_ms(120u);
        } else if (strncmp(tok, "drive:", 6) == 0) {
            int t = 0, s = 0, ms = 500;
            if (sscanf(tok + 6, "%d:%d:%d", &t, &s, &ms) >= 2) {
                cur_thr = (int16_t)t;
                cur_steer = (int16_t)s;
                printf("[EXEC] DRIVE thr=%+d steer=%+d for %d ms\n", t, s, ms);
                hold_drive_ms(cli, cur_thr, cur_steer, (uint32_t)(ms > 0 ? ms : 0));
            }
        } else if (strncmp(tok, "wait:", 5) == 0) {
            int ms = atoi(tok + 5);
            printf("[EXEC] WAIT %d ms\n", ms);
            hold_drive_ms(cli, cur_thr, cur_steer, (uint32_t)(ms > 0 ? ms : 0));
        } else {
            fprintf(stderr, "cada_ctl: unknown --exec token '%s'\n", tok);
            return 1;
        }

        cada_client_snapshot_t snap;
        cada_client_get_snapshot(cli, &snap);
        char fbuf[96];
        format_fault_flags(snap.last_telem.fault_flags, fbuf, sizeof(fbuf));
        printf(
            "[ROVER] LINK=%-4s state=%-13s fault=0x%04X (%s) app=(%+5d,%+5d) V=%4u mV I=%+4d mA RTT=%.1f ms\n",
            snap.connected ? "UP" : "DOWN",
            cada_state_name((cada_state_t)snap.last_telem.fsm_state),
            snap.last_telem.fault_flags,
            fbuf,
            (int)snap.last_telem.applied_throttle_permille,
            (int)snap.last_telem.applied_steer_permille,
            (unsigned)snap.last_telem.vsys_mv,
            (int)snap.last_telem.isys_ma,
            (double)snap.avg_rtt_ms
        );
    }
    return 0;
}

int main(int argc, char **argv) {
    const char *host = "127.0.0.1";
    uint16_t port = CADA_DEFAULT_UDP_PORT;
    const char *js_path = "/dev/input/js0";
    const char *csv_path = NULL;
    int16_t deadzone_permille = 120;
    bool demo_poc01 = false;
    const char *exec_script = NULL;
    bool has_auto_run = false;
    int16_t auto_run_thr = 0;
    uint32_t duration_ms = 0u;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--host") == 0 && i + 1 < argc) {
            host = argv[++i];
        } else if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            port = (uint16_t)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--js") == 0 && i + 1 < argc) {
            js_path = argv[++i];
        } else if (strcmp(argv[i], "--csv") == 0 && i + 1 < argc) {
            csv_path = argv[++i];
        } else if (strcmp(argv[i], "--deadzone") == 0 && i + 1 < argc) {
            if (!parse_i16_range("--deadzone", argv[++i], 0, 900, &deadzone_permille)) {
                return 1;
            }
        } else if (strcmp(argv[i], "--demo-poc01") == 0) {
            demo_poc01 = true;
        } else if (strcmp(argv[i], "--exec") == 0 && i + 1 < argc) {
            exec_script = argv[++i];
        } else if (strcmp(argv[i], "--auto-run-throttle") == 0 && i + 1 < argc) {
            if (!parse_i16_range("--auto-run-throttle", argv[++i], -1000, 1000, &auto_run_thr)) {
                return 1;
            }
            has_auto_run = true;
        } else if (strcmp(argv[i], "--duration-ms") == 0 && i + 1 < argc) {
            duration_ms = (uint32_t)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--version") == 0 || strcmp(argv[i], "-v") == 0) {
            printf("cada_ctl v%s\n", CADA_CTL_VERSION);
            return 0;
        } else if (strcmp(argv[i], "--help") == 0 || strcmp(argv[i], "-h") == 0) {
            printf(
                "cada_ctl v%s\nUsage: %s [--host IP] [--port 4210] [--js /dev/input/js0] [--csv log.csv] [--demo-poc01] [--exec \"clear,arm,start,drive:600:0:1000,stop,disarm\"] [--auto-run-throttle PERMILLE] [--duration-ms N] [--version]\n",
                CADA_CTL_VERSION,
                argv[0]
            );
            return 0;
        }
    }

    signal(SIGINT, on_sigint);
    signal(SIGTERM, on_sigint);

    cada_client_config_t cfg = {
        .host = host,
        .port = port,
        .heartbeat_ms = CADA_HEARTBEAT_PERIOD_MS,
        .source = CADA_SRC_OPERATOR,
        .csv_log_path = csv_path
    };
    cada_client_t *cli = cada_client_create(&cfg);
    if (cli == NULL || !cada_client_start(cli)) {
        fprintf(stderr, "cada_ctl: failed to start UDP client for %s:%u\n", host, (unsigned)port);
        cada_client_destroy(cli);
        return 1;
    }

    if (demo_poc01) {
        int rc = run_demo_poc01(cli);
        cada_client_destroy(cli);
        return rc;
    }

    if (exec_script != NULL) {
        int rc = run_exec_script(cli, exec_script);
        cada_client_destroy(cli);
        return rc;
    }

    int js_fd = open(js_path, O_RDONLY | O_NONBLOCK);
    char js_name[128] = "none";
    if (js_fd >= 0) {
        if (ioctl(js_fd, JSIOCGNAME(sizeof(js_name)), js_name) < 0) {
            snprintf(js_name, sizeof(js_name), "joystick");
        }
        /* Reject virtual keyboard/mouse/accelerometer HID joystick nodes unless explicitly requested */
        if (strcmp(js_path, "/dev/input/js0") == 0 &&
            (strstr(js_name, "Accelerometer") != NULL ||
             strstr(js_name, "LIS3LV02DL") != NULL ||
             strstr(js_name, "Keyboard") != NULL ||
             strstr(js_name, "Mouse") != NULL)) {
            close(js_fd);
            js_fd = -1;
            snprintf(js_name, sizeof(js_name), "none (ignored non-gamepad HID)");
        }
    }

    /* Enable non-blocking raw key handling whenever stdin is an interactive TTY,
       so SPACE/x/q emergency abort works in both manual and --auto-run-throttle modes */
    setup_raw_tty();

    printf(
        "[cada_ctl v%s] Target %s:%u | Gamepad: %s | Keys: [a]ARM [d]DISARM [s]START [x]STOP [SPACE]ESTOP [c]CLEAR [i/k]thr [j/l]steer [0]zero [p]status [q]quit\n",
        CADA_CTL_VERSION,
        host,
        (unsigned)port,
        js_name
    );

    int16_t thr = has_auto_run ? auto_run_thr : 0;
    int16_t steer = 0;
    uint32_t elapsed_ms = 0u;
    uint32_t print_accum_ms = 0u;
    bool has_prev_snap = false;
    bool prev_connected = false;
    uint8_t prev_state = 0xFFu;
    uint16_t prev_fault = 0u;
    int16_t prev_app_thr = 0;
    int16_t prev_app_steer = 0;
    bool force_status_print = false;

    if (has_auto_run) {
        sleep_ms(120u);
        cada_client_send_action(cli, CADA_ACT_ARM, 0, 0);
        sleep_ms(80u);
        cada_client_send_action(cli, CADA_ACT_START, thr, 0);
    }

    while (!g_stop) {
        if (js_fd >= 0) {
            struct js_event ev;
            ssize_t rn = 0;
            while ((rn = read(js_fd, &ev, sizeof(ev))) == (ssize_t)sizeof(ev)) {
                const uint8_t type = (uint8_t)(ev.type & ~JS_EVENT_INIT);
                if (type == JS_EVENT_AXIS) {
                    if (ev.number == 0u) {
                        steer = apply_deadzone_permille(ev.value, deadzone_permille);
                    } else if (ev.number == 1u) {
                        /* Stick Y up is negative on Linux js API */
                        const int32_t inv = (ev.value == -32768) ? 32767 : -ev.value;
                        thr = apply_deadzone_permille((int16_t)inv, deadzone_permille);
                    }
                } else if (type == JS_EVENT_BUTTON && ev.value == 1) {
                    /* Logitech F310 / GamePro MG680 XInput layout */
                    switch (ev.number) {
                        case 0: cada_client_send_action(cli, CADA_ACT_START, thr, steer); break;      /* A */
                        case 1: thr = 0; steer = 0; cada_client_send_action(cli, CADA_ACT_ESTOP, 0, 0); break; /* B */
                        case 2: thr = 0; steer = 0; cada_client_send_action(cli, CADA_ACT_STOP, 0, 0); break;  /* X */
                        case 3: cada_client_send_action(cli, CADA_ACT_CLEAR_FAULT, 0, 0); break;      /* Y */
                        case 4: thr = 0; steer = 0; cada_client_send_action(cli, CADA_ACT_DISARM, 0, 0); break;/* LB */
                        case 5: cada_client_send_action(cli, CADA_ACT_ARM, 0, 0); break;              /* RB */
                        default: break;
                    }
                }
            }
            if (rn == 0 || (rn < 0 && errno != EAGAIN && errno != EWOULDBLOCK)) {
                /* Gamepad unplugged -> immediately zero drive */
                close(js_fd);
                js_fd = -1;
                thr = 0;
                steer = 0;
                cada_client_set_drive(cli, 0, 0, 0, 0u);
            }
        }

        if (g_raw_tty) {
            char ch = 0;
            while (read(STDIN_FILENO, &ch, 1u) == 1) {
                const double t_sec = (double)elapsed_ms / 1000.0;
                if (ch == 'q' || ch == 'Q') {
                    printf("[CMD  %6.1fs] QUIT\n", t_sec);
                    g_stop = 1;
                } else if (ch == 'a' || ch == 'A') {
                    printf("[CMD  %6.1fs] ARM\n", t_sec);
                    cada_client_send_action(cli, CADA_ACT_ARM, 0, 0);
                } else if (ch == 'd' || ch == 'D') {
                    thr = 0; steer = 0;
                    printf("[CMD  %6.1fs] DISARM\n", t_sec);
                    cada_client_send_action(cli, CADA_ACT_DISARM, 0, 0);
                } else if (ch == 's' || ch == 'S') {
                    printf("[CMD  %6.1fs] START set=(%+d,%+d)\n", t_sec, (int)thr, (int)steer);
                    cada_client_send_action(cli, CADA_ACT_START, thr, steer);
                } else if (ch == 'x' || ch == 'X') {
                    thr = 0; steer = 0;
                    printf("[CMD  %6.1fs] STOP\n", t_sec);
                    cada_client_send_action(cli, CADA_ACT_STOP, 0, 0);
                } else if (ch == ' ' || ch == 'e' || ch == 'E') {
                    thr = 0; steer = 0;
                    printf("[CMD  %6.1fs] ESTOP\n", t_sec);
                    cada_client_send_action(cli, CADA_ACT_ESTOP, 0, 0);
                } else if (ch == 'c' || ch == 'C') {
                    printf("[CMD  %6.1fs] CLEAR_FAULT\n", t_sec);
                    cada_client_send_action(cli, CADA_ACT_CLEAR_FAULT, 0, 0);
                } else if (ch == 'i' || ch == 'w') {
                    int16_t next_thr = (int16_t)((thr + 100 > 1000) ? 1000 : (thr + 100));
                    if (next_thr != thr) {
                        thr = next_thr;
                        printf("[CMD  %6.1fs] THR=%+d STEER=%+d\n", t_sec, (int)thr, (int)steer);
                        cada_client_set_drive(cli, thr, steer, 0, 0u);
                    }
                } else if (ch == 'k') {
                    int16_t next_thr = (int16_t)((thr - 100 < -1000) ? -1000 : (thr - 100));
                    if (next_thr != thr) {
                        thr = next_thr;
                        printf("[CMD  %6.1fs] THR=%+d STEER=%+d\n", t_sec, (int)thr, (int)steer);
                        cada_client_set_drive(cli, thr, steer, 0, 0u);
                    }
                } else if (ch == 'j') {
                    int16_t next_steer = (int16_t)((steer - 200 < -1000) ? -1000 : (steer - 200));
                    if (next_steer != steer) {
                        steer = next_steer;
                        printf("[CMD  %6.1fs] THR=%+d STEER=%+d\n", t_sec, (int)thr, (int)steer);
                        cada_client_set_drive(cli, thr, steer, 0, 0u);
                    }
                } else if (ch == 'l') {
                    int16_t next_steer = (int16_t)((steer + 200 > 1000) ? 1000 : (steer + 200));
                    if (next_steer != steer) {
                        steer = next_steer;
                        printf("[CMD  %6.1fs] THR=%+d STEER=%+d\n", t_sec, (int)thr, (int)steer);
                        cada_client_set_drive(cli, thr, steer, 0, 0u);
                    }
                } else if (ch == '0') {
                    thr = 0; steer = 0;
                    printf("[CMD  %6.1fs] ZERO set=(+0,+0)\n", t_sec);
                    cada_client_set_drive(cli, 0, 0, 0, 0u);
                } else if (ch == 'p' || ch == 'P' || ch == '\n' || ch == '\r') {
                    force_status_print = true;
                }
                fflush(stdout);
            }
        }

        cada_client_set_drive(cli, thr, steer, 0, 0u);
        sleep_ms(20u);
        elapsed_ms += 20u;
        print_accum_ms += 20u;

        if (print_accum_ms >= 100u || force_status_print) {
            print_accum_ms = 0u;
            cada_client_snapshot_t snap;
            cada_client_get_snapshot(cli, &snap);

            const bool changed = !has_prev_snap ||
                                 force_status_print ||
                                 (snap.connected != prev_connected) ||
                                 (snap.last_telem.fsm_state != prev_state) ||
                                 (snap.last_telem.fault_flags != prev_fault) ||
                                 (snap.last_telem.applied_throttle_permille != prev_app_thr) ||
                                 (snap.last_telem.applied_steer_permille != prev_app_steer);
            if (changed) {
                char fbuf[96];
                format_fault_flags(snap.last_telem.fault_flags, fbuf, sizeof(fbuf));
                printf(
                    "[ROVER%6.1fs] LINK=%-4s state=%-13s fault=0x%04X (%s) app=(%+5d,%+5d) V=%4u mV I=%+4d mA\n",
                    (double)elapsed_ms / 1000.0,
                    snap.connected ? "UP" : "DOWN",
                    cada_state_name((cada_state_t)snap.last_telem.fsm_state),
                    snap.last_telem.fault_flags,
                    fbuf,
                    (int)snap.last_telem.applied_throttle_permille,
                    (int)snap.last_telem.applied_steer_permille,
                    (unsigned)snap.last_telem.vsys_mv,
                    (int)snap.last_telem.isys_ma
                );
                fflush(stdout);
                has_prev_snap = true;
                force_status_print = false;
                prev_connected = snap.connected;
                prev_state = snap.last_telem.fsm_state;
                prev_fault = snap.last_telem.fault_flags;
                prev_app_thr = snap.last_telem.applied_throttle_permille;
                prev_app_steer = snap.last_telem.applied_steer_permille;
            }
        }

        if (duration_ms != 0u && elapsed_ms >= duration_ms) {
            break;
        }
    }

    /* Graceful shutdown: explicitly command zero-drive STOP + DISARM before closing socket */
    cada_client_set_drive(cli, 0, 0, 0, 0u);
    cada_client_send_action(cli, CADA_ACT_STOP, 0, 0);
    cada_client_send_action(cli, CADA_ACT_DISARM, 0, 0);
    sleep_ms(25u);

    if (g_raw_tty) {
        printf("\n");
        restore_tty();
    }
    if (js_fd >= 0) {
        close(js_fd);
    }
    cada_client_destroy(cli);
    return 0;
}
