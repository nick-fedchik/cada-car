#define _POSIX_C_SOURCE 200809L

#include "cada_client.h"

#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
            exit(1);                                                           \
        }                                                                      \
    } while (0)

static uint64_t now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

static void sleep_ms(uint32_t ms) {
    struct timespec ts;
    ts.tv_sec = (time_t)(ms / 1000u);
    ts.tv_nsec = (long)((ms % 1000u) * 1000000u);
    while (nanosleep(&ts, &ts) == -1 && errno == EINTR) {
    }
}

static bool query_sim_status(uint16_t ctrl_port, char *out, size_t cap) {
    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        return false;
    }
    struct timeval tv = {.tv_sec = 0, .tv_usec = 100000};
    (void)setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_in dst;
    memset(&dst, 0, sizeof(dst));
    dst.sin_family = AF_INET;
    dst.sin_port = htons(ctrl_port);
    (void)inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr);

    const char *msg = "status";
    (void)sendto(fd, msg, strlen(msg), 0, (const struct sockaddr *)&dst, sizeof(dst));
    ssize_t n = recv(fd, out, cap - 1u, 0);
    close(fd);
    if (n <= 0) {
        return false;
    }
    out[n] = '\0';
    return true;
}

static pid_t g_sim_pid = -1;
static pid_t g_op_pid = -1;

static void cleanup_children(void) {
    if (g_op_pid > 0) {
        (void)kill(g_op_pid, SIGKILL);
        (void)waitpid(g_op_pid, NULL, 0);
        g_op_pid = -1;
    }
    if (g_sim_pid > 0) {
        (void)kill(g_sim_pid, SIGTERM);
        (void)waitpid(g_sim_pid, NULL, 0);
        g_sim_pid = -1;
    }
}

int main(int argc, char **argv) {
    const char *sim_bin = (argc > 1) ? argv[1] : "./cada_sim";
    const uint16_t udp_port = (uint16_t)(15000u + (((unsigned)getpid() % 4000u) * 2u));
    const uint16_t ctrl_port = (uint16_t)(udp_port + 1u);
    char udp_port_str[16];
    char ctrl_port_str[16];
    snprintf(udp_port_str, sizeof(udp_port_str), "%u", (unsigned)udp_port);
    snprintf(ctrl_port_str, sizeof(ctrl_port_str), "%u", (unsigned)ctrl_port);

    atexit(cleanup_children);

    pid_t sim_pid = fork();
    CHECK(sim_pid >= 0);
    if (sim_pid == 0) {
        int null_fd = open("/dev/null", O_RDWR);
        if (null_fd >= 0) {
            (void)dup2(null_fd, STDOUT_FILENO);
            (void)dup2(null_fd, STDERR_FILENO);
            if (null_fd > STDERR_FILENO) {
                close(null_fd);
            }
        }
        execl(
            sim_bin,
            sim_bin,
            "--bind", "127.0.0.1",
            "--port", udp_port_str,
            "--ctrl-port", ctrl_port_str,
            "--quiet",
            (char *)NULL
        );
        _exit(127);
    }
    g_sim_pid = sim_pid;

    /* Wait for simulator control socket readiness */
    char status[256] = {0};
    for (int i = 0; i < 100; ++i) {
        int wstatus = 0;
        CHECK(waitpid(sim_pid, &wstatus, WNOHANG) == 0);
        if (query_sim_status(ctrl_port, status, sizeof(status)) &&
            strstr(status, "STATE=DISARMED") != NULL) {
            break;
        }
        sleep_ms(25u);
    }
    CHECK(strstr(status, "STATE=DISARMED") != NULL);

    /* Spawn child operator process and drive simulator into RUNNING (+800 permille) */
    pid_t op_pid = fork();
    CHECK(op_pid >= 0);
    if (op_pid == 0) {
        g_sim_pid = -1;
        g_op_pid = -1;
        int null_fd = open("/dev/null", O_RDWR);
        if (null_fd >= 0) {
            (void)dup2(null_fd, STDOUT_FILENO);
            (void)dup2(null_fd, STDERR_FILENO);
            if (null_fd > STDERR_FILENO) {
                close(null_fd);
            }
        }
        cada_client_config_t cfg = {
            .host = "127.0.0.1",
            .port = udp_port,
            .heartbeat_ms = CADA_HEARTBEAT_PERIOD_MS,
            .source = CADA_SRC_OPERATOR,
            .csv_log_path = NULL
        };
        cada_client_t *cli = cada_client_create(&cfg);
        CHECK(cli != NULL);
        CHECK(cada_client_start(cli));
        sleep_ms(220u);
        cada_client_send_action(cli, CADA_ACT_ARM, 0, 0);
        sleep_ms(120u);
        cada_client_send_action(cli, CADA_ACT_START, 800, 0);
        while (true) {
            cada_client_set_drive(cli, 800, 0, 0, 0u);
            sleep_ms(50u);
        }
    }
    g_op_pid = op_pid;

    /* Wait until simulator reaches STATE=RUNNING THR=800 */
    bool reached_running = false;
    for (int i = 0; i < 60; ++i) {
        sleep_ms(30u);
        if (query_sim_status(ctrl_port, status, sizeof(status)) &&
            strstr(status, "STATE=RUNNING") != NULL &&
            strstr(status, "THR=800") != NULL) {
            reached_running = true;
            break;
        }
    }
    CHECK(reached_running);

    /* TC-POC-02: Abruptly terminate operator with SIGKILL (kill -9) and measure Deadman cutoff */
    const uint64_t t_kill = now_ms();
    CHECK(kill(op_pid, SIGKILL) == 0);
    (void)waitpid(op_pid, NULL, 0);
    g_op_pid = -1;

    uint64_t lockout_elapsed = 0u;
    bool locked_out = false;
    for (int i = 0; i < 80; ++i) {
        sleep_ms(5u);
        if (query_sim_status(ctrl_port, status, sizeof(status)) &&
            strstr(status, "STATE=FAULT_LOCKOUT") != NULL &&
            strstr(status, "THR=0") != NULL) {
            lockout_elapsed = now_ms() - t_kill;
            locked_out = true;
            break;
        }
    }
    CHECK(locked_out);
    /* Must lock out within <= 335 ms from kill -9 (300 ms Deadman + 10 ms sim step + OS poll) */
    CHECK(lockout_elapsed <= 335u);

    /* TC-POC-03: Reconnect fresh operator sending heartbeats + ARM + START -> MUST remain locked out! */
    cada_client_config_t cfg = {
        .host = "127.0.0.1",
        .port = udp_port,
        .heartbeat_ms = CADA_HEARTBEAT_PERIOD_MS,
        .source = CADA_SRC_OPERATOR,
        .csv_log_path = NULL
    };
    cada_client_t *cli2 = cada_client_create(&cfg);
    CHECK(cli2 != NULL && cada_client_start(cli2));
    sleep_ms(250u);
    cada_client_send_action(cli2, CADA_ACT_ARM, 800, 0);
    cada_client_send_action(cli2, CADA_ACT_START, 800, 0);
    sleep_ms(150u);

    cada_client_snapshot_t snap;
    cada_client_get_snapshot(cli2, &snap);
    CHECK(snap.connected);
    CHECK(snap.last_telem.fsm_state == CADA_STATE_FAULT_LOCKOUT);
    CHECK((snap.last_telem.fault_flags & CADA_FAULT_DEADMAN) != 0u);
    CHECK(snap.last_telem.applied_throttle_permille == 0);

    /* Explicit CLEAR_FAULT -> ARM -> START restores controlled motion */
    cada_client_send_action(cli2, CADA_ACT_CLEAR_FAULT, 0, 0);
    sleep_ms(120u);
    cada_client_get_snapshot(cli2, &snap);
    CHECK(snap.last_telem.fsm_state == CADA_STATE_DISARMED);

    cada_client_send_action(cli2, CADA_ACT_ARM, 0, 0);
    sleep_ms(120u);
    cada_client_send_action(cli2, CADA_ACT_START, 400, 0);
    for (int i = 0; i < 30; ++i) {
        cada_client_set_drive(cli2, 400, 0, 0, 0u);
        sleep_ms(20u);
        cada_client_get_snapshot(cli2, &snap);
        if (snap.last_telem.fsm_state == CADA_STATE_RUNNING &&
            snap.last_telem.applied_throttle_permille == 400) {
            break;
        }
    }
    CHECK(snap.last_telem.fsm_state == CADA_STATE_RUNNING);
    CHECK(snap.last_telem.applied_throttle_permille == 400);

    /* UI freeze liveness check (B2): stop calling cada_client_set_drive -> drive auto-zeros while link stays alive */
    sleep_ms(280u);
    for (int i = 0; i < 20; ++i) {
        sleep_ms(25u);
        cada_client_get_snapshot(cli2, &snap);
        if (snap.last_telem.applied_throttle_permille == 0) {
            break;
        }
    }
    CHECK(snap.connected);
    CHECK(snap.last_telem.applied_throttle_permille == 0);
    CHECK(snap.rx_crc_errors == 0u);

    cada_client_destroy(cli2);
    cleanup_children();

    printf(
        "CLIENT & DEADMAN INTEGRATION TEST PASSED (kill -9 -> FAULT_LOCKOUT in %llu ms)\n",
        (unsigned long long)lockout_elapsed
    );
    return 0;
}
