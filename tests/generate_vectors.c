#include "cada_proto.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void hex_encode(const uint8_t *buf, size_t len, char *out) {
    static const char hex[] = "0123456789abcdef";
    for (size_t i = 0; i < len; ++i) {
        out[i * 2u] = hex[(buf[i] >> 4u) & 0x0Fu];
        out[i * 2u + 1u] = hex[buf[i] & 0x0Fu];
    }
    out[len * 2u] = '\0';
}

static int write_bin_file(const char *dir, const char *name, const uint8_t *buf, size_t len) {
    char path[512];
    snprintf(path, sizeof(path), "%s/%s", dir, name);
    FILE *fp = fopen(path, "wb");
    if (fp == NULL) {
        perror(path);
        return -1;
    }
    if (fwrite(buf, 1u, len, fp) != len) {
        fclose(fp);
        return -1;
    }
    fclose(fp);
    return 0;
}

int main(int argc, char **argv) {
    const char *out_dir = (argc > 1) ? argv[1] : "tests/vectors";
    char manifest_path[512];
    snprintf(manifest_path, sizeof(manifest_path), "%s/manifest.tsv", out_dir);
    FILE *mf = fopen(manifest_path, "w");
    if (mf == NULL) {
        perror(manifest_path);
        return 1;
    }
    fprintf(mf, "# kind\tfilename\tfields\thex\tcrc16\n");

    const cada_cmd_frame_t cmd_cases[] = {
        {0, 0, 0, 1u, 100u, CADA_ACT_HEARTBEAT, CADA_SRC_OPERATOR, 0, 0, 0, 0u, 0u, 0u},
        {0, 0, 0, 2u, 200u, CADA_ACT_ARM, CADA_SRC_OPERATOR, 0, 0, -10, CADA_CMD_FLAG_HEADLIGHT, 0u, 0u},
        {0, 0, 0, 42u, 4250u, CADA_ACT_START, CADA_SRC_OPERATOR, 600, -350, 15, 0u, 0u, 0u},
        {0, 0, 0, 43u, 7350u, CADA_ACT_START, CADA_SRC_AUTOPILOT, -600, 1000, -30, CADA_CMD_FLAG_GUARD, 0u, 0u},
        {0, 0, 0, 99u, 9900u, CADA_ACT_ESTOP, CADA_SRC_OPERATOR, 0, 0, 0, 0u, 0u, 0u},
        {0, 0, 0, 100u, 10500u, CADA_ACT_CLEAR_FAULT, CADA_SRC_OPERATOR, 0, 0, 0, 0u, 0u, 0u},
    };

    for (size_t i = 0; i < sizeof(cmd_cases) / sizeof(cmd_cases[0]); ++i) {
        cada_cmd_frame_t c = cmd_cases[i];
        uint8_t wire[CADA_CMD_FRAME_SIZE];
        cada_cmd_encode(&c, wire);

        char fname[64];
        snprintf(fname, sizeof(fname), "cmd_%02zu.bin", i);
        if (write_bin_file(out_dir, fname, wire, sizeof(wire)) != 0) {
            fclose(mf);
            return 1;
        }
        char hex[CADA_CMD_FRAME_SIZE * 2u + 1u];
        hex_encode(wire, sizeof(wire), hex);
        fprintf(
            mf,
            "CMD\t%s\tseq=%u,client_ms=%u,action=%u,source=%u,thr=%d,steer=%d,tilt=%d,flags=%u\t%s\t0x%04x\n",
            fname,
            c.seq,
            c.client_ms,
            (unsigned)c.action,
            (unsigned)c.source,
            (int)c.throttle_permille,
            (int)c.steer_permille,
            (int)c.cam_tilt_deg,
            (unsigned)c.flags,
            hex,
            (unsigned)c.crc16
        );
    }

    const cada_telem_frame_t tlm_cases[] = {
        {0, 0, 0, 1u, 120u, 100u, CADA_STATE_DISARMED, CADA_SRC_OPERATOR, CADA_FAULT_NONE,
         0, 0, 3920u, 108, -48, CADA_SURF_TILE, 0u, 850u, 1200u, 0u, 245,
         (uint16_t)(CADA_STATUS_INA_OK | CADA_STATUS_OLED_OK), 0u, 0u},
        {0, 0, 0, 15u, 4500u, 4400u, CADA_STATE_RUNNING, CADA_SRC_OPERATOR, CADA_FAULT_NONE,
         600, -350, 3680u, 412, -55, CADA_SURF_LAMINATE, 1u, 420u, 980u, 184u, 263,
         (uint16_t)(CADA_STATUS_INA_OK | CADA_STATUS_OLED_OK | CADA_STATUS_STEER_HOLD_LIM), 0u, 0u},
        {0, 0, 0, 19u, 4900u, 4500u, CADA_STATE_FAULT_LOCKOUT, CADA_SRC_OPERATOR,
         (uint16_t)(CADA_FAULT_OVERCURRENT | CADA_FAULT_DEADMAN),
         0, 0, 3210u, 835, -67, CADA_SURF_SLIP, 3u, 150u, 0xFFFFu, 205u, 291,
         (uint16_t)(CADA_STATUS_INA_OK | CADA_STATUS_BARRIER_FRONT), 0u, 0u},
        {0, 0, 0, 80u, 60000u, 59900u, CADA_STATE_DISARMED, CADA_SRC_DOCKING, CADA_FAULT_NONE,
         0, 0, 4180u, -185, -42, CADA_SURF_TILE, 0u, 195u, 1500u, 1024u, 275,
         (uint16_t)(CADA_STATUS_INA_OK | CADA_STATUS_OLED_OK | CADA_STATUS_CHARGING), 0u, 0u},
    };

    for (size_t i = 0; i < sizeof(tlm_cases) / sizeof(tlm_cases[0]); ++i) {
        cada_telem_frame_t t = tlm_cases[i];
        uint8_t wire[CADA_TELEM_FRAME_SIZE];
        cada_telem_encode(&t, wire);

        char fname[64];
        snprintf(fname, sizeof(fname), "telem_%02zu.bin", i);
        if (write_bin_file(out_dir, fname, wire, sizeof(wire)) != 0) {
            fclose(mf);
            return 1;
        }
        char hex[CADA_TELEM_FRAME_SIZE * 2u + 1u];
        hex_encode(wire, sizeof(wire), hex);
        fprintf(
            mf,
            "TELEM\t%s\tseq=%u,uptime_ms=%u,echo_ms=%u,state=%u,src=%u,fault=%u,thr=%d,steer=%d,vsys=%u,isys=%d,rssi=%d,surf=%u,perr=%u,rf=%u,rr=%u,pulses=%u,temp=%d,sflags=%u\t%s\t0x%04x\n",
            fname,
            t.seq,
            t.uptime_ms,
            t.echo_client_ms,
            (unsigned)t.fsm_state,
            (unsigned)t.active_source,
            (unsigned)t.fault_flags,
            (int)t.applied_throttle_permille,
            (int)t.applied_steer_permille,
            (unsigned)t.vsys_mv,
            (int)t.isys_ma,
            (int)t.rssi_dbm,
            (unsigned)t.surface_class,
            (unsigned)t.proto_err_count,
            (unsigned)t.range_front_mm,
            (unsigned)t.range_rear_mm,
            t.wheel_pulses,
            (int)t.temp_deci_c,
            (unsigned)t.status_flags,
            hex,
            (unsigned)t.crc16
        );
    }

    fclose(mf);
    printf("Generated %zu CMD + %zu TELEM vectors in %s\n",
           sizeof(cmd_cases) / sizeof(cmd_cases[0]),
           sizeof(tlm_cases) / sizeof(tlm_cases[0]),
           out_dir);
    return 0;
}
