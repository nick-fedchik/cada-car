#include "cada_surface_ml.h"
#include "cada_surface_weights.h"

#include <string.h>

static int8_t clamp_s8(int32_t v) {
    if (v < -127) {
        return -127;
    }
    if (v > 127) {
        return 127;
    }
    return (int8_t)v;
}

static int8_t relu_shift_s8(int32_t acc, unsigned rshift) {
    if (acc <= 0) {
        return 0;
    }
    const int32_t rounded = (acc + (1 << (rshift - 1u))) >> rshift;
    return (rounded > 127) ? 127 : (int8_t)rounded;
}

static int32_t abs_s32(int32_t v) {
    return (v < 0) ? -v : v;
}

void cada_surface_quantize_window(const cada_sensor_sample_t window[CADA_ML_WINDOW_LEN],
                                  int16_t applied_throttle_permille,
                                  int8_t out_tensor[CADA_ML_WINDOW_LEN][CADA_ML_IN_CHANNELS]) {
    const int32_t thr_abs = abs_s32((int32_t)applied_throttle_permille);
    const int8_t thr_q = clamp_s8(((thr_abs * 240) / 1000) - 120);

    for (size_t t = 0u; t < CADA_ML_WINDOW_LEN; ++t) {
        const cada_sensor_sample_t *s = &window[t];
        const int32_t ax = (int32_t)s->accel_mg[0];
        const int32_t ay = (int32_t)s->accel_mg[1];
        const int32_t az_dyn = (int32_t)s->accel_mg[2] - 1000; /* subtract 1g gravity */
        const int32_t gz = (int32_t)s->gyro_mdps[2];
        const int32_t cur = (int32_t)s->isys_ma;
        const int32_t wd = (int32_t)s->wheel_delta;
        const int32_t prev_az_dyn = (t > 0u) ? ((int32_t)window[t - 1u].accel_mg[2] - 1000) : az_dyn;
        const int32_t az_jerk = abs_s32(az_dyn - prev_az_dyn);

        /* Channel 0: |throttle| [-120..+120] */
        out_tensor[t][0] = thr_q;
        /* Channel 1: traction current (0..800 mA -> -120..+120) */
        out_tensor[t][1] = clamp_s8(((cur * 240) / 800) - 120);
        /* Channel 2: wheel pulse delta per tick (0..8 -> -120..+120) */
        out_tensor[t][2] = clamp_s8((wd * 30) - 120);
        /* Channel 3: longitudinal |accel_x| (0..500 mg -> -120..+120) */
        out_tensor[t][3] = clamp_s8(((abs_s32(ax) * 240) / 500) - 120);
        /* Channel 4: lateral |accel_y| (0..400 mg -> -120..+120) */
        out_tensor[t][4] = clamp_s8(((abs_s32(ay) * 240) / 400) - 120);
        /* Channel 5: vertical |accel_z - 1g| vibration amplitude (0..600 mg -> -120..+120) */
        out_tensor[t][5] = clamp_s8(((abs_s32(az_dyn) * 240) / 600) - 120);
        /* Channel 6: vertical step jerk |d(accel_z)| for tile grout joints (0..600 mg -> -120..+120) */
        out_tensor[t][6] = clamp_s8(((az_jerk * 240) / 600) - 120);
        /* Channel 7: kinematic slip residual (high wheel pulses minus longitudinal accel & yaw) */
        const int32_t slip_raw = (wd * 36) - ((abs_s32(ax) * 120) / 300) - ((abs_s32(gz) * 40) / 20000);
        out_tensor[t][7] = clamp_s8(slip_raw - 40);
    }
}

void cada_surface_infer_int8(const int8_t *input_flat,
                             cada_surface_ml_result_t *out) {
    if (input_flat == NULL || out == NULL) {
        return;
    }

    /* Static-sized stack scratch buffers (< 700 bytes total, zero heap) */
    int8_t h1[14][CADA_ML_CONV1_OUT];
    int32_t pool2[CADA_ML_CONV2_OUT];
    int8_t h2_avg[CADA_ML_CONV2_OUT];
    int8_t h3[CADA_ML_DENSE1_OUT];

    /* Layer 1: Conv1D(in=8, out=32, k=3), valid -> T=14 */
    for (size_t t = 0u; t < 14u; ++t) {
        for (size_t oc = 0u; oc < CADA_ML_CONV1_OUT; ++oc) {
            int32_t acc = CADA_ML_CONV1_B[oc];
            const size_t w_base = oc * (3u * CADA_ML_IN_CHANNELS);
            for (size_t k = 0u; k < 3u; ++k) {
                const size_t k_off = w_base + k * CADA_ML_IN_CHANNELS;
                const size_t in_off = (t + k) * CADA_ML_IN_CHANNELS;
                for (size_t ic = 0u; ic < CADA_ML_IN_CHANNELS; ++ic) {
                    acc += (int32_t)input_flat[in_off + ic] * (int32_t)CADA_ML_CONV1_W[k_off + ic];
                }
            }
            h1[t][oc] = relu_shift_s8(acc, CADA_ML_CONV1_SHIFT);
        }
    }

    /* Layer 2: Conv1D(in=32, out=96, k=3), valid -> T=12, fused with Global Average Pool */
    memset(pool2, 0, sizeof(pool2));
    for (size_t t = 0u; t < 12u; ++t) {
        for (size_t oc = 0u; oc < CADA_ML_CONV2_OUT; ++oc) {
            int32_t acc = CADA_ML_CONV2_B[oc];
            const size_t w_base = oc * (3u * CADA_ML_CONV1_OUT);
            for (size_t k = 0u; k < 3u; ++k) {
                const size_t k_off = w_base + k * CADA_ML_CONV1_OUT;
                for (size_t ic = 0u; ic < CADA_ML_CONV1_OUT; ++ic) {
                    acc += (int32_t)h1[t + k][ic] * (int32_t)CADA_ML_CONV2_W[k_off + ic];
                }
            }
            pool2[oc] += (int32_t)relu_shift_s8(acc, CADA_ML_CONV2_SHIFT);
        }
    }

    /* Fixed-point reciprocal ~1/12 (341/4096 = 0.083252) on [0..1524], matches Python trainer */
    for (size_t oc = 0u; oc < CADA_ML_CONV2_OUT; ++oc) {
        const int32_t avg = (pool2[oc] * 341 + 2048) >> 12;
        h2_avg[oc] = clamp_s8(avg);
    }

    /* Layer 3: Dense(96 -> 64) + ReLU */
    for (size_t o = 0u; o < CADA_ML_DENSE1_OUT; ++o) {
        int32_t acc = CADA_ML_DENSE1_B[o];
        const size_t w_base = o * CADA_ML_CONV2_OUT;
        for (size_t i = 0u; i < CADA_ML_CONV2_OUT; ++i) {
            acc += (int32_t)h2_avg[i] * (int32_t)CADA_ML_DENSE1_W[w_base + i];
        }
        h3[o] = relu_shift_s8(acc, CADA_ML_DENSE1_SHIFT);
    }

    /* Layer 4: Dense(64 -> 4) linear logits */
    int32_t best_logit = -2147483647;
    int32_t second_logit = -2147483647;
    size_t best_idx = 0u;

    for (size_t c = 0u; c < CADA_ML_NUM_CLASSES; ++c) {
        int32_t acc = CADA_ML_DENSE2_B[c];
        const size_t w_base = c * CADA_ML_DENSE1_OUT;
        for (size_t i = 0u; i < CADA_ML_DENSE1_OUT; ++i) {
            acc += (int32_t)h3[i] * (int32_t)CADA_ML_DENSE2_W[w_base + i];
        }
        out->logits[c] = acc;
        if (acc > best_logit) {
            second_logit = best_logit;
            best_logit = acc;
            best_idx = c;
        } else if (acc > second_logit) {
            second_logit = acc;
        }
    }

    /* Map 0..3 -> CADA_SURF_TILE(1) .. CADA_SURF_SLIP(4) */
    out->predicted_surface = (cada_surface_t)(best_idx + 1u);
    const int32_t margin = best_logit - second_logit;
    const int32_t conf = 50 + (margin >> 8);
    if (conf < 50) {
        out->confidence_pct = 50u;
    } else if (conf > 99) {
        out->confidence_pct = 99u;
    } else {
        out->confidence_pct = (uint8_t)conf;
    }
}

bool cada_surface_classify_ring(const cada_sensor_ring_t *ring,
                                int16_t applied_throttle_permille,
                                cada_surface_ml_result_t *out) {
    if (ring == NULL || out == NULL || ring->count < CADA_ML_WINDOW_LEN) {
        return false;
    }
    if (abs_s32((int32_t)applied_throttle_permille) < 120) {
        memset(out, 0, sizeof(*out));
        out->predicted_surface = CADA_SURF_UNKNOWN;
        return true;
    }

    cada_sensor_sample_t window[CADA_ML_WINDOW_LEN];
    const uint16_t start = (uint16_t)((ring->head + CADA_SENSOR_RING_CAPACITY - CADA_ML_WINDOW_LEN) %
                                      CADA_SENSOR_RING_CAPACITY);
    for (size_t i = 0u; i < CADA_ML_WINDOW_LEN; ++i) {
        const uint16_t idx = (uint16_t)((start + i) % CADA_SENSOR_RING_CAPACITY);
        window[i] = ring->samples[idx];
    }

    int8_t tensor[CADA_ML_WINDOW_LEN][CADA_ML_IN_CHANNELS];
    cada_surface_quantize_window(window, applied_throttle_permille, tensor);
    cada_surface_infer_int8(&tensor[0][0], out);
    return true;
}

size_t cada_surface_model_flash_bytes(void) {
    return sizeof(CADA_ML_CONV1_W) + sizeof(CADA_ML_CONV1_B) +
           sizeof(CADA_ML_CONV2_W) + sizeof(CADA_ML_CONV2_B) +
           sizeof(CADA_ML_DENSE1_W) + sizeof(CADA_ML_DENSE1_B) +
           sizeof(CADA_ML_DENSE2_W) + sizeof(CADA_ML_DENSE2_B);
}

void cada_surface_tracker_init(cada_surface_tracker_t *trk) {
    if (trk == NULL) {
        return;
    }
    trk->consecutive_slip_windows = 0u;
    trk->stable_surface = CADA_SURF_UNKNOWN;
}

int16_t cada_surface_apply_traction_cap(cada_surface_tracker_t *trk,
                                        cada_surface_t raw_pred,
                                        int16_t requested_throttle_permille) {
    if (trk == NULL) {
        return requested_throttle_permille;
    }
    if (raw_pred == CADA_SURF_SLIP) {
        if (trk->consecutive_slip_windows < 255u) {
            trk->consecutive_slip_windows++;
        }
    } else if (raw_pred != CADA_SURF_UNKNOWN) {
        trk->consecutive_slip_windows = 0u;
        trk->stable_surface = raw_pred;
    }

    if (trk->consecutive_slip_windows >= 2u) {
        trk->stable_surface = CADA_SURF_SLIP;
        if (requested_throttle_permille > CADA_ML_SLIP_CAP_PM) {
            return CADA_ML_SLIP_CAP_PM;
        }
        if (requested_throttle_permille < -CADA_ML_SLIP_CAP_PM) {
            return -CADA_ML_SLIP_CAP_PM;
        }
    }
    return requested_throttle_permille;
}
