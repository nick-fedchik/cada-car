#ifndef CADA_SURFACE_ML_H
#define CADA_SURFACE_ML_H

#include "cada_fsm.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    CADA_ML_WINDOW_LEN   = 16u,
    CADA_ML_IN_CHANNELS  = 8u,
    CADA_ML_CONV1_OUT    = 32u,
    CADA_ML_CONV2_OUT    = 96u,
    CADA_ML_DENSE1_OUT   = 64u,
    CADA_ML_NUM_CLASSES  = 4u, /* 0:TILE, 1:LAMINATE, 2:CARPET, 3:SLIP */
    CADA_ML_SLIP_CAP_PM  = 450 /* Max recommended throttle permille under sustained slip */
};

typedef struct {
    int32_t        logits[CADA_ML_NUM_CLASSES];
    cada_surface_t predicted_surface;
    uint8_t        confidence_pct;
} cada_surface_ml_result_t;

typedef struct {
    uint8_t        consecutive_slip_windows;
    cada_surface_t stable_surface;
} cada_surface_tracker_t;

/* Normalize a chronological 16-sample sensor window into an [16][8] INT8 tensor */
void cada_surface_quantize_window(const cada_sensor_sample_t window[CADA_ML_WINDOW_LEN],
                                  int16_t applied_throttle_permille,
                                  int8_t out_tensor[CADA_ML_WINDOW_LEN][CADA_ML_IN_CHANNELS]);

/* Pure C11 fixed-point INT8 1D-CNN + MLP inference (zero malloc, zero float, ~16.8 KiB Flash)
   input_flat points to CADA_ML_WINDOW_LEN * CADA_ML_IN_CHANNELS (128) contiguous int8_t values. */
void cada_surface_infer_int8(const int8_t *input_flat,
                             cada_surface_ml_result_t *out);

/* Extract latest 16 samples from ring buffer and classify surface/slip */
bool cada_surface_classify_ring(const cada_sensor_ring_t *ring,
                                int16_t applied_throttle_permille,
                                cada_surface_ml_result_t *out);

/* Return total Flash byte footprint of quantized INT8 model constants */
size_t cada_surface_model_flash_bytes(void);

/* Initialize hysteresis tracker for pre-FSM traction limiting (ADR-005) */
void cada_surface_tracker_init(cada_surface_tracker_t *trk);

/* Apply smooth pre-FSM throttle cap when sustained wheel slip is detected */
int16_t cada_surface_apply_traction_cap(cada_surface_tracker_t *trk,
                                        cada_surface_t raw_pred,
                                        int16_t requested_throttle_permille);

#ifdef __cplusplus
}
#endif

#endif /* CADA_SURFACE_ML_H */
