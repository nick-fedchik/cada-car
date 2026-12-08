#ifndef CADA_AMPERE_GPU_PIPELINE_H
#define CADA_AMPERE_GPU_PIPELINE_H

#include <cstddef>
#include <cstdint>

struct AmpereTargetBox {
    bool  valid;
    int   x_min;
    int   y_min;
    int   x_max;
    int   y_max;
    float confidence;
};

struct AmpereDecodeResult {
    bool            ok;
    bool            used_gl_zerocopy;
    bool            used_tensorrt;
    int             width;
    int             height;
    float           gpu_time_ms;
    AmpereTargetBox marker_box;
    AmpereTargetBox obstacle_box;
    AmpereTargetBox pet_box;
};

class AmpereGpuPipeline {
public:
    AmpereGpuPipeline();
    ~AmpereGpuPipeline();

    AmpereGpuPipeline(const AmpereGpuPipeline &) = delete;
    AmpereGpuPipeline &operator=(const AmpereGpuPipeline &) = delete;

    bool init();
    void shutdown();

    bool is_available() const;
    bool has_tensorrt() const;
    const char *device_name() const;

    /* Decode JPEG on NVIDIA Ampere GPU via nvJPEG, detect fiducial marker in CUDA,
       and either copy directly into gl_tex (CUDA-OpenGL zero-copy interop) or,
       if GL runs on another adapter (Optimus iGPU), DMA into host_rgba_fallback. */
    AmpereDecodeResult decode_and_present(
        const uint8_t *jpeg_data,
        size_t jpeg_size,
        unsigned int gl_tex,
        uint8_t *host_rgba_fallback,
        size_t host_rgba_cap
    );

private:
    struct Impl;
    Impl *impl_;
};

#endif /* CADA_AMPERE_GPU_PIPELINE_H */
