#include "ampere_gpu_pipeline.h"

#ifndef GL_GLEXT_PROTOTYPES
#define GL_GLEXT_PROTOTYPES 1
#endif
#include <GL/gl.h>

#include <cuda_gl_interop.h>
#include <cuda_runtime.h>
#include <nvjpeg.h>

#include <cstdio>
#include <cstring>

namespace {

struct MarkerAccum {
    unsigned int count;
    unsigned int sum_x;
    unsigned int sum_y;
    int          min_x;
    int          min_y;
    int          max_x;
    int          max_y;
};

__global__ void reset_marker_accum_kernel(MarkerAccum *acc, int w, int h) {
    if (threadIdx.x == 0 && blockIdx.x == 0) {
        acc->count = 0u;
        acc->sum_x = 0u;
        acc->sum_y = 0u;
        acc->min_x = w;
        acc->min_y = h;
        acc->max_x = 0;
        acc->max_y = 0;
    }
}

__global__ void planar_rgb_to_rgba_and_detect_kernel(
    const uint8_t * __restrict__ r_plane,
    const uint8_t * __restrict__ g_plane,
    const uint8_t * __restrict__ b_plane,
    int pitch_r,
    int pitch_g,
    int pitch_b,
    uchar4 * __restrict__ rgba_out,
    int out_pitch_elems,
    int width,
    int height,
    MarkerAccum * __restrict__ acc
) {
    const int x = blockIdx.x * blockDim.x + threadIdx.x;
    const int y = blockIdx.y * blockDim.y + threadIdx.y;
    if (x >= width || y >= height) {
        return;
    }

    const uint8_t r = r_plane[y * pitch_r + x];
    const uint8_t g = g_plane[y * pitch_g + x];
    const uint8_t b = b_plane[y * pitch_b + x];

    /* Detect high-saturation warm yellow docking fiducial in VRAM (pre-TensorRT stage) */
    if (r > 200u && g > 180u && b < 90u) {
        atomicAdd(&acc->count, 1u);
        atomicAdd(&acc->sum_x, (unsigned int)x);
        atomicAdd(&acc->sum_y, (unsigned int)y);
        atomicMin(&acc->min_x, x);
        atomicMin(&acc->min_y, y);
        atomicMax(&acc->max_x, x);
        atomicMax(&acc->max_y, y);
    }

    rgba_out[y * out_pitch_elems + x] = make_uchar4(r, g, b, 255u);
}

__global__ void draw_bbox_overlay_kernel(
    uchar4 * __restrict__ rgba,
    int pitch_elems,
    int width,
    int height,
    const MarkerAccum * __restrict__ acc
) {
    if (acc->count < 64u) {
        return;
    }
    const int x0 = max(0, acc->min_x - 4);
    const int y0 = max(0, acc->min_y - 4);
    const int x1 = min(width - 1, acc->max_x + 4);
    const int y1 = min(height - 1, acc->max_y + 4);

    const int idx = blockIdx.x * blockDim.x + threadIdx.x;
    const int span_x = x1 - x0 + 1;
    const int span_y = y1 - y0 + 1;

    if (idx < span_x) {
        const int x = x0 + idx;
        rgba[y0 * pitch_elems + x] = make_uchar4(40u, 255u, 120u, 255u);
        if (y0 + 1 < height) {
            rgba[(y0 + 1) * pitch_elems + x] = make_uchar4(40u, 255u, 120u, 255u);
        }
        rgba[y1 * pitch_elems + x] = make_uchar4(40u, 255u, 120u, 255u);
        if (y1 - 1 >= 0) {
            rgba[(y1 - 1) * pitch_elems + x] = make_uchar4(40u, 255u, 120u, 255u);
        }
    }
    if (idx < span_y) {
        const int y = y0 + idx;
        rgba[y * pitch_elems + x0] = make_uchar4(40u, 255u, 120u, 255u);
        if (x0 + 1 < width) {
            rgba[y * pitch_elems + (x0 + 1)] = make_uchar4(40u, 255u, 120u, 255u);
        }
        rgba[y * pitch_elems + x1] = make_uchar4(40u, 255u, 120u, 255u);
        if (x1 - 1 >= 0) {
            rgba[y * pitch_elems + (x1 - 1)] = make_uchar4(40u, 255u, 120u, 255u);
        }
    }
}

} // namespace

struct AmpereGpuPipeline::Impl {
    bool                  available = false;
    char                  dev_name[300] = "unavailable";
    cudaStream_t          stream = nullptr;
    cudaEvent_t           ev_start = nullptr;
    cudaEvent_t           ev_stop = nullptr;
    nvjpegHandle_t        nvjpeg_handle = nullptr;
    nvjpegJpegState_t     nvjpeg_state = nullptr;

    int                   alloc_w = 0;
    int                   alloc_h = 0;
    uint8_t              *d_planes[3] = {nullptr, nullptr, nullptr};
    size_t                plane_pitch[3] = {0, 0, 0};
    uchar4               *d_rgba = nullptr;
    size_t                rgba_pitch_bytes = 0;
    MarkerAccum          *d_accum = nullptr;

    unsigned int          registered_tex = 0;
    int                   registered_w = 0;
    int                   registered_h = 0;
    cudaGraphicsResource *gl_resource = nullptr;
    bool                  gl_interop_rejected = false;
};

AmpereGpuPipeline::AmpereGpuPipeline() : impl_(new Impl()) {}

AmpereGpuPipeline::~AmpereGpuPipeline() {
    shutdown();
    delete impl_;
}

bool AmpereGpuPipeline::init() {
    if (impl_->available) {
        return true;
    }
    int dev_count = 0;
    if (cudaGetDeviceCount(&dev_count) != cudaSuccess || dev_count <= 0) {
        return false;
    }
    if (cudaSetDevice(0) != cudaSuccess) {
        return false;
    }
    cudaDeviceProp prop{};
    if (cudaGetDeviceProperties(&prop, 0) != cudaSuccess) {
        return false;
    }
    std::snprintf(
        impl_->dev_name,
        sizeof(impl_->dev_name),
        "%s (SM %d.%d)",
        prop.name,
        prop.major,
        prop.minor
    );

    if (cudaStreamCreateWithFlags(&impl_->stream, cudaStreamNonBlocking) != cudaSuccess) {
        return false;
    }
    if (cudaEventCreate(&impl_->ev_start) != cudaSuccess ||
        cudaEventCreate(&impl_->ev_stop) != cudaSuccess) {
        shutdown();
        return false;
    }
    if (nvjpegCreateSimple(&impl_->nvjpeg_handle) != NVJPEG_STATUS_SUCCESS ||
        nvjpegJpegStateCreate(impl_->nvjpeg_handle, &impl_->nvjpeg_state) != NVJPEG_STATUS_SUCCESS) {
        shutdown();
        return false;
    }
    if (cudaMalloc(&impl_->d_accum, sizeof(MarkerAccum)) != cudaSuccess) {
        shutdown();
        return false;
    }

    impl_->available = true;
    return true;
}

void AmpereGpuPipeline::shutdown() {
    if (impl_->gl_resource != nullptr) {
        (void)cudaGraphicsUnregisterResource(impl_->gl_resource);
        impl_->gl_resource = nullptr;
    }
    impl_->registered_tex = 0;
    impl_->gl_interop_rejected = false;

    for (int i = 0; i < 3; ++i) {
        if (impl_->d_planes[i] != nullptr) {
            (void)cudaFree(impl_->d_planes[i]);
            impl_->d_planes[i] = nullptr;
        }
    }
    if (impl_->d_rgba != nullptr) {
        (void)cudaFree(impl_->d_rgba);
        impl_->d_rgba = nullptr;
    }
    if (impl_->d_accum != nullptr) {
        (void)cudaFree(impl_->d_accum);
        impl_->d_accum = nullptr;
    }
    if (impl_->nvjpeg_state != nullptr) {
        (void)nvjpegJpegStateDestroy(impl_->nvjpeg_state);
        impl_->nvjpeg_state = nullptr;
    }
    if (impl_->nvjpeg_handle != nullptr) {
        (void)nvjpegDestroy(impl_->nvjpeg_handle);
        impl_->nvjpeg_handle = nullptr;
    }
    if (impl_->ev_start != nullptr) {
        (void)cudaEventDestroy(impl_->ev_start);
        impl_->ev_start = nullptr;
    }
    if (impl_->ev_stop != nullptr) {
        (void)cudaEventDestroy(impl_->ev_stop);
        impl_->ev_stop = nullptr;
    }
    if (impl_->stream != nullptr) {
        (void)cudaStreamDestroy(impl_->stream);
        impl_->stream = nullptr;
    }
    impl_->alloc_w = 0;
    impl_->alloc_h = 0;
    impl_->available = false;
}

bool AmpereGpuPipeline::is_available() const {
    return impl_->available;
}

const char *AmpereGpuPipeline::device_name() const {
    return impl_->dev_name;
}

AmpereDecodeResult AmpereGpuPipeline::decode_and_present(
    const uint8_t *jpeg_data,
    size_t jpeg_size,
    unsigned int gl_tex,
    uint8_t *host_rgba_fallback,
    size_t host_rgba_cap
) {
    AmpereDecodeResult res{};
    if (!impl_->available || jpeg_data == nullptr || jpeg_size == 0u) {
        return res;
    }

    int ncomp = 0;
    nvjpegChromaSubsampling_t subsampling{};
    int widths[NVJPEG_MAX_COMPONENT] = {0};
    int heights[NVJPEG_MAX_COMPONENT] = {0};
    if (nvjpegGetImageInfo(
            impl_->nvjpeg_handle,
            jpeg_data,
            jpeg_size,
            &ncomp,
            &subsampling,
            widths,
            heights
        ) != NVJPEG_STATUS_SUCCESS) {
        return res;
    }

    const int w = widths[0];
    const int h = heights[0];
    if (w <= 0 || h <= 0 || w > 4096 || h > 4096) {
        return res;
    }

    if (w != impl_->alloc_w || h != impl_->alloc_h) {
        impl_->alloc_w = 0;
        impl_->alloc_h = 0;
        for (int i = 0; i < 3; ++i) {
            if (impl_->d_planes[i] != nullptr) {
                (void)cudaFree(impl_->d_planes[i]);
                impl_->d_planes[i] = nullptr;
            }
            if (cudaMallocPitch(&impl_->d_planes[i], &impl_->plane_pitch[i], (size_t)w, (size_t)h) != cudaSuccess) {
                return res;
            }
        }
        if (impl_->d_rgba != nullptr) {
            (void)cudaFree(impl_->d_rgba);
            impl_->d_rgba = nullptr;
        }
        if (cudaMallocPitch(&impl_->d_rgba, &impl_->rgba_pitch_bytes, (size_t)w * sizeof(uchar4), (size_t)h) != cudaSuccess) {
            return res;
        }
        impl_->alloc_w = w;
        impl_->alloc_h = h;
    }

    (void)cudaEventRecord(impl_->ev_start, impl_->stream);

    nvjpegImage_t nv_img{};
    for (int i = 0; i < 3; ++i) {
        nv_img.channel[i] = impl_->d_planes[i];
        nv_img.pitch[i] = impl_->plane_pitch[i];
    }

    if (nvjpegDecode(
            impl_->nvjpeg_handle,
            impl_->nvjpeg_state,
            jpeg_data,
            jpeg_size,
            NVJPEG_OUTPUT_RGB,
            &nv_img,
            impl_->stream
        ) != NVJPEG_STATUS_SUCCESS) {
        return res;
    }

    reset_marker_accum_kernel<<<1, 1, 0, impl_->stream>>>(impl_->d_accum, w, h);

    const dim3 block(16, 16);
    const dim3 grid((unsigned int)((w + 15) / 16), (unsigned int)((h + 15) / 16));
    const int out_pitch_elems = (int)(impl_->rgba_pitch_bytes / sizeof(uchar4));
    planar_rgb_to_rgba_and_detect_kernel<<<grid, block, 0, impl_->stream>>>(
        impl_->d_planes[0],
        impl_->d_planes[1],
        impl_->d_planes[2],
        (int)impl_->plane_pitch[0],
        (int)impl_->plane_pitch[1],
        (int)impl_->plane_pitch[2],
        impl_->d_rgba,
        out_pitch_elems,
        w,
        h,
        impl_->d_accum
    );

    const int max_span = (w > h) ? w : h;
    draw_bbox_overlay_kernel<<<(unsigned int)((max_span + 255) / 256), 256, 0, impl_->stream>>>(
        impl_->d_rgba,
        out_pitch_elems,
        w,
        h,
        impl_->d_accum
    );

    bool did_zerocopy = false;
    if (gl_tex != 0u && !impl_->gl_interop_rejected) {
        if (impl_->registered_tex != gl_tex || impl_->registered_w != w || impl_->registered_h != h) {
            if (impl_->gl_resource != nullptr) {
                (void)cudaGraphicsUnregisterResource(impl_->gl_resource);
                impl_->gl_resource = nullptr;
            }
            cudaError_t reg_err = cudaGraphicsGLRegisterImage(
                &impl_->gl_resource,
                gl_tex,
                GL_TEXTURE_2D,
                cudaGraphicsRegisterFlagsWriteDiscard
            );
            if (reg_err == cudaSuccess) {
                impl_->registered_tex = gl_tex;
                impl_->registered_w = w;
                impl_->registered_h = h;
            } else {
                (void)cudaGetLastError(); /* clear sticky error on Optimus iGPU GL context */
                impl_->gl_interop_rejected = true;
            }
        }

        if (impl_->gl_resource != nullptr) {
            if (cudaGraphicsMapResources(1, &impl_->gl_resource, impl_->stream) == cudaSuccess) {
                cudaArray_t cu_arr = nullptr;
                if (cudaGraphicsSubResourceGetMappedArray(&cu_arr, impl_->gl_resource, 0, 0) == cudaSuccess) {
                    if (cudaMemcpy2DToArrayAsync(
                            cu_arr,
                            0,
                            0,
                            impl_->d_rgba,
                            impl_->rgba_pitch_bytes,
                            (size_t)w * sizeof(uchar4),
                            (size_t)h,
                            cudaMemcpyDeviceToDevice,
                            impl_->stream
                        ) == cudaSuccess) {
                        did_zerocopy = true;
                    }
                }
                (void)cudaGraphicsUnmapResources(1, &impl_->gl_resource, impl_->stream);
            }
        }
    }

    if (!did_zerocopy && host_rgba_fallback != nullptr &&
        host_rgba_cap >= (size_t)w * (size_t)h * 4u) {
        (void)cudaMemcpy2DAsync(
            host_rgba_fallback,
            (size_t)w * 4u,
            impl_->d_rgba,
            impl_->rgba_pitch_bytes,
            (size_t)w * 4u,
            (size_t)h,
            cudaMemcpyDeviceToHost,
            impl_->stream
        );
    }

    MarkerAccum host_acc{};
    (void)cudaMemcpyAsync(
        &host_acc,
        impl_->d_accum,
        sizeof(MarkerAccum),
        cudaMemcpyDeviceToHost,
        impl_->stream
    );

    (void)cudaEventRecord(impl_->ev_stop, impl_->stream);
    (void)cudaEventSynchronize(impl_->ev_stop);

    float ms = 0.0f;
    (void)cudaEventElapsedTime(&ms, impl_->ev_start, impl_->ev_stop);

    res.ok = true;
    res.used_gl_zerocopy = did_zerocopy;
    res.width = w;
    res.height = h;
    res.gpu_time_ms = ms;
    if (host_acc.count >= 64u) {
        res.marker_box.valid = true;
        res.marker_box.x_min = host_acc.min_x;
        res.marker_box.y_min = host_acc.min_y;
        res.marker_box.x_max = host_acc.max_x;
        res.marker_box.y_max = host_acc.max_y;
        res.marker_box.confidence = 0.95f;
    }
    return res;
}
