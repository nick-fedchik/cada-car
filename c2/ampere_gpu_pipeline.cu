#include "ampere_gpu_pipeline.h"

#ifndef GL_GLEXT_PROTOTYPES
#define GL_GLEXT_PROTOTYPES 1
#endif
#include <GL/gl.h>

#include <cuda_gl_interop.h>
#include <cuda_runtime.h>
#include <nvjpeg.h>

#ifdef CADA_HAVE_TENSORRT
#include <NvInfer.h>
#include <sys/stat.h>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>
#endif

#include <cstdio>
#include <cstring>

namespace {

[[maybe_unused]] constexpr int kTrtInSize = 64;
[[maybe_unused]] constexpr int kTrtOutSize = 16;
constexpr int kNumClasses = 3; /* 0: dock_marker, 1: obstacle, 2: pet */

struct MarkerAccum {
    unsigned int count;
    unsigned int sum_x;
    unsigned int sum_y;
    int          min_x;
    int          min_y;
    int          max_x;
    int          max_y;
};

struct TrtClassAccum {
    unsigned int cells[kNumClasses];
    int          min_gx[kNumClasses];
    int          min_gy[kNumClasses];
    int          max_gx[kNumClasses];
    int          max_gy[kNumClasses];
    unsigned int peak_milli[kNumClasses];
};

__global__ void reset_marker_accum_kernel(MarkerAccum *acc, int w, int h) {
    if (threadIdx.x == 0 && blockIdx.x == 0) {
        for (int c = 0; c < kNumClasses; ++c) {
            acc[c].count = 0u;
            acc[c].sum_x = 0u;
            acc[c].sum_y = 0u;
            acc[c].min_x = w;
            acc[c].min_y = h;
            acc[c].max_x = 0;
            acc[c].max_y = 0;
        }
    }
}

#ifdef CADA_HAVE_TENSORRT
__global__ void downsample_planar_rgb_to_nchw_kernel(
    const uint8_t * __restrict__ r_plane,
    const uint8_t * __restrict__ g_plane,
    const uint8_t * __restrict__ b_plane,
    int pitch_r,
    int pitch_g,
    int pitch_b,
    int src_w,
    int src_h,
    float * __restrict__ nchw_out
) {
    const int gx = blockIdx.x * blockDim.x + threadIdx.x;
    const int gy = blockIdx.y * blockDim.y + threadIdx.y;
    if (gx >= kTrtInSize || gy >= kTrtInSize) {
        return;
    }
    const int sx = min(src_w - 1, (gx * src_w + src_w / (2 * kTrtInSize)) / kTrtInSize);
    const int sy = min(src_h - 1, (gy * src_h + src_h / (2 * kTrtInSize)) / kTrtInSize);

    const float inv255 = 1.0f / 255.0f;
    const int plane_Area = kTrtInSize * kTrtInSize;
    const int idx = gy * kTrtInSize + gx;
    nchw_out[0 * plane_Area + idx] = static_cast<float>(r_plane[sy * pitch_r + sx]) * inv255;
    nchw_out[1 * plane_Area + idx] = static_cast<float>(g_plane[sy * pitch_g + sx]) * inv255;
    nchw_out[2 * plane_Area + idx] = static_cast<float>(b_plane[sy * pitch_b + sx]) * inv255;
}

__global__ void reduce_trt_class_map_kernel(
    const float * __restrict__ trt_out,
    TrtClassAccum * __restrict__ out_acc
) {
    if (threadIdx.x == 0) {
        for (int c = 0; c < kNumClasses; ++c) {
            out_acc->cells[c] = 0u;
            out_acc->min_gx[c] = kTrtOutSize;
            out_acc->min_gy[c] = kTrtOutSize;
            out_acc->max_gx[c] = -1;
            out_acc->max_gy[c] = -1;
            out_acc->peak_milli[c] = 0u;
        }
    }
    __syncthreads();

    const int cell = threadIdx.x;
    if (cell < kTrtOutSize * kTrtOutSize) {
        const int gx = cell % kTrtOutSize;
        const int gy = cell / kTrtOutSize;
        for (int c = 0; c < kNumClasses; ++c) {
            const float act = trt_out[c * (kTrtOutSize * kTrtOutSize) + cell];
            if (act > 0.16f) {
                atomicAdd(&out_acc->cells[c], 1u);
                atomicMin(&out_acc->min_gx[c], gx);
                atomicMin(&out_acc->min_gy[c], gy);
                atomicMax(&out_acc->max_gx[c], gx);
                atomicMax(&out_acc->max_gy[c], gy);
                const unsigned int milli = min(1000u, static_cast<unsigned int>(act * 1000.0f));
                atomicMax(&out_acc->peak_milli[c], milli);
            }
        }
    }
}
#endif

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

    /* Detect dock fiducial (class 0), red obstacle (class 1), and pet marker (class 2) in VRAM */
    int cls = -1;
    if (r > 200u && g > 180u && b < 90u) {
        cls = 0;
    } else if (r > 200u && g < 70u && b < 70u) {
        cls = 1;
    } else if (r > 180u && g < 80u && b > 175u) {
        cls = 2;
    }
    if (cls >= 0) {
        atomicAdd(&acc[cls].count, 1u);
        atomicAdd(&acc[cls].sum_x, (unsigned int)x);
        atomicAdd(&acc[cls].sum_y, (unsigned int)y);
        atomicMin(&acc[cls].min_x, x);
        atomicMin(&acc[cls].min_y, y);
        atomicMax(&acc[cls].max_x, x);
        atomicMax(&acc[cls].max_y, y);
    }

    rgba_out[y * out_pitch_elems + x] = make_uchar4(r, g, b, 255u);
}

__global__ void draw_bbox_overlay_kernel(
    uchar4 * __restrict__ rgba,
    int pitch_elems,
    int width,
    int height,
    const MarkerAccum * __restrict__ acc,
    int max_cls
) {
    const int idx = blockIdx.x * blockDim.x + threadIdx.x;
    for (int c = 0; c <= max_cls; ++c) {
        if (acc[c].count < 64u) {
            continue;
        }
        const int x0 = max(0, acc[c].min_x - 4);
        const int y0 = max(0, acc[c].min_y - 4);
        const int x1 = min(width - 1, acc[c].max_x + 4);
        const int y1 = min(height - 1, acc[c].max_y + 4);
        const uchar4 col = (c == 0) ? make_uchar4(40u, 255u, 120u, 255u)
                         : (c == 1) ? make_uchar4(255u, 60u, 60u, 255u)
                                    : make_uchar4(255u, 165u, 40u, 255u);
        const int span_x = x1 - x0 + 1;
        const int span_y = y1 - y0 + 1;

        if (idx < span_x) {
            const int x = x0 + idx;
            rgba[y0 * pitch_elems + x] = col;
            if (y0 + 1 < height) rgba[(y0 + 1) * pitch_elems + x] = col;
            rgba[y1 * pitch_elems + x] = col;
            if (y1 - 1 >= 0) rgba[(y1 - 1) * pitch_elems + x] = col;
        }
        if (idx < span_y) {
            const int y = y0 + idx;
            rgba[y * pitch_elems + x0] = col;
            if (x0 + 1 < width) rgba[y * pitch_elems + (x0 + 1)] = col;
            rgba[y * pitch_elems + x1] = col;
            if (x1 - 1 >= 0) rgba[y * pitch_elems + (x1 - 1)] = col;
        }
    }
}

#ifdef CADA_HAVE_TENSORRT
__global__ void draw_trt_class_boxes_kernel(
    uchar4 * __restrict__ rgba,
    int pitch_elems,
    int width,
    int height,
    const TrtClassAccum * __restrict__ trt_acc
) {
    const int idx = blockIdx.x * blockDim.x + threadIdx.x;
    /* Draw obstacle (class 1, red) and pet (class 2, warm orange) boxes directly in VRAM */
    for (int c = 1; c < kNumClasses; ++c) {
        if (trt_acc->cells[c] == 0u || trt_acc->max_gx[c] < trt_acc->min_gx[c]) {
            continue;
        }
        const int x0 = max(0, (trt_acc->min_gx[c] * width) / kTrtOutSize);
        const int y0 = max(0, (trt_acc->min_gy[c] * height) / kTrtOutSize);
        const int x1 = min(width - 1, ((trt_acc->max_gx[c] + 1) * width) / kTrtOutSize - 1);
        const int y1 = min(height - 1, ((trt_acc->max_gy[c] + 1) * height) / kTrtOutSize - 1);
        const uchar4 col = (c == 1) ? make_uchar4(255u, 60u, 60u, 255u)
                                    : make_uchar4(255u, 165u, 40u, 255u);
        const int span_x = x1 - x0 + 1;
        const int span_y = y1 - y0 + 1;
        if (idx < span_x) {
            const int x = x0 + idx;
            rgba[y0 * pitch_elems + x] = col;
            if (y0 + 1 < height) rgba[(y0 + 1) * pitch_elems + x] = col;
            rgba[y1 * pitch_elems + x] = col;
            if (y1 - 1 >= 0) rgba[(y1 - 1) * pitch_elems + x] = col;
        }
        if (idx < span_y) {
            const int y = y0 + idx;
            rgba[y * pitch_elems + x0] = col;
            if (x0 + 1 < width) rgba[y * pitch_elems + (x0 + 1)] = col;
            rgba[y * pitch_elems + x1] = col;
            if (x1 - 1 >= 0) rgba[y * pitch_elems + (x1 - 1)] = col;
        }
    }
}

class CadaTrtLogger final : public nvinfer1::ILogger {
public:
    void log(Severity severity, const char *msg) noexcept override {
        if (severity <= Severity::kERROR && msg != nullptr) {
            std::fprintf(stderr, "[cada_c2 TensorRT] %s\n", msg);
        }
    }
};

std::string resolve_trt_cache_path(int sm_major, int sm_minor) {
    const char *home = std::getenv("HOME");
    std::string dir = (home != nullptr && home[0] != '\0')
                          ? (std::string(home) + "/.cache")
                          : std::string("/tmp");
    (void)mkdir(dir.c_str(), 0755);
    dir += "/cada-car";
    (void)mkdir(dir.c_str(), 0755);
    char fname[128];
    std::snprintf(
        fname,
        sizeof(fname),
        "/cada_perception_sm%d%d_trt%d%d_v2.engine",
        sm_major,
        sm_minor,
        NV_TENSORRT_MAJOR,
        NV_TENSORRT_MINOR
    );
    return dir + fname;
}

bool build_and_cache_trt_plan(
    nvinfer1::ILogger &logger,
    const std::string &engine_path,
    std::vector<char> &serialized
) {
    serialized.clear();
    nvinfer1::IBuilder *builder = nvinfer1::createInferBuilder(logger);
    if (builder == nullptr) {
        return false;
    }
    nvinfer1::INetworkDefinition *net = builder->createNetworkV2(0U);
    nvinfer1::IBuilderConfig *cfg = builder->createBuilderConfig();
    if (net != nullptr && cfg != nullptr) {
        /* 3-class 4x4 stride-4 convolutional detector over [1, 3, 64, 64] VRAM tensor:
           class 0 = yellow dock fiducial, class 1 = red floor obstacle, class 2 = pet silhouette */
        float conv_k[kNumClasses * 3 * 4 * 4];
        const float c_weights[kNumClasses][3] = {
            { 1.0f / 16.0f,  1.0f / 16.0f, -1.6f / 16.0f},
            { 1.5f / 16.0f, -1.2f / 16.0f, -1.2f / 16.0f},
            { 1.0f / 16.0f, -1.6f / 16.0f,  1.0f / 16.0f}
        };
        for (int oc = 0; oc < kNumClasses; ++oc) {
            for (int ic = 0; ic < 3; ++ic) {
                for (int tap = 0; tap < 16; ++tap) {
                    conv_k[(oc * 3 + ic) * 16 + tap] = c_weights[oc][ic];
                }
            }
        }
        const float conv_b[kNumClasses] = {-1.15f, -0.85f, -0.92f};
        nvinfer1::Weights wk{nvinfer1::DataType::kFLOAT, conv_k, kNumClasses * 3 * 16};
        nvinfer1::Weights wb{nvinfer1::DataType::kFLOAT, conv_b, kNumClasses};

        nvinfer1::ITensor *in_t = net->addInput(
            "rgb_grid",
            nvinfer1::DataType::kFLOAT,
            nvinfer1::Dims4{1, 3, kTrtInSize, kTrtInSize}
        );
        if (in_t != nullptr) {
            nvinfer1::IConvolutionLayer *conv = net->addConvolutionNd(
                *in_t,
                kNumClasses,
                nvinfer1::Dims{2, {4, 4}},
                wk,
                wb
            );
            if (conv != nullptr) {
                conv->setStrideNd(nvinfer1::Dims{2, {4, 4}});
                nvinfer1::IActivationLayer *relu = net->addActivation(
                    *conv->getOutput(0),
                    nvinfer1::ActivationType::kRELU
                );
                if (relu != nullptr) {
                    relu->getOutput(0)->setName("class_map");
                    net->markOutput(*relu->getOutput(0));
                    if (builder->platformHasFastFp16()) {
                        cfg->setFlag(nvinfer1::BuilderFlag::kFP16);
                    }
                    nvinfer1::IHostMemory *plan = builder->buildSerializedNetwork(*net, *cfg);
                    if (plan != nullptr && plan->size() > 0) {
                        serialized.assign(
                            static_cast<const char *>(plan->data()),
                            static_cast<const char *>(plan->data()) + plan->size()
                        );
                        const std::string tmp_path = engine_path + ".tmp";
                        std::ofstream ofs(tmp_path, std::ios::binary | std::ios::trunc);
                        if (ofs.write(serialized.data(), static_cast<std::streamsize>(serialized.size()))) {
                            ofs.close();
                            (void)std::rename(tmp_path.c_str(), engine_path.c_str());
                        }
                    }
                    delete plan;
                }
            }
        }
    }
    delete cfg;
    delete net;
    delete builder;
    return !serialized.empty();
}
#endif

} // namespace

struct AmpereGpuPipeline::Impl {
    bool                  available = false;
    bool                  trt_ready = false;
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
    float                *d_trt_in = nullptr;
    float                *d_trt_out = nullptr;
    TrtClassAccum        *d_trt_accum = nullptr;

#ifdef CADA_HAVE_TENSORRT
    CadaTrtLogger               trt_logger{};
    nvinfer1::IRuntime         *trt_runtime = nullptr;
    nvinfer1::ICudaEngine      *trt_engine = nullptr;
    nvinfer1::IExecutionContext *trt_context = nullptr;
#endif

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
    if (cudaMalloc(&impl_->d_accum, sizeof(MarkerAccum) * kNumClasses) != cudaSuccess) {
        shutdown();
        return false;
    }

#ifdef CADA_HAVE_TENSORRT
    if (cudaMalloc(&impl_->d_trt_in, (size_t)(3 * kTrtInSize * kTrtInSize) * sizeof(float)) == cudaSuccess &&
        cudaMalloc(&impl_->d_trt_out, (size_t)(kNumClasses * kTrtOutSize * kTrtOutSize) * sizeof(float)) == cudaSuccess &&
        cudaMalloc(&impl_->d_trt_accum, sizeof(TrtClassAccum)) == cudaSuccess) {
        const std::string engine_path = resolve_trt_cache_path(prop.major, prop.minor);
        std::vector<char> serialized;
        bool loaded_from_cache = false;
        {
            std::ifstream ifs(engine_path, std::ios::binary | std::ios::ate);
            if (ifs.good()) {
                const std::streamsize sz = ifs.tellg();
                if (sz > 0) {
                    serialized.resize(static_cast<size_t>(sz));
                    ifs.seekg(0, std::ios::beg);
                    if (ifs.read(serialized.data(), sz)) {
                        loaded_from_cache = true;
                    } else {
                        serialized.clear();
                    }
                }
            }
        }

        if (serialized.empty()) {
            (void)build_and_cache_trt_plan(impl_->trt_logger, engine_path, serialized);
        }

        if (!serialized.empty()) {
            impl_->trt_runtime = nvinfer1::createInferRuntime(impl_->trt_logger);
            if (impl_->trt_runtime != nullptr) {
                impl_->trt_engine = impl_->trt_runtime->deserializeCudaEngine(
                    serialized.data(),
                    serialized.size()
                );
                if (impl_->trt_engine == nullptr && loaded_from_cache) {
                    /* Self-heal corrupt or stale cached .engine file */
                    (void)std::remove(engine_path.c_str());
                    if (build_and_cache_trt_plan(impl_->trt_logger, engine_path, serialized)) {
                        impl_->trt_engine = impl_->trt_runtime->deserializeCudaEngine(
                            serialized.data(),
                            serialized.size()
                        );
                    }
                }
                if (impl_->trt_engine != nullptr) {
                    impl_->trt_context = impl_->trt_engine->createExecutionContext();
                    impl_->trt_ready = (impl_->trt_context != nullptr);
                }
            }
        }
    }
#endif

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

#ifdef CADA_HAVE_TENSORRT
    delete impl_->trt_context;
    impl_->trt_context = nullptr;
    delete impl_->trt_engine;
    impl_->trt_engine = nullptr;
    delete impl_->trt_runtime;
    impl_->trt_runtime = nullptr;
#endif
    impl_->trt_ready = false;

    if (impl_->d_trt_accum != nullptr) {
        (void)cudaFree(impl_->d_trt_accum);
        impl_->d_trt_accum = nullptr;
    }
    if (impl_->d_trt_out != nullptr) {
        (void)cudaFree(impl_->d_trt_out);
        impl_->d_trt_out = nullptr;
    }
    if (impl_->d_trt_in != nullptr) {
        (void)cudaFree(impl_->d_trt_in);
        impl_->d_trt_in = nullptr;
    }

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

bool AmpereGpuPipeline::has_tensorrt() const {
    return impl_->trt_ready;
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
    bool ran_trt = false;
#ifdef CADA_HAVE_TENSORRT
    if (impl_->trt_ready && impl_->trt_context != nullptr) {
        const dim3 trt_blk(16, 16);
        const dim3 trt_grd(kTrtInSize / 16, kTrtInSize / 16);
        downsample_planar_rgb_to_nchw_kernel<<<trt_grd, trt_blk, 0, impl_->stream>>>(
            impl_->d_planes[0],
            impl_->d_planes[1],
            impl_->d_planes[2],
            (int)impl_->plane_pitch[0],
            (int)impl_->plane_pitch[1],
            (int)impl_->plane_pitch[2],
            w,
            h,
            impl_->d_trt_in
        );
        if (impl_->trt_context->setTensorAddress("rgb_grid", impl_->d_trt_in) &&
            impl_->trt_context->setTensorAddress("class_map", impl_->d_trt_out) &&
            impl_->trt_context->enqueueV3(impl_->stream)) {
            ran_trt = true;
            reduce_trt_class_map_kernel<<<1, 256, 0, impl_->stream>>>(
                impl_->d_trt_out,
                impl_->d_trt_accum
            );
        }
    }
#endif

    draw_bbox_overlay_kernel<<<(unsigned int)((max_span + 255) / 256), 256, 0, impl_->stream>>>(
        impl_->d_rgba,
        out_pitch_elems,
        w,
        h,
        impl_->d_accum,
        ran_trt ? 0 : (kNumClasses - 1)
    );
#ifdef CADA_HAVE_TENSORRT
    if (ran_trt) {
        draw_trt_class_boxes_kernel<<<(unsigned int)((max_span + 255) / 256), 256, 0, impl_->stream>>>(
            impl_->d_rgba,
            out_pitch_elems,
            w,
            h,
            impl_->d_trt_accum
        );
    }
#endif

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

    MarkerAccum host_acc[kNumClasses]{};
    (void)cudaMemcpyAsync(
        host_acc,
        impl_->d_accum,
        sizeof(host_acc),
        cudaMemcpyDeviceToHost,
        impl_->stream
    );

    TrtClassAccum host_trt{};
    if (ran_trt && impl_->d_trt_accum != nullptr) {
        (void)cudaMemcpyAsync(
            &host_trt,
            impl_->d_trt_accum,
            sizeof(TrtClassAccum),
            cudaMemcpyDeviceToHost,
            impl_->stream
        );
    }

    (void)cudaEventRecord(impl_->ev_stop, impl_->stream);
    (void)cudaEventSynchronize(impl_->ev_stop);

    float ms = 0.0f;
    (void)cudaEventElapsedTime(&ms, impl_->ev_start, impl_->ev_stop);

    res.ok = true;
    res.used_gl_zerocopy = did_zerocopy;
    res.used_tensorrt = ran_trt;
    res.width = w;
    res.height = h;
    res.gpu_time_ms = ms;
    if (host_acc[0].count >= 64u) {
        res.marker_box.valid = true;
        res.marker_box.x_min = host_acc[0].min_x;
        res.marker_box.y_min = host_acc[0].min_y;
        res.marker_box.x_max = host_acc[0].max_x;
        res.marker_box.y_max = host_acc[0].max_y;
        res.marker_box.confidence = 0.95f;
    } else if (ran_trt && host_trt.cells[0] > 0u) {
        res.marker_box.valid = true;
        res.marker_box.x_min = (host_trt.min_gx[0] * w) / kTrtOutSize;
        res.marker_box.y_min = (host_trt.min_gy[0] * h) / kTrtOutSize;
        res.marker_box.x_max = ((host_trt.max_gx[0] + 1) * w) / kTrtOutSize - 1;
        res.marker_box.y_max = ((host_trt.max_gy[0] + 1) * h) / kTrtOutSize - 1;
        res.marker_box.confidence = static_cast<float>(host_trt.peak_milli[0]) * 0.001f;
    }
    if (ran_trt && host_trt.cells[1] > 0u) {
        res.obstacle_box.valid = true;
        res.obstacle_box.x_min = (host_trt.min_gx[1] * w) / kTrtOutSize;
        res.obstacle_box.y_min = (host_trt.min_gy[1] * h) / kTrtOutSize;
        res.obstacle_box.x_max = ((host_trt.max_gx[1] + 1) * w) / kTrtOutSize - 1;
        res.obstacle_box.y_max = ((host_trt.max_gy[1] + 1) * h) / kTrtOutSize - 1;
        res.obstacle_box.confidence = static_cast<float>(host_trt.peak_milli[1]) * 0.001f;
    } else if (host_acc[1].count >= 64u) {
        res.obstacle_box.valid = true;
        res.obstacle_box.x_min = host_acc[1].min_x;
        res.obstacle_box.y_min = host_acc[1].min_y;
        res.obstacle_box.x_max = host_acc[1].max_x;
        res.obstacle_box.y_max = host_acc[1].max_y;
        res.obstacle_box.confidence = 0.90f;
    }
    if (ran_trt && host_trt.cells[2] > 0u) {
        res.pet_box.valid = true;
        res.pet_box.x_min = (host_trt.min_gx[2] * w) / kTrtOutSize;
        res.pet_box.y_min = (host_trt.min_gy[2] * h) / kTrtOutSize;
        res.pet_box.x_max = ((host_trt.max_gx[2] + 1) * w) / kTrtOutSize - 1;
        res.pet_box.y_max = ((host_trt.max_gy[2] + 1) * h) / kTrtOutSize - 1;
        res.pet_box.confidence = static_cast<float>(host_trt.peak_milli[2]) * 0.001f;
    } else if (host_acc[2].count >= 64u) {
        res.pet_box.valid = true;
        res.pet_box.x_min = host_acc[2].min_x;
        res.pet_box.y_min = host_acc[2].min_y;
        res.pet_box.x_max = host_acc[2].max_x;
        res.pet_box.y_max = host_acc[2].max_y;
        res.pet_box.confidence = 0.90f;
    }
    return res;
}
