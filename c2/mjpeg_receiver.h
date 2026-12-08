#ifndef CADA_MJPEG_RECEIVER_H
#define CADA_MJPEG_RECEIVER_H

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

struct MjpegVideoStats {
    bool        connected = false;
    int         width = 0;
    int         height = 0;
    uint32_t    frames_decoded = 0;
    float       fps = 0.0f;
    float       decode_ms = 0.0f;
    std::string backend_label = "idle";
    bool        tensorrt_active = false;
    bool        marker_detected = false;
    int         marker_cx = 0;
    int         marker_cy = 0;
    bool        obstacle_detected = false;
    int         obstacle_cx = 0;
    int         obstacle_cy = 0;
    bool        pet_detected = false;
    int         pet_cx = 0;
    int         pet_cy = 0;
};

class AmpereGpuPipeline;

class MjpegReceiver {
public:
    MjpegReceiver();
    ~MjpegReceiver();

    MjpegReceiver(const MjpegReceiver &) = delete;
    MjpegReceiver &operator=(const MjpegReceiver &) = delete;

    void start(const std::string &host, uint16_t port, const std::string &path);
    void stop();
    /* Must be called on the OpenGL thread BEFORE destroying SDL_GLContext */
    void release_gl();

    void set_prefer_gpu(bool prefer_gpu);
    bool prefer_gpu() const;
    bool gpu_compiled_in() const;

    /* Called on main OpenGL thread once per UI frame: uploads/decodes latest JPEG into gl_tex */
    unsigned int update_gl_texture(MjpegVideoStats *out_stats);

private:
    void worker_loop(std::string host, uint16_t port, std::string path);

    std::atomic<bool>    running_{false};
    std::atomic<bool>    prefer_gpu_{true};
    std::thread          worker_;

    std::mutex           jpeg_mu_;
    std::vector<uint8_t> latest_jpeg_;
    uint32_t             latest_jpeg_seq_ = 0;
    bool                 stream_connected_ = false;

    uint32_t             uploaded_seq_ = 0;
    unsigned int         gl_tex_ = 0;
    int                  tex_w_ = 0;
    int                  tex_h_ = 0;
    std::vector<uint8_t> host_rgba_;

    void                *tj_decompressor_ = nullptr;
#ifdef CADA_HAVE_AMPERE_GPU
    AmpereGpuPipeline   *gpu_ = nullptr;
#endif

    MjpegVideoStats      stats_;
    uint32_t             fps_counter_ = 0;
    uint64_t             fps_window_start_ms_ = 0;
    uint64_t             last_frame_ms_ = 0;
};

#endif /* CADA_MJPEG_RECEIVER_H */
