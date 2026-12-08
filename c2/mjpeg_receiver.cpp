#include "mjpeg_receiver.h"

#ifdef CADA_HAVE_AMPERE_GPU
#include "ampere_gpu_pipeline.h"
#endif

#ifndef GL_GLEXT_PROTOTYPES
#define GL_GLEXT_PROTOTYPES 1
#endif
#include <GL/gl.h>
#include <turbojpeg.h>

#include <arpa/inet.h>
#include <chrono>
#include <cstring>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace {

uint64_t now_monotonic_ms() {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return static_cast<uint64_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(now).count()
    );
}

int connect_with_timeout(const std::string &host, uint16_t port) {
    struct addrinfo hints{};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;

    struct addrinfo *res = nullptr;
    const std::string port_str = std::to_string(port);
    if (getaddrinfo(host.c_str(), port_str.c_str(), &hints, &res) != 0 || res == nullptr) {
        return -1;
    }

    int fd = socket(res->ai_family, res->ai_socktype | SOCK_NONBLOCK, res->ai_protocol);
    if (fd < 0) {
        freeaddrinfo(res);
        return -1;
    }

    int rc = connect(fd, res->ai_addr, res->ai_addrlen);
    freeaddrinfo(res);
    if (rc != 0 && errno != EINPROGRESS) {
        close(fd);
        return -1;
    }

    struct pollfd pfd{};
    pfd.fd = fd;
    pfd.events = POLLOUT;
    if (poll(&pfd, 1, 400) <= 0) {
        close(fd);
        return -1;
    }
    int so_err = 0;
    socklen_t slen = sizeof(so_err);
    if (getsockopt(fd, SOL_SOCKET, SO_ERROR, &so_err, &slen) != 0 || so_err != 0) {
        close(fd);
        return -1;
    }
    return fd;
}

} // namespace

MjpegReceiver::MjpegReceiver() {
    tj_decompressor_ = tjInitDecompress();
#ifdef CADA_HAVE_AMPERE_GPU
    gpu_ = new AmpereGpuPipeline();
    (void)gpu_->init();
#endif
}

MjpegReceiver::~MjpegReceiver() {
    stop();
    if (tj_decompressor_ != nullptr) {
        tjDestroy(static_cast<tjhandle>(tj_decompressor_));
        tj_decompressor_ = nullptr;
    }
}

void MjpegReceiver::release_gl() {
#ifdef CADA_HAVE_AMPERE_GPU
    /* Unregister CUDA-GL interop BEFORE deleting the OpenGL texture */
    delete gpu_;
    gpu_ = nullptr;
#endif
    if (gl_tex_ != 0u) {
        glDeleteTextures(1, &gl_tex_);
        gl_tex_ = 0u;
    }
    tex_w_ = 0;
    tex_h_ = 0;
}

void MjpegReceiver::start(const std::string &host, uint16_t port, const std::string &path) {
    stop();
    running_.store(true);
    worker_ = std::thread(&MjpegReceiver::worker_loop, this, host, port, path);
}

void MjpegReceiver::stop() {
    running_.store(false);
    if (worker_.joinable()) {
        worker_.join();
    }
    std::lock_guard<std::mutex> lk(jpeg_mu_);
    stream_connected_ = false;
}

void MjpegReceiver::set_prefer_gpu(bool prefer_gpu) {
    prefer_gpu_.store(prefer_gpu);
}

bool MjpegReceiver::prefer_gpu() const {
    return prefer_gpu_.load();
}

bool MjpegReceiver::gpu_compiled_in() const {
#ifdef CADA_HAVE_AMPERE_GPU
    return gpu_ != nullptr && gpu_->is_available();
#else
    return false;
#endif
}

void MjpegReceiver::worker_loop(std::string host, uint16_t port, std::string path) {
    std::vector<uint8_t> accum;
    accum.reserve(256 * 1024);
    uint8_t chunk[16384];

    while (running_.load()) {
        int fd = connect_with_timeout(host, port);
        if (fd < 0) {
            {
                std::lock_guard<std::mutex> lk(jpeg_mu_);
                stream_connected_ = false;
            }
            for (int i = 0; i < 15 && running_.load(); ++i) {
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
            continue;
        }

        const std::string req =
            "GET " + path + " HTTP/1.1\r\nHost: " + host + "\r\nConnection: close\r\n\r\n";
        (void)send(fd, req.data(), req.size(), MSG_NOSIGNAL);

        {
            std::lock_guard<std::mutex> lk(jpeg_mu_);
            stream_connected_ = true;
        }
        accum.clear();

        while (running_.load()) {
            struct pollfd pfd{};
            pfd.fd = fd;
            pfd.events = POLLIN;
            int pr = poll(&pfd, 1, 200);
            if (pr < 0) {
                break;
            }
            if (pr == 0) {
                continue;
            }
            ssize_t n = recv(fd, chunk, sizeof(chunk), 0);
            if (n <= 0) {
                break;
            }
            accum.insert(accum.end(), chunk, chunk + n);

            /* Extract complete JPEG SOI..EOI frames (0xFFD8 .. 0xFFD9) */
            while (true) {
                size_t soi = 0;
                bool found_soi = false;
                for (size_t i = 0; i + 1 < accum.size(); ++i) {
                    if (accum[i] == 0xFFu && accum[i + 1] == 0xD8u) {
                        soi = i;
                        found_soi = true;
                        break;
                    }
                }
                if (!found_soi) {
                    if (accum.size() > 4u) {
                        accum.erase(accum.begin(), accum.end() - 2);
                    }
                    break;
                }
                size_t eoi = 0;
                bool found_eoi = false;
                for (size_t i = soi + 2; i + 1 < accum.size(); ++i) {
                    if (accum[i] == 0xFFu && accum[i + 1] == 0xD9u) {
                        eoi = i + 2;
                        found_eoi = true;
                        break;
                    }
                }
                if (!found_eoi) {
                    if (soi > 0) {
                        accum.erase(accum.begin(), accum.begin() + static_cast<std::ptrdiff_t>(soi));
                    }
                    if (accum.size() > 2 * 1024 * 1024) {
                        accum.clear();
                    }
                    break;
                }

                {
                    std::lock_guard<std::mutex> lk(jpeg_mu_);
                    latest_jpeg_.assign(
                        accum.begin() + static_cast<std::ptrdiff_t>(soi),
                        accum.begin() + static_cast<std::ptrdiff_t>(eoi)
                    );
                    latest_jpeg_seq_++;
                }
                accum.erase(accum.begin(), accum.begin() + static_cast<std::ptrdiff_t>(eoi));
            }
        }

        close(fd);
        {
            std::lock_guard<std::mutex> lk(jpeg_mu_);
            stream_connected_ = false;
        }
    }
}

unsigned int MjpegReceiver::update_gl_texture(MjpegVideoStats *out_stats) {
    std::vector<uint8_t> jpeg_copy;
    uint32_t seq = 0;
    bool connected = false;
    {
        std::lock_guard<std::mutex> lk(jpeg_mu_);
        connected = stream_connected_;
        seq = latest_jpeg_seq_;
        if (seq != uploaded_seq_ && !latest_jpeg_.empty()) {
            jpeg_copy = latest_jpeg_;
        }
    }
    stats_.connected = connected;

    if (!jpeg_copy.empty() && seq != uploaded_seq_) {
        uploaded_seq_ = seq;

        int w = 0, h = 0, subsamp = 0, colorspace = 0;
        if (tj_decompressor_ != nullptr &&
            tjDecompressHeader3(
                static_cast<tjhandle>(tj_decompressor_),
                jpeg_copy.data(),
                static_cast<unsigned long>(jpeg_copy.size()),
                &w,
                &h,
                &subsamp,
                &colorspace
            ) == 0 &&
            w > 0 && h > 0) {
            if (gl_tex_ == 0u) {
                glGenTextures(1, &gl_tex_);
            }
            if (w != tex_w_ || h != tex_h_) {
                glBindTexture(GL_TEXTURE_2D, gl_tex_);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
                glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
                glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
                glBindTexture(GL_TEXTURE_2D, 0);
                tex_w_ = w;
                tex_h_ = h;
                host_rgba_.resize(static_cast<size_t>(w) * static_cast<size_t>(h) * 4u);
            }

            bool decoded_on_gpu = false;
#ifdef CADA_HAVE_AMPERE_GPU
            if (prefer_gpu_.load() && gpu_ != nullptr && gpu_->is_available()) {
                AmpereDecodeResult gres = gpu_->decode_and_present(
                    jpeg_copy.data(),
                    jpeg_copy.size(),
                    gl_tex_,
                    host_rgba_.data(),
                    host_rgba_.size()
                );
                if (gres.ok) {
                    decoded_on_gpu = true;
                    const char *trt_tag = gres.used_tensorrt ? " + TensorRT FP16" : "";
                    if (!gres.used_gl_zerocopy) {
                        glBindTexture(GL_TEXTURE_2D, gl_tex_);
                        glTexSubImage2D(
                            GL_TEXTURE_2D,
                            0,
                            0,
                            0,
                            w,
                            h,
                            GL_RGBA,
                            GL_UNSIGNED_BYTE,
                            host_rgba_.data()
                        );
                        glBindTexture(GL_TEXTURE_2D, 0);
                        stats_.backend_label = std::string("GPU nvJPEG") + trt_tag +
                                               " + CUDA -> GL DMA [" + gpu_->device_name() + "]";
                    } else {
                        stats_.backend_label = std::string("GPU nvJPEG") + trt_tag +
                                               " + CUDA-GL Zero-Copy [" + gpu_->device_name() + "]";
                    }
                    stats_.tensorrt_active = gres.used_tensorrt;
                    stats_.decode_ms = gres.gpu_time_ms;
                    stats_.marker_detected = gres.marker_box.valid;
                    if (gres.marker_box.valid) {
                        stats_.marker_cx = (gres.marker_box.x_min + gres.marker_box.x_max) / 2;
                        stats_.marker_cy = (gres.marker_box.y_min + gres.marker_box.y_max) / 2;
                    }
                    stats_.obstacle_detected = gres.obstacle_box.valid;
                    if (gres.obstacle_box.valid) {
                        stats_.obstacle_cx = (gres.obstacle_box.x_min + gres.obstacle_box.x_max) / 2;
                        stats_.obstacle_cy = (gres.obstacle_box.y_min + gres.obstacle_box.y_max) / 2;
                    }
                    stats_.pet_detected = gres.pet_box.valid;
                    if (gres.pet_box.valid) {
                        stats_.pet_cx = (gres.pet_box.x_min + gres.pet_box.x_max) / 2;
                        stats_.pet_cy = (gres.pet_box.y_min + gres.pet_box.y_max) / 2;
                    }
                }
            }
#endif
            if (!decoded_on_gpu) {
                const auto t0 = std::chrono::steady_clock::now();
                if (tjDecompress2(
                        static_cast<tjhandle>(tj_decompressor_),
                        jpeg_copy.data(),
                        static_cast<unsigned long>(jpeg_copy.size()),
                        host_rgba_.data(),
                        w,
                        0,
                        h,
                        TJPF_RGBA,
                        TJFLAG_FASTDCT
                    ) == 0) {
                    glBindTexture(GL_TEXTURE_2D, gl_tex_);
                    glTexSubImage2D(
                        GL_TEXTURE_2D,
                        0,
                        0,
                        0,
                        w,
                        h,
                        GL_RGBA,
                        GL_UNSIGNED_BYTE,
                        host_rgba_.data()
                    );
                    glBindTexture(GL_TEXTURE_2D, 0);
                    const auto dt_us = std::chrono::duration_cast<std::chrono::microseconds>(
                        std::chrono::steady_clock::now() - t0
                    ).count();
                    stats_.decode_ms = static_cast<float>(dt_us) * 0.001f;
                    stats_.backend_label = "CPU libturbojpeg -> OpenGL";
                    stats_.tensorrt_active = false;

                    /* CPU 3-class scan matching GPU perception thresholds (marker, obstacle, pet) */
                    int min_x[3] = {w, w, w};
                    int min_y[3] = {h, h, h};
                    int max_x[3] = {0, 0, 0};
                    int max_y[3] = {0, 0, 0};
                    int hits[3] = {0, 0, 0};
                    for (int py = 0; py < h; py += 2) {
                        const uint8_t *row = &host_rgba_[static_cast<size_t>(py) * static_cast<size_t>(w) * 4u];
                        for (int px = 0; px < w; px += 2) {
                            const uint8_t r = row[px * 4];
                            const uint8_t g = row[px * 4 + 1];
                            const uint8_t b = row[px * 4 + 2];
                            int cls = -1;
                            if (r > 200u && g > 180u && b < 90u) {
                                cls = 0;
                            } else if (r > 200u && g < 70u && b < 70u) {
                                cls = 1;
                            } else if (r > 180u && g < 80u && b > 175u) {
                                cls = 2;
                            }
                            if (cls >= 0) {
                                if (px < min_x[cls]) min_x[cls] = px;
                                if (px > max_x[cls]) max_x[cls] = px;
                                if (py < min_y[cls]) min_y[cls] = py;
                                if (py > max_y[cls]) max_y[cls] = py;
                                hits[cls] += 4;
                            }
                        }
                    }
                    stats_.marker_detected = (hits[0] >= 64);
                    if (stats_.marker_detected) {
                        stats_.marker_cx = (min_x[0] + max_x[0]) / 2;
                        stats_.marker_cy = (min_y[0] + max_y[0]) / 2;
                    }
                    stats_.obstacle_detected = (hits[1] >= 64);
                    if (stats_.obstacle_detected) {
                        stats_.obstacle_cx = (min_x[1] + max_x[1]) / 2;
                        stats_.obstacle_cy = (min_y[1] + max_y[1]) / 2;
                    }
                    stats_.pet_detected = (hits[2] >= 64);
                    if (stats_.pet_detected) {
                        stats_.pet_cx = (min_x[2] + max_x[2]) / 2;
                        stats_.pet_cy = (min_y[2] + max_y[2]) / 2;
                    }
                    last_frame_ms_ = now_monotonic_ms();
                    stats_.width = w;
                    stats_.height = h;
                    stats_.frames_decoded++;
                    fps_counter_++;
                } else {
                    stats_.marker_detected = false;
                    stats_.obstacle_detected = false;
                    stats_.pet_detected = false;
                }
            } else {
                last_frame_ms_ = now_monotonic_ms();
                stats_.width = w;
                stats_.height = h;
                stats_.frames_decoded++;
                fps_counter_++;
            }
        } else {
            stats_.marker_detected = false;
            stats_.obstacle_detected = false;
            stats_.pet_detected = false;
        }
    }

    const uint64_t now_ms = now_monotonic_ms();
    if (!connected || last_frame_ms_ == 0u || (now_ms - last_frame_ms_) > 250u) {
        stats_.marker_detected = false;
        stats_.obstacle_detected = false;
        stats_.pet_detected = false;
    }
    if (fps_window_start_ms_ == 0u) {
        fps_window_start_ms_ = now_ms;
    } else if (now_ms - fps_window_start_ms_ >= 500u) {
        stats_.fps = static_cast<float>(fps_counter_) * 1000.0f /
                     static_cast<float>(now_ms - fps_window_start_ms_);
        fps_counter_ = 0;
        fps_window_start_ms_ = now_ms;
    }

    if (out_stats != nullptr) {
        *out_stats = stats_;
    }
    return gl_tex_;
}
