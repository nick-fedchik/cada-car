#define _POSIX_C_SOURCE 200809L

#include <arpa/inet.h>
#include <errno.h>
#include <math.h>
#include <netinet/in.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <time.h>
#include <turbojpeg.h>
#include <unistd.h>

static volatile sig_atomic_t g_stop = 0;

static void on_sig(int sig) {
    (void)sig;
    g_stop = 1;
}

static uint64_t monotonic_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)ts.tv_nsec / 1000000ULL;
}

static void render_synthetic_frame(uint8_t *rgb, int w, int h, uint32_t frame_idx, bool with_hazards) {
    const int cx = (int)((double)w * 0.5 + sin((double)frame_idx * 0.06) * (double)w * 0.28);
    const int cy = (int)((double)h * 0.52 + cos((double)frame_idx * 0.04) * (double)h * 0.18);
    const int obs_cx = w / 5;
    const int obs_cy = (h * 3) / 4;
    const int pet_cx = (w * 4) / 5;
    const int pet_cy = (h * 7) / 10;

    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            uint8_t r = (uint8_t)(18 + (y * 30) / h);
            uint8_t g = (uint8_t)(24 + (y * 42) / h);
            uint8_t b = (uint8_t)(34 + (y * 50) / h);

            /* Perspective floor grid below horizon */
            if (y > h / 2 && ((x % 48 == 0) || (y % 32 == 0))) {
                r = 45;
                g = 72;
                b = 88;
            }
            if (y == h / 2) {
                r = 70;
                g = 120;
                b = 140;
            }

            /* Synthetic high-contrast docking fiducial square */
            const int dx = abs(x - cx);
            const int dy = abs(y - cy);
            if (dx <= 34 && dy <= 34) {
                if (dx >= 26 || dy >= 26 || (dx <= 12 && dy <= 12)) {
                    r = 245;
                    g = 220;
                    b = 40;
                } else {
                    r = 20;
                    g = 24;
                    b = 28;
                }
            }

            if (with_hazards) {
                if (abs(x - obs_cx) <= 24 && abs(y - obs_cy) <= 24) {
                    r = 240;
                    g = 28;
                    b = 28;
                } else if (abs(x - pet_cx) <= 26 && abs(y - pet_cy) <= 26) {
                    r = 230;
                    g = 35;
                    b = 225;
                }
            }

            const size_t off = ((size_t)y * (size_t)w + (size_t)x) * 3u;
            rgb[off + 0] = r;
            rgb[off + 1] = g;
            rgb[off + 2] = b;
        }
    }
}

int main(int argc, char **argv) {
    uint16_t port = 18081u;
    uint32_t fps = 30u;
    uint32_t duration_ms = 0u;
    bool quiet = false;
    bool with_hazards = false;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            port = (uint16_t)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--fps") == 0 && i + 1 < argc) {
            fps = (uint32_t)strtoul(argv[++i], NULL, 10);
            if (fps == 0u) {
                fps = 30u;
            }
        } else if (strcmp(argv[i], "--duration-ms") == 0 && i + 1 < argc) {
            duration_ms = (uint32_t)strtoul(argv[++i], NULL, 10);
        } else if (strcmp(argv[i], "--hazards") == 0) {
            with_hazards = true;
        } else if (strcmp(argv[i], "--quiet") == 0) {
            quiet = true;
        }
    }

    signal(SIGINT, on_sig);
    signal(SIGTERM, on_sig);
    signal(SIGPIPE, SIG_IGN);

    int srv_fd = socket(AF_INET, SOCK_STREAM, 0);
    if (srv_fd < 0) {
        perror("socket");
        return 1;
    }
    int one = 1;
    (void)setsockopt(srv_fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(port);

    if (bind(srv_fd, (struct sockaddr *)&addr, sizeof(addr)) != 0 || listen(srv_fd, 4) != 0) {
        perror("bind/listen");
        close(srv_fd);
        return 1;
    }

    if (!quiet) {
        printf("[cada_mjpeg_sim] serving 640x480@%u FPS at http://127.0.0.1:%u/stream\n", fps, (unsigned)port);
        fflush(stdout);
    }

    const int width = 640;
    const int height = 480;
    uint8_t *rgb = (uint8_t *)malloc((size_t)width * (size_t)height * 3u);
    tjhandle tj = tjInitCompress();
    if (rgb == NULL || tj == NULL) {
        close(srv_fd);
        free(rgb);
        return 1;
    }

    const uint64_t t0 = monotonic_ms();
    int cli_fd = -1;
    uint32_t frame_idx = 0u;
    const uint32_t period_ms = 1000u / fps;
    uint64_t next_frame_ms = t0;

    while (!g_stop) {
        const uint64_t now = monotonic_ms();
        if (duration_ms != 0u && (now - t0) >= duration_ms) {
            break;
        }

        fd_set rfds;
        FD_ZERO(&rfds);
        FD_SET(srv_fd, &rfds);
        struct timeval tv = {.tv_sec = 0, .tv_usec = 10000};
        if (select(srv_fd + 1, &rfds, NULL, NULL, &tv) > 0 && FD_ISSET(srv_fd, &rfds)) {
            int fd = accept(srv_fd, NULL, NULL);
            if (fd >= 0) {
                char req[512];
                struct timeval rtv = {.tv_sec = 0, .tv_usec = 50000};
                (void)setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &rtv, sizeof(rtv));
                (void)recv(fd, req, sizeof(req), 0);

                const char *hdr =
                    "HTTP/1.1 200 OK\r\n"
                    "Cache-Control: no-cache\r\n"
                    "Pragma: no-cache\r\n"
                    "Connection: close\r\n"
                    "Content-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n";
                if (send(fd, hdr, strlen(hdr), MSG_NOSIGNAL) > 0) {
                    if (cli_fd >= 0) {
                        close(cli_fd);
                    }
                    cli_fd = fd;
                } else {
                    close(fd);
                }
            }
        }

        if (cli_fd >= 0 && now >= next_frame_ms) {
            next_frame_ms = now + period_ms;
            render_synthetic_frame(rgb, width, height, frame_idx++, with_hazards);

            unsigned char *jpeg_buf = NULL;
            unsigned long jpeg_len = 0;
            if (tjCompress2(
                    tj,
                    rgb,
                    width,
                    0,
                    height,
                    TJPF_RGB,
                    &jpeg_buf,
                    &jpeg_len,
                    TJSAMP_420,
                    80,
                    TJFLAG_FASTDCT
                ) == 0) {
                char part_hdr[128];
                int hlen = snprintf(
                    part_hdr,
                    sizeof(part_hdr),
                    "--frame\r\nContent-Type: image/jpeg\r\nContent-Length: %lu\r\n\r\n",
                    jpeg_len
                );
                if (send(cli_fd, part_hdr, (size_t)hlen, MSG_NOSIGNAL) <= 0 ||
                    send(cli_fd, jpeg_buf, jpeg_len, MSG_NOSIGNAL) <= 0 ||
                    send(cli_fd, "\r\n", 2u, MSG_NOSIGNAL) <= 0) {
                    close(cli_fd);
                    cli_fd = -1;
                }
                tjFree(jpeg_buf);
            }
        }
    }

    if (cli_fd >= 0) {
        close(cli_fd);
    }
    tjDestroy(tj);
    free(rgb);
    close(srv_fd);
    return 0;
}
