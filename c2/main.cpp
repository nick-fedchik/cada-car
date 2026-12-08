#include "autopilot_controller.h"
#include "cada_client.h"
#include "mjpeg_receiver.h"

#include "imgui.h"
#include "imgui_impl_opengl3.h"
#include "imgui_impl_sdl2.h"
#include "implot.h"

#include <GL/gl.h>
#include <SDL.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace {

int16_t apply_axis_deadzone(Sint16 raw, float dz_frac) {
    float norm = static_cast<float>(raw) / 32767.0f;
    if (norm > 1.0f) norm = 1.0f;
    if (norm < -1.0f) norm = -1.0f;
    const float mag = std::fabs(norm);
    if (mag <= dz_frac) {
        return 0;
    }
    const float scaled = (mag - dz_frac) / (1.0f - dz_frac);
    const float signed_val = (norm < 0.0f) ? -scaled : scaled;
    return static_cast<int16_t>(std::lround(signed_val * 1000.0f));
}

ImVec4 state_badge_color(cada_state_t st) {
    switch (st) {
        case CADA_STATE_INIT:          return ImVec4(0.45f, 0.48f, 0.52f, 1.0f);
        case CADA_STATE_DISARMED:      return ImVec4(0.22f, 0.45f, 0.68f, 1.0f);
        case CADA_STATE_ARMED:         return ImVec4(0.82f, 0.58f, 0.12f, 1.0f);
        case CADA_STATE_RAMP_UP:       return ImVec4(0.18f, 0.68f, 0.45f, 1.0f);
        case CADA_STATE_RUNNING:       return ImVec4(0.12f, 0.72f, 0.32f, 1.0f);
        case CADA_STATE_RAMP_DOWN:     return ImVec4(0.75f, 0.52f, 0.18f, 1.0f);
        case CADA_STATE_FAULT_LOCKOUT: return ImVec4(0.86f, 0.16f, 0.16f, 1.0f);
        default:                       return ImVec4(0.4f, 0.4f, 0.4f, 1.0f);
    }
}

std::string format_fault_flags(uint16_t f) {
    if (f == 0u) {
        return "Немає (0x0000)";
    }
    std::string out;
    auto add = [&](const char *label) {
        if (!out.empty()) out += " | ";
        out += label;
    };
    if (f & CADA_FAULT_ESTOP)       add("ESTOP");
    if (f & CADA_FAULT_DEADMAN)     add("DEADMAN (>300 мс)");
    if (f & CADA_FAULT_UNDERVOLT)   add("UNDERVOLT (<3.15 В)");
    if (f & CADA_FAULT_OVERCURRENT) add("OVERCURRENT (>=800 мА)");
    if (f & CADA_FAULT_I2C_INA)     add("INA226_I2C_LOSS");
    return out;
}

void load_cyrillic_font(ImGuiIO &io) {
    const char *candidates[] = {
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
        "/usr/share/fonts/truetype/ubuntu/Ubuntu-R.ttf",
        "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
        nullptr
    };
    for (int i = 0; candidates[i] != nullptr; ++i) {
        FILE *fp = std::fopen(candidates[i], "rb");
        if (fp != nullptr) {
            std::fclose(fp);
            ImFont *f = io.Fonts->AddFontFromFileTTF(
                candidates[i],
                16.0f,
                nullptr,
                io.Fonts->GetGlyphRangesCyrillic()
            );
            if (f != nullptr) {
                return;
            }
        }
    }
    io.Fonts->AddFontDefault();
}

SDL_GameController *open_first_valid_gamepad() {
    const int n = SDL_NumJoysticks();
    for (int i = 0; i < n; ++i) {
        if (!SDL_IsGameController(i)) {
            continue;
        }
        const char *nm = SDL_GameControllerNameForIndex(i);
        if (nm != nullptr &&
            (std::strstr(nm, "Accelerometer") != nullptr || std::strstr(nm, "LIS3LV02DL") != nullptr)) {
            continue;
        }
        SDL_GameController *pad = SDL_GameControllerOpen(i);
        if (pad != nullptr) {
            return pad;
        }
    }
    return nullptr;
}

} // namespace

int main(int argc, char **argv) {
    std::string host = "127.0.0.1";
    uint16_t udp_port = CADA_DEFAULT_UDP_PORT;
    std::string cam_host = "127.0.0.1";
    uint16_t cam_port = 18081u;
    std::string cam_path = "/stream";
    uint32_t smoke_ms = 0u;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--host") == 0 && i + 1 < argc) {
            host = argv[++i];
            cam_host = host;
        } else if (std::strcmp(argv[i], "--port") == 0 && i + 1 < argc) {
            udp_port = static_cast<uint16_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (std::strcmp(argv[i], "--cam-host") == 0 && i + 1 < argc) {
            cam_host = argv[++i];
        } else if (std::strcmp(argv[i], "--cam-port") == 0 && i + 1 < argc) {
            cam_port = static_cast<uint16_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (std::strcmp(argv[i], "--cam-path") == 0 && i + 1 < argc) {
            cam_path = argv[++i];
        } else if (std::strcmp(argv[i], "--smoke-ms") == 0 && i + 1 < argc) {
            smoke_ms = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
            std::printf(
                "Usage: %s [--host IP] [--port 4210] [--cam-host IP] [--cam-port 18081] [--cam-path /stream] [--smoke-ms N]\n",
                argv[0]
            );
            return 0;
        }
    }

    if (SDL_Init(SDL_INIT_VIDEO | SDL_INIT_GAMECONTROLLER | SDL_INIT_TIMER) != 0) {
        std::fprintf(stderr, "cada_c2: SDL_Init failed: %s\n", SDL_GetError());
        return 1;
    }

    const char *glsl_version = "#version 130";
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_FLAGS, 0);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_CORE);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
    SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
    SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);

    Uint32 win_flags = SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE | SDL_WINDOW_ALLOW_HIGHDPI;
    if (smoke_ms != 0u) {
        win_flags |= SDL_WINDOW_HIDDEN;
    }

    SDL_Window *window = SDL_CreateWindow(
        "CaDA Autonomous Rover — Приладова панель C2 (Фаза 0.5 / Ampere)",
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        1440,
        860,
        win_flags
    );
    if (window == nullptr) {
        std::fprintf(stderr, "cada_c2: SDL_CreateWindow failed: %s\n", SDL_GetError());
        SDL_Quit();
        return 1;
    }

    SDL_GLContext gl_context = SDL_GL_CreateContext(window);
    if (gl_context == nullptr) {
        std::fprintf(stderr, "cada_c2: SDL_GL_CreateContext failed: %s\n", SDL_GetError());
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }
    SDL_GL_MakeCurrent(window, gl_context);
    SDL_GL_SetSwapInterval(1);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImPlot::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    io.IniFilename = nullptr;
    load_cyrillic_font(io);

    ImGui::StyleColorsDark();
    ImGuiStyle &style = ImGui::GetStyle();
    style.FrameRounding = 4.0f;
    style.WindowRounding = 6.0f;

    ImGui_ImplSDL2_InitForOpenGL(window, gl_context);
    ImGui_ImplOpenGL3_Init(glsl_version);

    cada_client_config_t cli_cfg = {
        host.c_str(),
        udp_port,
        CADA_HEARTBEAT_PERIOD_MS,
        CADA_SRC_OPERATOR,
        nullptr
    };
    cada_client_t *client = cada_client_create(&cli_cfg);
    if (client != nullptr) {
        (void)cada_client_start(client);
    }

    MjpegReceiver video;
    video.start(cam_host, cam_port, cam_path);

    SDL_GameController *pad = open_first_valid_gamepad();

    char host_buf[64] = {0};
    std::snprintf(host_buf, sizeof(host_buf), "%s", host.c_str());
    int port_ui = static_cast<int>(udp_port);
    char csv_buf[128] = "cada_telemetry.csv";

    int throttle_permille = 0;
    int steer_permille = 0;
    int cam_tilt_deg = 0;
    bool headlight = false;
    bool guard_mode = false;
    float deadzone_pct = 12.0f;
    AutopilotController autopilot;
    bool autopilot_preempt_notice = false;

    std::vector<cada_osc_sample_t> samples(CADA_OSC_HISTORY_CAP);
    std::vector<float> xs(CADA_OSC_HISTORY_CAP);
    std::vector<float> ys_vsys(CADA_OSC_HISTORY_CAP);
    std::vector<float> ys_isys(CADA_OSC_HISTORY_CAP);
    std::vector<float> ys_thr(CADA_OSC_HISTORY_CAP);
    std::vector<float> ys_rssi(CADA_OSC_HISTORY_CAP);

    const Uint64 start_ticks = SDL_GetTicks64();
    MjpegVideoStats last_vstats{};
    cada_client_snapshot_t last_snap{};

    bool quit = false;
    while (!quit) {
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            ImGui_ImplSDL2_ProcessEvent(&ev);
            if (ev.type == SDL_QUIT) {
                quit = true;
            } else if (ev.type == SDL_WINDOWEVENT &&
                       ev.window.event == SDL_WINDOWEVENT_CLOSE &&
                       ev.window.windowID == SDL_GetWindowID(window)) {
                quit = true;
            } else if (ev.type == SDL_KEYDOWN && ev.key.keysym.sym == SDLK_SPACE &&
                       !io.WantCaptureKeyboard) {
                autopilot.preempt();
                autopilot_preempt_notice = true;
                throttle_permille = 0;
                steer_permille = 0;
                cada_client_set_source(client, CADA_SRC_OPERATOR);
                cada_client_send_action(client, CADA_ACT_ESTOP, 0, 0);
            } else if (ev.type == SDL_CONTROLLERDEVICEADDED && pad == nullptr) {
                pad = open_first_valid_gamepad();
            } else if (ev.type == SDL_CONTROLLERDEVICEREMOVED && pad != nullptr) {
                SDL_Joystick *js = SDL_GameControllerGetJoystick(pad);
                if (js != nullptr && SDL_JoystickInstanceID(js) == ev.cdevice.which) {
                    SDL_GameControllerClose(pad);
                    pad = open_first_valid_gamepad();
                    autopilot.preempt();
                    throttle_permille = 0;
                    steer_permille = 0;
                    cada_client_set_source(client, CADA_SRC_OPERATOR);
                    cada_client_set_drive(client, 0, 0, static_cast<int8_t>(cam_tilt_deg), 0u);
                }
            } else if (ev.type == SDL_CONTROLLERBUTTONDOWN && pad != nullptr) {
                if (autopilot.enabled()) {
                    autopilot.preempt();
                    autopilot_preempt_notice = true;
                }
                cada_client_set_source(client, CADA_SRC_OPERATOR);
                switch (ev.cbutton.button) {
                    case SDL_CONTROLLER_BUTTON_A:
                        cada_client_send_action(
                            client,
                            CADA_ACT_START,
                            static_cast<int16_t>(throttle_permille),
                            static_cast<int16_t>(steer_permille)
                        );
                        break;
                    case SDL_CONTROLLER_BUTTON_B:
                        throttle_permille = 0;
                        steer_permille = 0;
                        cada_client_send_action(client, CADA_ACT_ESTOP, 0, 0);
                        break;
                    case SDL_CONTROLLER_BUTTON_X:
                        throttle_permille = 0;
                        steer_permille = 0;
                        cada_client_send_action(client, CADA_ACT_STOP, 0, 0);
                        break;
                    case SDL_CONTROLLER_BUTTON_Y:
                        cada_client_send_action(client, CADA_ACT_CLEAR_FAULT, 0, 0);
                        break;
                    case SDL_CONTROLLER_BUTTON_LEFTSHOULDER:
                        throttle_permille = 0;
                        steer_permille = 0;
                        cada_client_send_action(client, CADA_ACT_DISARM, 0, 0);
                        break;
                    case SDL_CONTROLLER_BUTTON_RIGHTSHOULDER:
                        cada_client_send_action(client, CADA_ACT_ARM, 0, 0);
                        break;
                    default:
                        break;
                }
            }
        }

        bool pad_override = false;
        if (pad != nullptr) {
            const Sint16 ax_x = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_LEFTX);
            const Sint16 ax_y = SDL_GameControllerGetAxis(pad, SDL_CONTROLLER_AXIS_LEFTY);
            const Sint16 inv_y = (ax_y == -32768) ? 32767 : static_cast<Sint16>(-ax_y);
            const int16_t pad_steer = apply_axis_deadzone(ax_x, deadzone_pct * 0.01f);
            const int16_t pad_thr = apply_axis_deadzone(inv_y, deadzone_pct * 0.01f);
            if (pad_steer != 0 || pad_thr != 0) {
                pad_override = true;
                steer_permille = pad_steer;
                throttle_permille = pad_thr;
            } else if (!autopilot.enabled()) {
                steer_permille = 0;
                throttle_permille = 0;
            }
        }

        cada_client_get_snapshot(client, &last_snap);
        const unsigned int video_tex = video.update_gl_texture(&last_vstats);

        const AutopilotDecision ap_dec = autopilot.step(
            pad_override,
            static_cast<int16_t>(throttle_permille),
            static_cast<int16_t>(steer_permille),
            last_snap.connected && last_snap.has_telem,
            last_vstats.marker_detected,
            last_vstats.marker_cx,
            last_vstats.width,
            last_snap.last_telem.range_front_mm,
            last_vstats.obstacle_detected || last_vstats.pet_detected
        );
        if (ap_dec.preempted) {
            autopilot_preempt_notice = true;
        }
        if (autopilot.enabled()) {
            throttle_permille = ap_dec.throttle_permille;
            steer_permille = ap_dec.steer_permille;
        }

        uint8_t cmd_flags = 0u;
        if (headlight) {
            cmd_flags |= static_cast<uint8_t>(CADA_CMD_FLAG_HEADLIGHT);
        }
        if (guard_mode) {
            cmd_flags |= static_cast<uint8_t>(CADA_CMD_FLAG_GUARD);
        }
        cada_client_set_source(client, ap_dec.source);
        cada_client_set_drive(
            client,
            ap_dec.throttle_permille,
            ap_dec.steer_permille,
            static_cast<int8_t>(cam_tilt_deg),
            cmd_flags
        );

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplSDL2_NewFrame();
        ImGui::NewFrame();

        ImGui::SetNextWindowPos(ImVec2(0.0f, 0.0f));
        ImGui::SetNextWindowSize(io.DisplaySize);
        ImGui::Begin(
            "CaDA C2 Main",
            nullptr,
            ImGuiWindowFlags_NoTitleBar | ImGuiWindowFlags_NoResize |
                ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse
        );

        /* Top Status Banner */
        const cada_state_t fsm_st = static_cast<cada_state_t>(last_snap.last_telem.fsm_state);
        ImGui::PushStyleColor(ImGuiCol_Button, state_badge_color(fsm_st));
        ImGui::Button(cada_state_name(fsm_st), ImVec2(190.0f, 34.0f));
        ImGui::PopStyleColor();
        ImGui::SameLine();
        ImGui::Text(
            "Зв'язок: %s | RTT: %.1f мс | TX/RX: %u/%u (CRC err: %u) | Аварії: %s",
            last_snap.connected ? "АКТИВНИЙ" : "ВТРАЧЕНО",
            static_cast<double>(last_snap.avg_rtt_ms),
            last_snap.tx_packets,
            last_snap.rx_packets,
            last_snap.rx_crc_errors,
            format_fault_flags(last_snap.last_telem.fault_flags).c_str()
        );
        ImGui::Separator();

        ImGui::Columns(2, "c2_cols", true);
        ImGui::SetColumnWidth(0, io.DisplaySize.x * 0.46f);

        /* Left Column: Video Feed + Drive Controls */
        ImGui::Text("Відеоканал ESP32-CAM (%s)", last_vstats.backend_label.c_str());
        if (video.gpu_compiled_in()) {
            bool pref_gpu = video.prefer_gpu();
            if (ImGui::Checkbox("Прискорення NVIDIA Ampere (nvJPEG + CUDA)", &pref_gpu)) {
                video.set_prefer_gpu(pref_gpu);
            }
        }
        if (video_tex != 0u && last_vstats.width > 0 && last_vstats.height > 0) {
            const float avail_w = ImGui::GetContentRegionAvail().x;
            const float aspect = static_cast<float>(last_vstats.height) /
                                 static_cast<float>(last_vstats.width);
            const ImVec2 img_sz(avail_w, std::min(avail_w * aspect, 360.0f));
            const ImVec2 img_p0 = ImGui::GetCursorScreenPos();
            ImGui::Image(
                static_cast<ImTextureID>(static_cast<uintptr_t>(video_tex)),
                img_sz
            );
            if (last_vstats.width > 0 && last_vstats.height > 0) {
                const float sx = img_sz.x / static_cast<float>(last_vstats.width);
                const float sy = img_sz.y / static_cast<float>(last_vstats.height);
                ImDrawList *dl = ImGui::GetWindowDrawList();
                if (last_vstats.marker_detected) {
                    const float cx = img_p0.x + static_cast<float>(last_vstats.marker_cx) * sx;
                    const float cy = img_p0.y + static_cast<float>(last_vstats.marker_cy) * sy;
                    dl->AddRect(
                        ImVec2(cx - 24.0f, cy - 24.0f),
                        ImVec2(cx + 24.0f, cy + 24.0f),
                        IM_COL32(40, 240, 120, 230),
                        4.0f,
                        0,
                        2.2f
                    );
                    dl->AddText(ImVec2(cx + 28.0f, cy - 10.0f), IM_COL32(40, 240, 120, 255), "ДОК-МІТКА");
                }
                if (last_vstats.obstacle_detected) {
                    const float cx = img_p0.x + static_cast<float>(last_vstats.obstacle_cx) * sx;
                    const float cy = img_p0.y + static_cast<float>(last_vstats.obstacle_cy) * sy;
                    dl->AddRect(
                        ImVec2(cx - 26.0f, cy - 26.0f),
                        ImVec2(cx + 26.0f, cy + 26.0f),
                        IM_COL32(255, 70, 70, 240),
                        4.0f,
                        0,
                        2.4f
                    );
                    dl->AddText(ImVec2(cx + 30.0f, cy - 10.0f), IM_COL32(255, 70, 70, 255), "ПЕРЕШКОДА");
                }
                if (last_vstats.pet_detected) {
                    const float cx = img_p0.x + static_cast<float>(last_vstats.pet_cx) * sx;
                    const float cy = img_p0.y + static_cast<float>(last_vstats.pet_cy) * sy;
                    dl->AddRect(
                        ImVec2(cx - 26.0f, cy - 26.0f),
                        ImVec2(cx + 26.0f, cy + 26.0f),
                        IM_COL32(255, 175, 50, 240),
                        4.0f,
                        0,
                        2.4f
                    );
                    dl->AddText(ImVec2(cx + 30.0f, cy - 10.0f), IM_COL32(255, 175, 50, 255), "ТВАРИНА");
                }
            }
            ImGui::Text(
                "Потік: %dx%d @ %.1f FPS | Декодування: %.2f мс | Мітка доку: %s",
                last_vstats.width,
                last_vstats.height,
                static_cast<double>(last_vstats.fps),
                static_cast<double>(last_vstats.decode_ms),
                last_vstats.marker_detected ? "ВИЯВЛЕНО" : "немає"
            );
        } else {
            ImGui::Dummy(ImVec2(ImGui::GetContentRegionAvail().x, 260.0f));
            ImGui::TextDisabled("Очікування потоку MJPEG (%s:%u%s)...", cam_host.c_str(), cam_port, cam_path.c_str());
        }

        ImGui::Separator();
        ImGui::Text("Керування скінченним автоматом безпеки");
        if (ImGui::Button("УЗБРОЇТИ (ARM)", ImVec2(150.0f, 32.0f))) {
            cada_client_send_action(client, CADA_ACT_ARM, 0, 0);
        }
        ImGui::SameLine();
        if (ImGui::Button("ПУСК (START)", ImVec2(140.0f, 32.0f))) {
            cada_client_send_action(
                client,
                CADA_ACT_START,
                static_cast<int16_t>(throttle_permille),
                static_cast<int16_t>(steer_permille)
            );
        }
        ImGui::SameLine();
        if (ImGui::Button("СТОП (STOP)", ImVec2(140.0f, 32.0f))) {
            autopilot.preempt();
            throttle_permille = 0;
            steer_permille = 0;
            cada_client_set_source(client, CADA_SRC_OPERATOR);
            cada_client_send_action(client, CADA_ACT_STOP, 0, 0);
        }
        ImGui::SameLine();
        if (ImGui::Button("РОЗЗБРОЇТИ", ImVec2(140.0f, 32.0f))) {
            autopilot.preempt();
            throttle_permille = 0;
            steer_permille = 0;
            cada_client_set_source(client, CADA_SRC_OPERATOR);
            cada_client_send_action(client, CADA_ACT_DISARM, 0, 0);
        }

        ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.82f, 0.12f, 0.12f, 1.0f));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImVec4(0.95f, 0.20f, 0.20f, 1.0f));
        if (ImGui::Button("АВАРІЙНИЙ СТОП — ESTOP (ПРОБІЛ / КНОПКА B)", ImVec2(-1.0f, 44.0f))) {
            autopilot.preempt();
            throttle_permille = 0;
            steer_permille = 0;
            cada_client_set_source(client, CADA_SRC_OPERATOR);
            cada_client_send_action(client, CADA_ACT_ESTOP, 0, 0);
        }
        ImGui::PopStyleColor(2);

        if (ImGui::Button("СКИНУТИ БЛОКУВАННЯ (CLEAR FAULT)", ImVec2(-1.0f, 30.0f))) {
            cada_client_set_source(client, CADA_SRC_OPERATOR);
            cada_client_send_action(client, CADA_ACT_CLEAR_FAULT, 0, 0);
        }

        bool ap_en = autopilot.enabled();
        if (ImGui::Checkbox("Автопілот наведення на док-мітку (CADA_SRC_AUTOPILOT)", &ap_en)) {
            autopilot.set_enabled(ap_en);
            if (ap_en) {
                autopilot_preempt_notice = false;
            } else {
                throttle_permille = 0;
                steer_permille = 0;
            }
        }
        if (autopilot_preempt_notice) {
            ImGui::SameLine();
            ImGui::TextColored(ImVec4(1.0f, 0.72f, 0.18f, 1.0f), "[Перехоплено оператором]");
        }

        if (ImGui::SliderInt("Тяга (‰)", &throttle_permille, -1000, 1000)) {
            autopilot.preempt();
        }
        if (ImGui::SliderInt("Кермо (‰)", &steer_permille, -1000, 1000)) {
            autopilot.preempt();
        }
        ImGui::SliderInt("Нахил камери (°)", &cam_tilt_deg, -45, 45);
        ImGui::SliderFloat("Мертва зона геймпада (%)", &deadzone_pct, 3.0f, 30.0f, "%.1f%%");
        ImGui::Checkbox("Фара", &headlight);
        ImGui::SameLine();
        ImGui::Checkbox("Режим варти", &guard_mode);
        ImGui::Text(
            "Геймпад: %s",
            pad != nullptr ? SDL_GameControllerName(pad) : "не підключено (клавіатура/миша)"
        );

        ImGui::Separator();
        ImGui::InputText("Вузол UDP", host_buf, sizeof(host_buf));
        ImGui::InputInt("Порт UDP", &port_ui);
        if (ImGui::Button("Перепідключити UDP")) {
            cada_client_destroy(client);
            cada_client_config_t ncfg = {
                host_buf,
                static_cast<uint16_t>(port_ui),
                CADA_HEARTBEAT_PERIOD_MS,
                CADA_SRC_OPERATOR,
                nullptr
            };
            client = cada_client_create(&ncfg);
            if (client != nullptr) {
                (void)cada_client_start(client);
            }
        }
        ImGui::InputText("Файл CSV", csv_buf, sizeof(csv_buf));
        ImGui::SameLine();
        if (!cada_client_is_logging(client)) {
            if (ImGui::Button("Запис CSV")) {
                (void)cada_client_set_csv_log(client, csv_buf);
            }
        } else {
            if (ImGui::Button("Зупинити CSV")) {
                (void)cada_client_set_csv_log(client, nullptr);
            }
        }

        /* Right Column: Sensor Readouts + ImPlot Oscillograms */
        ImGui::NextColumn();
        const cada_telem_frame_t &tlm = last_snap.last_telem;
        ImGui::Text(
            "Датчики: V_SYS = %.2f В | I_SYS = %d мА | Перешкода П/З = %u / %u мм | Імпульси SS41F = %u | T = %.1f °C",
            static_cast<double>(tlm.vsys_mv) * 0.001,
            static_cast<int>(tlm.isys_ma),
            static_cast<unsigned>(tlm.range_front_mm),
            static_cast<unsigned>(tlm.range_rear_mm),
            tlm.wheel_pulses,
            static_cast<double>(tlm.temp_deci_c) * 0.1
        );

        const size_t n_pts = cada_client_copy_history(client, samples.data(), samples.size());
        float t_max = 10.0f;
        for (size_t i = 0; i < n_pts; ++i) {
            xs[i] = samples[i].time_s;
            ys_vsys[i] = samples[i].vsys_v;
            ys_isys[i] = samples[i].isys_ma;
            ys_thr[i] = samples[i].throttle_pct;
            ys_rssi[i] = samples[i].rssi_dbm;
            if (xs[i] > t_max) t_max = xs[i];
        }
        const float t_min = std::max(0.0f, t_max - 20.0f);

        const float plot_h = (ImGui::GetContentRegionAvail().y - 24.0f) / 3.0f;

        if (ImPlot::BeginPlot("Напруга шини живлення V_SYS (В)", ImVec2(-1.0f, plot_h))) {
            ImPlot::SetupAxes("Час (с)", "В");
            ImPlot::SetupAxisLimits(ImAxis_X1, t_min, t_max, ImGuiCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y1, 2.8, 4.4, ImGuiCond_Once);
            if (n_pts > 0) {
                ImPlot::PlotLine("V_SYS", xs.data(), ys_vsys.data(), static_cast<int>(n_pts));
            }
            const double ref_arm = 3.30;
            const double ref_cut = 3.15;
            ImPlot::PlotInfLines("Мін. ARM (3.30 В)", &ref_arm, 1, ImPlotInfLinesFlags_Horizontal);
            ImPlot::PlotInfLines("Відсічка (3.15 В)", &ref_cut, 1, ImPlotInfLinesFlags_Horizontal);
            ImPlot::EndPlot();
        }

        if (ImPlot::BeginPlot("Струм навантаження I_SYS (мА)", ImVec2(-1.0f, plot_h))) {
            ImPlot::SetupAxes("Час (с)", "мА");
            ImPlot::SetupAxisLimits(ImAxis_X1, t_min, t_max, ImGuiCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y1, -250.0, 1000.0, ImGuiCond_Once);
            if (n_pts > 0) {
                ImPlot::PlotLine("I_SYS", xs.data(), ys_isys.data(), static_cast<int>(n_pts));
            }
            const double ref_ocp = 800.0;
            ImPlot::PlotInfLines("Поріг INA_ALERT (800 мА)", &ref_ocp, 1, ImPlotInfLinesFlags_Horizontal);
            ImPlot::EndPlot();
        }

        if (ImPlot::BeginPlot("Прикладена тяга (%) та RSSI (дБм)", ImVec2(-1.0f, plot_h))) {
            ImPlot::SetupAxes("Час (с)", "% / дБм");
            ImPlot::SetupAxisLimits(ImAxis_X1, t_min, t_max, ImGuiCond_Always);
            ImPlot::SetupAxisLimits(ImAxis_Y1, -105.0, 105.0, ImGuiCond_Once);
            if (n_pts > 0) {
                ImPlot::PlotLine("Тяга (%)", xs.data(), ys_thr.data(), static_cast<int>(n_pts));
                ImPlot::PlotLine("RSSI (дБм)", xs.data(), ys_rssi.data(), static_cast<int>(n_pts));
            }
            ImPlot::EndPlot();
        }

        ImGui::Columns(1);
        ImGui::End();

        ImGui::Render();
        glViewport(0, 0, static_cast<int>(io.DisplaySize.x), static_cast<int>(io.DisplaySize.y));
        glClearColor(0.08f, 0.09f, 0.11f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
        SDL_GL_SwapWindow(window);

        if (smoke_ms != 0u && (SDL_GetTicks64() - start_ticks) >= smoke_ms) {
            std::printf(
                "[cada_c2 smoke] connected=%d rx=%u video_frames=%u backend='%s' decode=%.2f ms trt=%d marker=%d obstacle=%d pet=%d\n",
                static_cast<int>(last_snap.connected),
                last_snap.rx_packets,
                last_vstats.frames_decoded,
                last_vstats.backend_label.c_str(),
                static_cast<double>(last_vstats.decode_ms),
                static_cast<int>(last_vstats.tensorrt_active),
                static_cast<int>(last_vstats.marker_detected),
                static_cast<int>(last_vstats.obstacle_detected),
                static_cast<int>(last_vstats.pet_detected)
            );
            quit = true;
        }
    }

    if (pad != nullptr) {
        SDL_GameControllerClose(pad);
    }
    video.stop();
    video.release_gl();
    cada_client_destroy(client);

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplSDL2_Shutdown();
    ImPlot::DestroyContext();
    ImGui::DestroyContext();

    SDL_GL_DeleteContext(gl_context);
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 0;
}
