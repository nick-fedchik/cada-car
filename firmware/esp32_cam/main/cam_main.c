#include "cam_protocol.h"
#include "cada_proto.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/*
 * ESP32-CAM UART2 coordination protocol (Issue #11, R5/R6 = 330 Ohm at 115200 baud):
 *   4-byte compact frame from main ESP32-DOWD-V3 (0xCA sync) and 4-byte marker report
 *   back to ESP32-DOWD-V3 (0xCB sync), defined in cam_protocol.h.
 *
 * Multipart HTTP boundary matches cada_c2/mjpeg_receiver.cpp & Android MjpegStreamReader.kt:
 *   Content-Type: multipart/x-mixed-replace;boundary=cadaframe
 */

/* Pure C11 contrast dock-marker centroid detector on grayscale/luma ROI (ADR-005, Issue #14).
   Computes horizontal error in [-1000..+1000] permille without floating-point or heap allocation. */
bool cada_cam_detect_dock_marker_luma(const uint8_t *luma,
                                      uint16_t width,
                                      uint16_t height,
                                      uint8_t dark_thresh,
                                      int16_t *out_err_permille) {
    if (luma == NULL || out_err_permille == NULL || width < 16u || height < 16u) {
        return false;
    }
    /* Scan lower 60% of frame where floor inductive pad target sits */
    const uint16_t y_start = (uint16_t)((height * 2u) / 5u);
    uint32_t dark_count = 0u;
    uint64_t x_sum = 0u;

    for (uint16_t y = y_start; y < height; ++y) {
        const size_t row_off = (size_t)y * (size_t)width;
        for (uint16_t x = 0u; x < width; ++x) {
            if (luma[row_off + x] <= dark_thresh) {
                dark_count++;
                x_sum += (uint64_t)x;
            }
        }
    }

    const uint32_t min_pixels = ((uint32_t)width * (uint32_t)(height - y_start)) / 50u; /* >= 2% */
    if (dark_count < min_pixels) {
        return false;
    }

    const int32_t cx_x2 = (int32_t)((x_sum * 2u) / dark_count);
    const int32_t w_i32 = (int32_t)width;
    const int32_t err = ((cx_x2 - w_i32) * 1000) / w_i32;
    if (err < -1000) {
        *out_err_permille = -1000;
    } else if (err > 1000) {
        *out_err_permille = 1000;
    } else {
        *out_err_permille = (int16_t)err;
    }
    return true;
}

#ifdef ESP_PLATFORM
#include "driver/uart.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

enum {
    CAM_UART_PORT = UART_NUM_1,
    CAM_UART_TXD  = 1,  /* U0TXD / IO1 or external header via 330 Ohm R6 */
    CAM_UART_RXD  = 3,  /* U0RXD / IO3 via 330 Ohm R5 */
    CAM_UART_BAUD = 115200
};

static const char *CAM_TAG = "cada_cam";
static volatile cada_cam_mode_t g_cam_mode = CADA_CAM_MODE_STREAM_VGA;
static volatile uint8_t g_jpeg_quality = 14u;

static esp_err_t mjpeg_root_handler(httpd_req_t *req) {
    /* Multipart header aligned with c2/mjpeg_receiver.cpp & Android MjpegStreamReader.kt
       (OV2640 frame capture activates when esp32-camera component is attached on hardware) */
    httpd_resp_set_type(req, "multipart/x-mixed-replace;boundary=cadaframe");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    if (g_cam_mode == CADA_CAM_MODE_SLEEP) {
        return httpd_resp_send(req, "", 0);
    }
    return httpd_resp_send(req, "--cadaframe\r\n", HTTPD_RESP_USE_STRLEN);
}

static void cam_uart_coord_task(void *arg) {
    (void)arg;
    cada_cam_uart_parser_t parser;
    cada_cam_uart_parser_init(&parser);
    uint8_t rx_buf[16];

    for (;;) {
        const int n = uart_read_bytes(CAM_UART_PORT, rx_buf, sizeof(rx_buf), pdMS_TO_TICKS(50));
        for (int i = 0; i < n; ++i) {
            cada_cam_uart_cmd_t cmd;
            if (cada_cam_uart_stream_feed(&parser, rx_buf[i], &cmd)) {
                g_cam_mode = cmd.mode;
                g_jpeg_quality = cmd.jpeg_quality;
                ESP_LOGI(CAM_TAG, "UART mode=%u quality=%u",
                         (unsigned)cmd.mode, (unsigned)cmd.jpeg_quality);
            }
        }
    }
}

void app_main(void) {
    esp_err_t nvs_rc = nvs_flash_init();
    if (nvs_rc == ESP_ERR_NVS_NO_FREE_PAGES || nvs_rc == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_rc = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_rc);
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    (void)esp_netif_create_default_wifi_sta();

    const uart_config_t ucfg = {
        .baud_rate = CAM_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT
    };
    ESP_ERROR_CHECK(uart_driver_install(CAM_UART_PORT, 256, 256, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(CAM_UART_PORT, &ucfg));
    ESP_ERROR_CHECK(uart_set_pin(CAM_UART_PORT, CAM_UART_TXD, CAM_UART_RXD,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    httpd_config_t hcfg = HTTPD_DEFAULT_CONFIG();
    hcfg.server_port = CADA_DEFAULT_MJPEG_PORT;
    httpd_handle_t server = NULL;
    if (httpd_start(&server, &hcfg) == ESP_OK) {
        const httpd_uri_t stream_uri = {
            .uri      = "/stream",
            .method   = HTTP_GET,
            .handler  = mjpeg_root_handler,
            .user_ctx = NULL
        };
        (void)httpd_register_uri_handler(server, &stream_uri);
    }

    xTaskCreate(cam_uart_coord_task, "cada_cam_uart", 3072, NULL, 5, NULL);
    ESP_LOGI(CAM_TAG, "ESP32-CAM OV2640 PSRAM scaffold ready (HTTP :%u/stream)",
             (unsigned)CADA_DEFAULT_MJPEG_PORT);
}
#endif
