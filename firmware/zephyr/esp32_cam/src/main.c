#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "cam_protocol.h"

LOG_MODULE_REGISTER(cada_cam, LOG_LEVEL_INF);

/*
 * Zephyr RTOS port scaffold for AI-Thinker ESP32-CAM.
 * Reuses the shared 4-byte UART2 coordination codec in firmware/common/cam_protocol.h.
 */
int main(void) {
    cada_cam_uart_parser_t parser;
    cada_cam_uart_parser_init(&parser);
    LOG_INF("CaDA ESP32-CAM Zephyr scaffold ready (UART sync=0x%02X)",
            (unsigned)CADA_CAM_UART_CMD_SYNC);

    while (1) {
        k_sleep(K_MSEC(1000));
    }
    return 0;
}
