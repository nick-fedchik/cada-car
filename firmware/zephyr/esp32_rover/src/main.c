#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "board_pins.h"
#include "cada_fsm.h"
#include "cada_proto.h"
#include "rover_runtime.h"

LOG_MODULE_REGISTER(cada_rover, LOG_LEVEL_INF);

/*
 * Zephyr RTOS port scaffold for ESP32-DOWD-V3.
 * Reuses the OS-free C11 safety core (core/) and shared hardware definitions (firmware/common/).
 * Migration target: port the FreeRTOS task/ISR bindings from firmware/freertos/esp32_rover/main/rover_main.c
 * to Zephyr PWM, I2C, GPIO callback, WDT, and zsock UDP APIs.
 */
int main(void) {
    cada_fsm_t fsm;
    cada_fsm_init(&fsm, (uint32_t)k_uptime_get_32());
    LOG_INF("CaDA Rover Zephyr scaffold ready (I2C SDA=%d SCL=%d, UDP port=%u)",
            CADA_PIN_I2C_SDA, CADA_PIN_I2C_SCL, (unsigned)CADA_UDP_PORT);

    while (1) {
        k_sleep(K_MSEC(1000));
    }
    return 0;
}
