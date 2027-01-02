#ifndef CADA_BOARD_PINS_H
#define CADA_BOARD_PINS_H

/* Rear controller U6 (ESP32-DOWD-V3, 30 pins) on board MB2, revision v2.0.
   Source: docs/wiring-and-layout.md, Tables 4 and 5. Holes are MB2 perfboard coordinates. */
enum {
    /* MX1508 U2 on MB1, 20 kHz LEDC PWM through XP1:1..4 */
    CADA_PIN_DRV_IN1     = 25, /* 13J -> XP1:4 -> U2 IN1 (260SC forward) */
    CADA_PIN_DRV_IN2     = 26, /* 13I -> XP1:3 -> U2 IN2 (260SC reverse) */
    CADA_PIN_STR_IN3     = 27, /* 13H -> XP1:2 -> U2 IN3 (F130; steers right as installed) */
    CADA_PIN_STR_IN4     = 33, /* 13K -> XP1:1 -> U2 IN4 (F130; steers left as installed) */

    /* Input-only pins */
    CADA_PIN_INA_ALERT   = 34, /* 13N <- XP1:6 <- INA226 ALE, external 10 kOhm R3 */
    CADA_PIN_RCWL_OUT    = 35, /* 13M <- XP2:5 <- RCWL-0516 on FB1; floats if the radar is absent */

    CADA_PIN_IMU_INT1    = 13, /* 13E <- LSM6DS3 INT1 */
    CADA_PIN_XSHUT_REAR  = 19, /* 23L -> U15 VL53L0X rear (0x29 -> 0x31) */

    /* Rear lights through R4..R7 to J4 */
    CADA_PIN_TAIL_STOP   = 5,  /* 23J -> R4 -> HL5 */
    CADA_PIN_REVERSE     = 18, /* 23K -> R5 -> HL6 */
    CADA_PIN_TURN_RL     = 14, /* 13G -> R6 -> HL7 */
    CADA_PIN_TURN_RR     = 23, /* 23Q -> R7 -> HL8 */

    CADA_PIN_BUZZER      = 32, /* 13L -> R2 -> BZ1 piezo */

    CADA_PIN_I2C_SDA     = 21, /* 23M */
    CADA_PIN_I2C_SCL     = 22, /* 23P */

    /* UART2 to ESP32-CAM through XP2:3..4 */
    CADA_PIN_CAM_UART_RX = 16, /* 23H <- XP2:4 */
    CADA_PIN_CAM_UART_TX = 17, /* 23I -> XP2:3 */

    CADA_I2C_FREQ_HZ     = 400000u,
    CADA_LEDC_FREQ_HZ    = 20000u,
    CADA_LEDC_DUTY_MAX   = 1023u,
    CADA_TWDT_TIMEOUT_MS = 300u
};

#endif /* CADA_BOARD_PINS_H */
