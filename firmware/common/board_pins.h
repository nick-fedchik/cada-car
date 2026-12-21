#ifndef CADA_BOARD_PINS_H
#define CADA_BOARD_PINS_H

/* Exact 30-pin ESP32-DOWD-V3 mapping from docs/wiring-and-layout.md (Tables 3 & 4) */
enum {
    /* Floor 1 MX1508 H-bridge 20 kHz LEDC PWM outputs (via J_STACK XP1:7..10) */
    CADA_PIN_DRV_IN1     = 25, /* L8 / 15F -> U2 IN1+IN3 (260SC forward) */
    CADA_PIN_DRV_IN2     = 26, /* L9 / 14F -> U2 IN2+IN4 (260SC reverse) */
    CADA_PIN_STR_IN3     = 27, /* L10/ 13F -> U3 IN1 (F130 steer left) */
    CADA_PIN_STR_IN4     = 33, /* L7 / 16F -> U3 IN2 (F130 steer right) */

    /* Input-only pins GPIO34..39 (require external 10 kOhm to +3V3 for open-drain) */
    CADA_PIN_INA_ALERT   = 34, /* L4 / 19F <- INA226 ALE (R3 = 10 kOhm to +3V3, active-low) */
    CADA_PIN_RCWL_OUT    = 35, /* L5 / 18F <- RCWL-0516 microwave Doppler (3.3 V push-pull) */
    CADA_PIN_MIC_ADC     = 36, /* L2 / 21F <- GY-MAX4466 analog audio (ADC1_CH0) */
    CADA_PIN_WHEEL_HALL  = 39, /* L3 / 20F <- SS41F Hall odometer (R2 = 10 kOhm to +3V3, PCNT) */

    /* Auxiliary digital control & interrupts on Floor 2 */
    CADA_PIN_PIR_SR505   = 32, /* L6 / 17F <- SR-505 passive IR sensor / WPT_CTRL */
    CADA_PIN_SG90_SERVO  = 14, /* L11/ 12F -> SG-90 50 Hz camera tilt servo */
    CADA_PIN_IMU_INT1    = 13, /* L13/ 10F <- LSM6DS3 shock/rollover interrupt */
    CADA_PIN_APDS_INT    = 4,  /* R11/ 12P <- APDS-9960 gesture interrupt */
    CADA_PIN_HEADLIGHT   = 23, /* R1 / 22P -> HL1 LEDs via R4 = 330 Ohm */

    /* Shared 400 kHz 3.3 V I2C bus & VL53L0X XSHUT address lines */
    CADA_PIN_I2C_SDA     = 21, /* R5 / 18P <-> 7 sensors + optional SSD1306 */
    CADA_PIN_I2C_SCL     = 22, /* R2 / 21P <-> 400 kHz I2C clock */
    CADA_PIN_XSHUT_FRONT = 18, /* R7 / 16P -> U14 VL53L0X #1 (0x29 -> 0x30) */
    CADA_PIN_XSHUT_REAR  = 19, /* R6 / 17P -> U15 VL53L0X #2 (0x29 -> 0x31) */

    /* Protected UART2 link (via R5/R6 = 330 Ohm) to ESP32-CAM U16 */
    CADA_PIN_CAM_UART_RX = 16, /* R10/ 13P <- ESP32-CAM U0T */
    CADA_PIN_CAM_UART_TX = 17, /* R9 / 14P -> ESP32-CAM U0R */

    /* LEDC 20 kHz 10-bit PWM & 400 kHz I2C parameters */
    CADA_I2C_FREQ_HZ     = 400000u,
    CADA_LEDC_FREQ_HZ    = 20000u,
    CADA_LEDC_DUTY_MAX   = 1023u,
    CADA_TWDT_TIMEOUT_MS = 300u
};

#endif /* CADA_BOARD_PINS_H */
