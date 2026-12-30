#ifndef CADA_I2C_DRIVERS_H
#define CADA_I2C_DRIVERS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    CADA_I2C_ADDR_MAG_QMC5883  = 0x0Du,
    CADA_I2C_ADDR_MAG_HMC5883  = 0x1Eu,
    CADA_I2C_ADDR_VL53L0X_DEF  = 0x29u,
    CADA_I2C_ADDR_VL53L0X_FRNT = 0x30u,
    CADA_I2C_ADDR_VL53L0X_REAR = 0x31u,
    CADA_I2C_ADDR_APDS9960     = 0x39u,
    CADA_I2C_ADDR_SSD1306      = 0x3Cu,
    CADA_I2C_ADDR_HDC1080      = 0x40u,
    CADA_I2C_ADDR_INA226       = 0x41u, /* A0 bridged to VS on Board #1 */
    CADA_I2C_ADDR_INA226_NOBRIDGE = 0x40u, /* shares the address with HDC1080 */
    CADA_I2C_ADDR_LSM6DS3      = 0x6Au
};

enum {
    CADA_INA226_REG_CONFIG      = 0x00u,
    CADA_INA226_REG_SHUNT_VOLT  = 0x01u,
    CADA_INA226_REG_BUS_VOLT    = 0x02u,
    CADA_INA226_REG_POWER       = 0x03u,
    CADA_INA226_REG_CURRENT     = 0x04u,
    CADA_INA226_REG_CALIBRATION = 0x05u,
    CADA_INA226_REG_MASK_ENABLE = 0x06u,
    CADA_INA226_REG_ALERT_LIMIT = 0x07u,
    CADA_INA226_REG_MANUF_ID    = 0xFEu,
    CADA_INA226_REG_DIE_ID      = 0xFFu,
    CADA_INA226_MANUF_TI        = 0x5449u,
    CADA_INA226_DIE_ID_VAL      = 0x2260u
};

/* Hardware-neutral I2C HAL callbacks (OS-free C11, zero heap allocation) */
typedef struct {
    void *ctx;
    bool (*write_bytes)(void *ctx, uint8_t dev_addr, const uint8_t *data, size_t len);
    bool (*write_read)(void *ctx, uint8_t dev_addr, const uint8_t *tx, size_t tx_len,
                       uint8_t *rx, size_t rx_len);
    void (*set_xshut)(void *ctx, uint8_t sensor_index, bool level_high);
    void (*recover_scl_9clocks)(void *ctx);
    void (*delay_us)(void *ctx, uint32_t us);
} cada_i2c_bus_t;

typedef struct {
    uint8_t  i2c_addr;
    uint16_t shunt_mohm;      /* 100 mOhm (R100) or 25 mOhm (shunted high-range) */
    uint16_t current_lsb_ua;  /* e.g., 100 uA/bit -> +/- 3.276 A range */
    uint16_t alert_limit_ma;  /* e.g., 800 mA hardware comparator threshold */
    uint16_t cal_reg;
} cada_ina226_cfg_t;

typedef struct {
    uint16_t vsys_mv;
    int16_t  isys_ma;         /* > 0 traction discharge, < 0 inductive charging */
    int32_t  shunt_uv;
    bool     alert_latched;
} cada_ina226_sample_t;

/* v2.0 rear bus carries only the rear VL53L0X (XSHUT index 1); the front one is on the camera's own bus. */
bool cada_vl53l0x_assign_rear_address(const cada_i2c_bus_t *bus, uint8_t rear_addr);

/* Compute exact INA226 calibration word: CAL = floor(5120000 / (current_lsb_ua * shunt_mohm)) */
uint16_t cada_ina226_compute_cal(uint16_t shunt_mohm, uint16_t current_lsb_ua);

/* Compute Shunt Over-Voltage (SOL) Alert Limit word in 2.5 uV LSBs */
uint16_t cada_ina226_compute_sol_limit(uint16_t shunt_mohm, uint16_t alert_limit_ma);

/* Initialize INA226 (0x41), verify TI ID, program calibration & active-low SOL alert on ALE */
bool cada_ina226_init(const cada_i2c_bus_t *bus, cada_ina226_cfg_t *cfg);

/* Non-blocking sample of VBUS (1.25 mV/LSB) and bidirectional signed current */
bool cada_ina226_read(const cada_i2c_bus_t *bus, const cada_ina226_cfg_t *cfg,
                      cada_ina226_sample_t *out);

/* Reassign dual VL53L0X sensors from factory 0x29 to 0x30 (front) and 0x31 (rear) via XSHUT */
bool cada_vl53l0x_assign_dual_addresses(const cada_i2c_bus_t *bus,
                                        uint8_t front_addr,
                                        uint8_t rear_addr);

/* Convert raw 16-bit HDC1080 temperature word into signed 0.1 degC (deci-Celsius) */
int16_t cada_hdc1080_raw_to_deci_c(uint16_t raw_temp);

/* Convert raw 16-bit HDC1080 humidity word into 0.1 %RH (permille) */
uint16_t cada_hdc1080_raw_to_permille_rh(uint16_t raw_hum);

/* Format 4-line compact ASCII status page (4 x 21 chars) for 0.96" SSD1306 OLED */
void cada_ssd1306_format_status(char out_lines[4][22],
                                uint8_t fsm_state,
                                uint16_t fault_flags,
                                uint16_t vsys_mv,
                                int16_t isys_ma,
                                int8_t rssi_dbm);

/* One screen refresh = 4 text lines x 4 horizontal parts */
#define CADA_SSD1306_CHUNKS 16u

/* Configure a 128x64 SSD1306 and clear it; false if the panel does not answer */
bool cada_ssd1306_init(const cada_i2c_bus_t *bus);

/* Send 32 columns of one text line (< 1 ms at 400 kHz); chunk is 0..CADA_SSD1306_CHUNKS-1 */
bool cada_ssd1306_write_chunk(const cada_i2c_bus_t *bus, const char lines[4][22], uint8_t chunk);

#ifdef __cplusplus
}
#endif

#endif /* CADA_I2C_DRIVERS_H */
