#include "cada_i2c_drivers.h"
#include "cada_proto.h"

#include <stdio.h>
#include <string.h>

enum {
    /* Continuous shunt+bus, 4-sample avg, 1.1 ms VBUS & VSHUNT conversion: 0x4327 */
    INA226_CONFIG_CONT_AVG4_1M1 = 0x4327u,
    /* Mask/Enable: SOL (bit 15) = 1, LEN (bit 0) = 1 latched until Mask/Enable read */
    INA226_MASK_SOL_LATCHED     = 0x8001u,
    INA226_MASK_AFF_BIT         = (1u << 4),
    /* VL53L0X I2C_SLAVE_DEVICE_ADDRESS register */
    VL53L0X_REG_SLAVE_ADDR      = 0x8Au,
    VL53L0X_REG_MODEL_ID        = 0xC0u,
    VL53L0X_EXPECTED_MODEL_ID   = 0xEEu
};

static bool i2c_write_reg16_be(const cada_i2c_bus_t *bus, uint8_t addr, uint8_t reg, uint16_t val) {
    uint8_t buf[3];
    buf[0] = reg;
    buf[1] = (uint8_t)((val >> 8u) & 0xFFu);
    buf[2] = (uint8_t)(val & 0xFFu);
    if (bus->write_bytes(bus->ctx, addr, buf, sizeof(buf))) {
        return true;
    }
    if (bus->recover_scl_9clocks != NULL) {
        bus->recover_scl_9clocks(bus->ctx);
    }
    return bus->write_bytes(bus->ctx, addr, buf, sizeof(buf));
}

static bool i2c_read_reg16_be(const cada_i2c_bus_t *bus, uint8_t addr, uint8_t reg, uint16_t *out) {
    uint8_t rx[2] = {0u, 0u};
    if (!bus->write_read(bus->ctx, addr, &reg, 1u, rx, sizeof(rx))) {
        if (bus->recover_scl_9clocks != NULL) {
            bus->recover_scl_9clocks(bus->ctx);
        }
        if (!bus->write_read(bus->ctx, addr, &reg, 1u, rx, sizeof(rx))) {
            return false;
        }
    }
    *out = (uint16_t)(((uint16_t)rx[0] << 8u) | (uint16_t)rx[1]);
    return true;
}

uint16_t cada_ina226_compute_cal(uint16_t shunt_mohm, uint16_t current_lsb_ua) {
    if (shunt_mohm == 0u || current_lsb_ua == 0u) {
        return 0u;
    }
    /* TI INA226 datasheet eq (1): CAL = trunc(0.00512 / (Current_LSB * R_SHUNT))
       With Current_LSB in uA (1e-6 A) and R_SHUNT in mOhm (1e-3 Ohm):
       0.00512 / (lsb_ua * 1e-6 * shunt_mohm * 1e-3) = 5,120,000 / (lsb_ua * shunt_mohm) */
    const uint32_t denom = (uint32_t)shunt_mohm * (uint32_t)current_lsb_ua;
    const uint32_t cal = 5120000u / denom;
    return (cal > 0x7FFFu) ? 0x7FFFu : (uint16_t)cal;
}

uint16_t cada_ina226_compute_sol_limit(uint16_t shunt_mohm, uint16_t alert_limit_ma) {
    /* V_shunt(uV) = alert_limit_ma (1e-3 A) * shunt_mohm (1e-3 Ohm) * 1e6 = ma * mohm (uV).
       INA226 Shunt Voltage register LSB = 2.5 uV -> raw = (uV * 2) / 5. */
    const uint32_t shunt_uv = (uint32_t)alert_limit_ma * (uint32_t)shunt_mohm;
    const uint32_t raw = (shunt_uv * 2u + 2u) / 5u;
    return (raw > 0x7FFFu) ? 0x7FFFu : (uint16_t)raw;
}

static bool ina226_identify(const cada_i2c_bus_t *bus, uint8_t addr) {
    uint16_t manuf = 0u;
    uint16_t die = 0u;
    return i2c_read_reg16_be(bus, addr, CADA_INA226_REG_MANUF_ID, &manuf) &&
           i2c_read_reg16_be(bus, addr, CADA_INA226_REG_DIE_ID, &die) &&
           manuf == CADA_INA226_MANUF_TI && (die & 0xFFF0u) == CADA_INA226_DIE_ID_VAL;
}

bool cada_ina226_init(const cada_i2c_bus_t *bus, cada_ina226_cfg_t *cfg) {
    if (bus == NULL || bus->write_bytes == NULL || bus->write_read == NULL || cfg == NULL) {
        return false;
    }
    if (cfg->i2c_addr == 0u) {
        cfg->i2c_addr = CADA_I2C_ADDR_INA226;
    }
    if (cfg->shunt_mohm == 0u) {
        cfg->shunt_mohm = 100u;
    }
    if (cfg->current_lsb_ua == 0u) {
        cfg->current_lsb_ua = 100u; /* 0.1 mA/bit -> +/- 3276 mA signed range */
    }
    if (cfg->alert_limit_ma == 0u) {
        cfg->alert_limit_ma = 800u; /* 0.80 A overcurrent hardware cutoff */
    }

    if (!ina226_identify(bus, cfg->i2c_addr)) {
        /* Module without the A0 -> VS solder bridge answers at 0x40 */
        if (cfg->i2c_addr != CADA_I2C_ADDR_INA226 ||
            !ina226_identify(bus, CADA_I2C_ADDR_INA226_NOBRIDGE)) {
            return false;
        }
        cfg->i2c_addr = CADA_I2C_ADDR_INA226_NOBRIDGE;
    }

    cfg->cal_reg = cada_ina226_compute_cal(cfg->shunt_mohm, cfg->current_lsb_ua);
    if (cfg->cal_reg == 0u) {
        return false;
    }
    const uint16_t sol_lim = cada_ina226_compute_sol_limit(cfg->shunt_mohm, cfg->alert_limit_ma);

    if (!i2c_write_reg16_be(bus, cfg->i2c_addr, CADA_INA226_REG_CONFIG, INA226_CONFIG_CONT_AVG4_1M1)) {
        return false;
    }
    if (!i2c_write_reg16_be(bus, cfg->i2c_addr, CADA_INA226_REG_CALIBRATION, cfg->cal_reg)) {
        return false;
    }
    if (!i2c_write_reg16_be(bus, cfg->i2c_addr, CADA_INA226_REG_ALERT_LIMIT, sol_lim)) {
        return false;
    }
    if (!i2c_write_reg16_be(bus, cfg->i2c_addr, CADA_INA226_REG_MASK_ENABLE, INA226_MASK_SOL_LATCHED)) {
        return false;
    }
    return true;
}

bool cada_ina226_read(const cada_i2c_bus_t *bus, const cada_ina226_cfg_t *cfg,
                      cada_ina226_sample_t *out) {
    if (bus == NULL || bus->write_read == NULL || cfg == NULL || out == NULL) {
        return false;
    }
    uint16_t raw_bus = 0u;
    uint16_t raw_shunt_u = 0u;
    uint16_t raw_cur_u = 0u;
    uint16_t mask_en = 0u;

    if (!i2c_read_reg16_be(bus, cfg->i2c_addr, CADA_INA226_REG_BUS_VOLT, &raw_bus) ||
        !i2c_read_reg16_be(bus, cfg->i2c_addr, CADA_INA226_REG_SHUNT_VOLT, &raw_shunt_u) ||
        !i2c_read_reg16_be(bus, cfg->i2c_addr, CADA_INA226_REG_CURRENT, &raw_cur_u) ||
        !i2c_read_reg16_be(bus, cfg->i2c_addr, CADA_INA226_REG_MASK_ENABLE, &mask_en)) {
        return false;
    }

    /* Bus Voltage LSB = 1.25 mV -> mv = (raw_bus * 5 + 2) / 4 */
    const uint32_t mv = ((uint32_t)(raw_bus & 0x7FFFu) * 5u + 2u) / 4u;
    out->vsys_mv = (mv > 0xFFFFu) ? 0xFFFFu : (uint16_t)mv;

    /* Shunt Voltage LSB = 2.5 uV -> uv = (signed_raw * 5) / 2 */
    const int16_t raw_shunt = (int16_t)raw_shunt_u;
    out->shunt_uv = ((int32_t)raw_shunt * 5) / 2;

    /* Signed current: ma = (raw_cur * current_lsb_ua) / 1000 with symmetric rounding */
    const int16_t raw_cur = (int16_t)raw_cur_u;
    const int32_t ua = (int32_t)raw_cur * (int32_t)cfg->current_lsb_ua;
    const int32_t ma = (ua >= 0) ? ((ua + 500) / 1000) : ((ua - 500) / 1000);
    if (ma > 32767) {
        out->isys_ma = 32767;
    } else if (ma < -32768) {
        out->isys_ma = -32768;
    } else {
        out->isys_ma = (int16_t)ma;
    }

    out->alert_latched = (mask_en & INA226_MASK_AFF_BIT) != 0u;
    return true;
}

static bool vl53l0x_set_addr_single(const cada_i2c_bus_t *bus, uint8_t new_addr) {
    uint8_t reg_model = VL53L0X_REG_MODEL_ID;
    uint8_t model_id = 0u;
    if (!bus->write_read(bus->ctx, CADA_I2C_ADDR_VL53L0X_DEF, &reg_model, 1u, &model_id, 1u)) {
        return false;
    }
    if (model_id != VL53L0X_EXPECTED_MODEL_ID) {
        return false;
    }
    const uint8_t tx[2] = {VL53L0X_REG_SLAVE_ADDR, (uint8_t)(new_addr & 0x7Fu)};
    if (!bus->write_bytes(bus->ctx, CADA_I2C_ADDR_VL53L0X_DEF, tx, sizeof(tx))) {
        return false;
    }
    model_id = 0u;
    if (!bus->write_read(bus->ctx, new_addr, &reg_model, 1u, &model_id, 1u)) {
        return false;
    }
    return model_id == VL53L0X_EXPECTED_MODEL_ID;
}

bool cada_vl53l0x_assign_dual_addresses(const cada_i2c_bus_t *bus,
                                        uint8_t front_addr,
                                        uint8_t rear_addr) {
    if (bus == NULL || bus->write_bytes == NULL || bus->write_read == NULL ||
        bus->set_xshut == NULL || front_addr == rear_addr ||
        front_addr == CADA_I2C_ADDR_VL53L0X_DEF || rear_addr == CADA_I2C_ADDR_VL53L0X_DEF) {
        return false;
    }

    /* 1. Hold both sensors in hardware shutdown (GPIO18=0, GPIO19=0) */
    bus->set_xshut(bus->ctx, 0u, false);
    bus->set_xshut(bus->ctx, 1u, false);
    if (bus->delay_us != NULL) {
        bus->delay_us(bus->ctx, 2000u);
    }

    /* 2. Release front sensor (GPIO18=1), wait boot (~1.5 ms), assign 0x30 */
    bus->set_xshut(bus->ctx, 0u, true);
    if (bus->delay_us != NULL) {
        bus->delay_us(bus->ctx, 2000u);
    }
    if (!vl53l0x_set_addr_single(bus, front_addr)) {
        return false;
    }

    /* 3. Release rear sensor (GPIO19=1), wait boot (~1.5 ms), assign 0x31 */
    bus->set_xshut(bus->ctx, 1u, true);
    if (bus->delay_us != NULL) {
        bus->delay_us(bus->ctx, 2000u);
    }
    return vl53l0x_set_addr_single(bus, rear_addr);
}

bool cada_vl53l0x_assign_rear_address(const cada_i2c_bus_t *bus, uint8_t rear_addr) {
    if (bus == NULL || bus->write_bytes == NULL || bus->write_read == NULL ||
        bus->set_xshut == NULL || rear_addr == CADA_I2C_ADDR_VL53L0X_DEF) {
        return false;
    }
    bus->set_xshut(bus->ctx, 1u, false);
    if (bus->delay_us != NULL) {
        bus->delay_us(bus->ctx, 2000u);
    }
    bus->set_xshut(bus->ctx, 1u, true);
    if (bus->delay_us != NULL) {
        bus->delay_us(bus->ctx, 2000u);
    }
    return vl53l0x_set_addr_single(bus, rear_addr);
}

int16_t cada_hdc1080_raw_to_deci_c(uint16_t raw_temp) {
    /* Datasheet: T(degC) = (raw / 65536) * 165 - 40 -> deci_c = (raw * 1650) / 65536 - 400 */
    const int32_t deci = (int32_t)(((uint32_t)raw_temp * 1650u + 32768u) >> 16u) - 400;
    return (int16_t)deci;
}

uint16_t cada_hdc1080_raw_to_permille_rh(uint16_t raw_hum) {
    /* Datasheet: RH(%) = (raw / 65536) * 100 -> permille = (raw * 1000) / 65536 */
    const uint32_t pm = ((uint32_t)raw_hum * 1000u + 32768u) >> 16u;
    return (pm > 1000u) ? 1000u : (uint16_t)pm;
}

static const char *state_short_name(uint8_t st) {
    switch ((cada_state_t)st) {
        case CADA_STATE_INIT:          return "INIT";
        case CADA_STATE_DISARMED:      return "DISARM";
        case CADA_STATE_ARMED:         return "ARMED";
        case CADA_STATE_RAMP_UP:       return "RAMP+";
        case CADA_STATE_RUNNING:       return "RUN";
        case CADA_STATE_RAMP_DOWN:     return "RAMP-";
        case CADA_STATE_FAULT_LOCKOUT: return "FAULT";
        default:                       return "UNKN";
    }
}

/* 5x7 column glyphs, bit 0 = top pixel */
static const uint8_t *ssd1306_glyph(char c) {
    static const uint8_t digits[10][5] = {
        {0x3E, 0x51, 0x49, 0x45, 0x3E}, {0x00, 0x42, 0x7F, 0x40, 0x00},
        {0x42, 0x61, 0x51, 0x49, 0x46}, {0x21, 0x41, 0x45, 0x4B, 0x31},
        {0x18, 0x14, 0x12, 0x7F, 0x10}, {0x27, 0x45, 0x45, 0x45, 0x39},
        {0x3C, 0x4A, 0x49, 0x49, 0x30}, {0x01, 0x71, 0x09, 0x05, 0x03},
        {0x36, 0x49, 0x49, 0x49, 0x36}, {0x06, 0x49, 0x49, 0x29, 0x1E}
    };
    static const uint8_t letters[26][5] = {
        {0x7E, 0x11, 0x11, 0x11, 0x7E}, {0x7F, 0x49, 0x49, 0x49, 0x36},
        {0x3E, 0x41, 0x41, 0x41, 0x22}, {0x7F, 0x41, 0x41, 0x22, 0x1C},
        {0x7F, 0x49, 0x49, 0x49, 0x41}, {0x7F, 0x09, 0x09, 0x09, 0x01},
        {0x3E, 0x41, 0x49, 0x49, 0x7A}, {0x7F, 0x08, 0x08, 0x08, 0x7F},
        {0x00, 0x41, 0x7F, 0x41, 0x00}, {0x20, 0x40, 0x41, 0x3F, 0x01},
        {0x7F, 0x08, 0x14, 0x22, 0x41}, {0x7F, 0x40, 0x40, 0x40, 0x40},
        {0x7F, 0x02, 0x0C, 0x02, 0x7F}, {0x7F, 0x04, 0x08, 0x10, 0x7F},
        {0x3E, 0x41, 0x41, 0x41, 0x3E}, {0x7F, 0x09, 0x09, 0x09, 0x06},
        {0x3E, 0x41, 0x51, 0x21, 0x5E}, {0x7F, 0x09, 0x19, 0x29, 0x46},
        {0x46, 0x49, 0x49, 0x49, 0x31}, {0x01, 0x01, 0x7F, 0x01, 0x01},
        {0x3F, 0x40, 0x40, 0x40, 0x3F}, {0x1F, 0x20, 0x40, 0x20, 0x1F},
        {0x3F, 0x40, 0x38, 0x40, 0x3F}, {0x63, 0x14, 0x08, 0x14, 0x63},
        {0x07, 0x08, 0x70, 0x08, 0x07}, {0x61, 0x51, 0x49, 0x45, 0x43}
    };
    static const uint8_t blank[5] = {0x00, 0x00, 0x00, 0x00, 0x00};
    static const uint8_t plus[5] = {0x08, 0x08, 0x3E, 0x08, 0x08};
    static const uint8_t minus[5] = {0x08, 0x08, 0x08, 0x08, 0x08};
    static const uint8_t dot[5] = {0x00, 0x60, 0x60, 0x00, 0x00};
    static const uint8_t colon[5] = {0x00, 0x36, 0x36, 0x00, 0x00};

    if (c >= '0' && c <= '9') return digits[c - '0'];
    if (c >= 'A' && c <= 'Z') return letters[c - 'A'];
    if (c >= 'a' && c <= 'z') return letters[c - 'a'];
    if (c == '+') return plus;
    if (c == '-') return minus;
    if (c == '.') return dot;
    if (c == ':') return colon;
    return blank;
}

static bool ssd1306_send_columns(const cada_i2c_bus_t *bus, uint8_t page, uint8_t col,
                                 const uint8_t *data40) {
    const uint8_t pos[4] = {
        0x00u, (uint8_t)(0xB0u | page), (uint8_t)(col & 0x0Fu), (uint8_t)(0x10u | (col >> 4u))
    };
    return bus->write_bytes(bus->ctx, CADA_I2C_ADDR_SSD1306, pos, sizeof(pos)) &&
           bus->write_bytes(bus->ctx, CADA_I2C_ADDR_SSD1306, data40, 33u);
}

bool cada_ssd1306_init(const cada_i2c_bus_t *bus) {
    static const uint8_t setup[] = {
        0x00u,                      /* command stream */
        0xAEu, 0xD5u, 0x80u, 0xA8u, 0x3Fu, 0xD3u, 0x00u, 0x40u,
        0x8Du, 0x14u,               /* internal charge pump */
        0x20u, 0x02u,               /* page addressing */
        0xA1u, 0xC8u,               /* upright with the pin header on top */
        0xDAu, 0x12u, 0x81u, 0x7Fu, 0xD9u, 0xF1u, 0xDBu, 0x40u, 0xA4u, 0xA6u, 0xAFu
    };
    if (bus == NULL || bus->write_bytes == NULL ||
        !bus->write_bytes(bus->ctx, CADA_I2C_ADDR_SSD1306, setup, sizeof(setup))) {
        return false;
    }
    const uint8_t zeros[33] = {0x40u};
    for (uint8_t page = 0u; page < 8u; ++page) {
        for (uint8_t part = 0u; part < 4u; ++part) {
            if (!ssd1306_send_columns(bus, page, (uint8_t)(part * 32u), zeros)) {
                return false;
            }
        }
    }
    return true;
}

bool cada_ssd1306_write_chunk(const cada_i2c_bus_t *bus, const char lines[4][22], uint8_t chunk) {
    if (bus == NULL || bus->write_bytes == NULL || lines == NULL || chunk >= CADA_SSD1306_CHUNKS) {
        return false;
    }
    const uint8_t line = (uint8_t)(chunk / 4u);
    const uint8_t first_col = (uint8_t)((chunk % 4u) * 32u);
    size_t len = 0u;
    while (len < 21u && lines[line][len] != '\0') {
        ++len;
    }

    uint8_t data[33] = {0x40u};
    for (uint8_t i = 0u; i < 32u; ++i) {
        const uint8_t col = (uint8_t)(first_col + i);
        const size_t ch = col / 6u;
        const uint8_t x = (uint8_t)(col % 6u);
        data[i + 1u] = (ch < len && x < 5u) ? ssd1306_glyph(lines[line][ch])[x] : 0u;
    }
    /* Text lines occupy every other page for spacing */
    return ssd1306_send_columns(bus, (uint8_t)(line * 2u), first_col, data);
}

void cada_ssd1306_format_status(char out_lines[4][22],
                                uint8_t fsm_state,
                                uint16_t fault_flags,
                                uint16_t vsys_mv,
                                int16_t isys_ma,
                                int8_t rssi_dbm) {
    if (out_lines == NULL) {
        return;
    }
    snprintf(out_lines[0], 22u, "CADA %-6s RSSI:%4d", state_short_name(fsm_state), (int)rssi_dbm);
    snprintf(out_lines[1], 22u, "VSYS:%u.%02uV",
             (unsigned)(vsys_mv / 1000u), (unsigned)((vsys_mv % 1000u) / 10u));
    snprintf(out_lines[2], 22u, "ISYS:%+5dmA %s",
             (int)isys_ma, (isys_ma < -15) ? "CHG" : "DRV");
    snprintf(out_lines[3], 22u, "FLT :0x%04X", (unsigned)fault_flags);
}
