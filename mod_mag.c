#include "mod_mag.h"
#include <avr/io.h>
#include <util/twi.h>

#define MAG3110_ADDR        0x0E
#define MAG_REG_DR_STATUS   0x00
#define MAG_REG_OUT_X_MSB   0x01
#define MAG_REG_WHO_AM_I    0x07
#define MAG_REG_CTRL_REG1   0x10
#define MAG_REG_CTRL_REG2   0x11

#define MAG3110_WHO_AM_I_ID 0xC4
#define I2C_TIMEOUT         5000

static bool i2c_start_addr(uint8_t addr_rw) {
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    uint16_t t = I2C_TIMEOUT;
    while (!(TWCR & (1 << TWINT))) {
        if (--t == 0) return false;
    }
    uint8_t st = TW_STATUS;
    if (st != TW_START && st != TW_REP_START) return false;

    TWDR = addr_rw;
    TWCR = (1 << TWINT) | (1 << TWEN);
    t = I2C_TIMEOUT;
    while (!(TWCR & (1 << TWINT))) {
        if (--t == 0) return false;
    }
    st = TW_STATUS;
    return (st == TW_MT_SLA_ACK || st == TW_MR_SLA_ACK);
}

static bool i2c_write_byte(uint8_t data) {
    TWDR = data;
    TWCR = (1 << TWINT) | (1 << TWEN);
    uint16_t t = I2C_TIMEOUT;
    while (!(TWCR & (1 << TWINT))) {
        if (--t == 0) return false;
    }
    return (TW_STATUS == TW_MT_DATA_ACK);
}

static bool i2c_read_byte(uint8_t *out_byte, bool send_ack) {
    TWCR = (1 << TWINT) | (1 << TWEN) | (send_ack ? (1 << TWEA) : 0);
    uint16_t t = I2C_TIMEOUT;
    while (!(TWCR & (1 << TWINT))) {
        if (--t == 0) return false;
    }
    *out_byte = TWDR;
    return true;
}

static void i2c_stop(void) {
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
}

static bool mag_write_reg(uint8_t reg, uint8_t val) {
    if (!i2c_start_addr((MAG3110_ADDR << 1) | 0)) {
        i2c_stop();
        return false;
    }
    if (!i2c_write_byte(reg) || !i2c_write_byte(val)) {
        i2c_stop();
        return false;
    }
    i2c_stop();
    return true;
}

static bool mag_read_reg(uint8_t reg, uint8_t *val) {
    if (!i2c_start_addr((MAG3110_ADDR << 1) | 0)) {
        i2c_stop();
        return false;
    }
    if (!i2c_write_byte(reg)) {
        i2c_stop();
        return false;
    }
    if (!i2c_start_addr((MAG3110_ADDR << 1) | 1)) {
        i2c_stop();
        return false;
    }
    bool ok = i2c_read_byte(val, false);
    i2c_stop();
    return ok;
}

bool mag_init(void) {
    uint8_t who_am_i = 0;
    if (!mag_read_reg(MAG_REG_WHO_AM_I, &who_am_i)) {
        return false;
    }
    if (who_am_i != MAG3110_WHO_AM_I_ID) {
        return false;
    }

    /* CTRL_REG2: AUTO_MRST_EN = 1 (0x80) - автоматический сброс магнитного смещения */
    if (!mag_write_reg(MAG_REG_CTRL_REG2, 0x80)) {
        return false;
    }

    /* CTRL_REG1: 80 Гц выходных данных, без передискретизации, Active mode (AC = 1) */
    if (!mag_write_reg(MAG_REG_CTRL_REG1, 0x01)) {
        return false;
    }

    return true;
}

bool mag_read(mag_data_t *out_data) {
    out_data->valid = false;

    if (!i2c_start_addr((MAG3110_ADDR << 1) | 0)) {
        i2c_stop();
        return false;
    }
    if (!i2c_write_byte(MAG_REG_OUT_X_MSB)) {
        i2c_stop();
        return false;
    }
    if (!i2c_start_addr((MAG3110_ADDR << 1) | 1)) {
        i2c_stop();
        return false;
    }

    uint8_t raw[6];
    for (uint8_t i = 0; i < 6; i++) {
        if (!i2c_read_byte(&raw[i], (i < 5))) {
            i2c_stop();
            return false;
        }
    }
    i2c_stop();

    out_data->x = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
    out_data->y = (int16_t)(((uint16_t)raw[2] << 8) | raw[3]);
    out_data->z = (int16_t)(((uint16_t)raw[4] << 8) | raw[5]);

    uint32_t ax = (out_data->x < 0) ? (uint32_t)(-(int32_t)out_data->x) : (uint32_t)out_data->x;
    uint32_t ay = (out_data->y < 0) ? (uint32_t)(-(int32_t)out_data->y) : (uint32_t)out_data->y;
    uint32_t az = (out_data->z < 0) ? (uint32_t)(-(int32_t)out_data->z) : (uint32_t)out_data->z;

    out_data->mag_sum = ax + ay + az;
    out_data->valid   = true;
    return true;
}
