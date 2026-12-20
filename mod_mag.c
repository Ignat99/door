#include "mod_mag.h"
#include "i2c_master.h"

#define MAG3110_ADDR        0x0E
#define MAG_REG_DR_STATUS   0x00
#define MAG_REG_OUT_X_MSB   0x01
#define MAG_REG_WHO_AM_I    0x07
#define MAG_REG_CTRL_REG1   0x10
#define MAG_REG_CTRL_REG2   0x11

#define MAG3110_WHO_AM_I_ID 0xC4

bool mag_init(void) {
    uint8_t who_am_i = 0;
    if (!i2c_read_reg(MAG3110_ADDR, MAG_REG_WHO_AM_I, &who_am_i)) {
        return false;
    }
    if (who_am_i != MAG3110_WHO_AM_I_ID) {
        return false;
    }

    /* CTRL_REG2: AUTO_MRST_EN = 1 (0x80) - автоматический сброс магнитного смещения */
    if (!i2c_write_reg(MAG3110_ADDR, MAG_REG_CTRL_REG2, 0x80)) {
        return false;
    }

    /* CTRL_REG1: 80 Гц выходных данных, без передискретизации, Active mode (AC = 1) */
    if (!i2c_write_reg(MAG3110_ADDR, MAG_REG_CTRL_REG1, 0x01)) {
        return false;
    }

    return true;
}

bool mag_read(mag_data_t *out_data) {
    out_data->valid = false;

    uint8_t raw[6];
    if (!i2c_read_burst(MAG3110_ADDR, MAG_REG_OUT_X_MSB, raw, 6)) {
        return false;
    }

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
