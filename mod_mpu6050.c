#include "mod_mpu6050.h"
#include "i2c_master.h"

#define MPU6050_ADDR          0x68

/* Карта регистров MPU6050 */
#define MPU_REG_SMPLRT_DIV    0x19
#define MPU_REG_CONFIG        0x1A
#define MPU_REG_GYRO_CONFIG   0x1B
#define MPU_REG_ACCEL_CONFIG  0x1C
#define MPU_REG_ACCEL_XOUT_H  0x3B
#define MPU_REG_PWR_MGMT_1    0x6B
#define MPU_REG_WHO_AM_I      0x75

static int16_t prev_ax = 0;
static int16_t prev_ay = 0;
static int16_t prev_az = 0;
static bool    first_sample = true;

static uint32_t abs_diff_i16(int16_t a, int16_t b) {
    int32_t d = (int32_t)a - (int32_t)b;
    return (d < 0) ? (uint32_t)(-d) : (uint32_t)d;
}

bool mpu6050_init(void) {
    uint8_t who_am_i = 0;
    if (!i2c_read_reg(MPU6050_ADDR, MPU_REG_WHO_AM_I, &who_am_i)) {
        return false;
    }
    /* Стандартный ID для MPU6050 = 0x68 (в некоторых ревизиях встречается 0x72) */
    if (who_am_i != 0x68 && who_am_i != 0x72) {
        return false;
    }

    /* 1. PWR_MGMT_1 (0x6B): сброс бита SLEEP (0), выбор PLL с осью X гироскопа (0x01) */
    if (!i2c_write_reg(MPU6050_ADDR, MPU_REG_PWR_MGMT_1, 0x01)) {
        return false;
    }

    /* 2. CONFIG (0x1A): цифровой фильтр нижних частот DLPF_CFG = 3 (~42 Гц).
          Отсекает высокочастотный дребезг пластиковых шестерён сервопривода,
          но пропускает резкий импульс удара о препятствие */
    if (!i2c_write_reg(MPU6050_ADDR, MPU_REG_CONFIG, 0x03)) {
        return false;
    }

    /* 3. SMPLRT_DIV (0x19): частота выборки 1000 Гц / (1 + 9) = 100 Гц */
    if (!i2c_write_reg(MPU6050_ADDR, MPU_REG_SMPLRT_DIV, 0x09)) {
        return false;
    }

    /* 4. GYRO_CONFIG (0x1B): FS_SEL = 1 -> диапазон ±500 °/с (чувствительность 65.5 LSB/(°/с)) */
    if (!i2c_write_reg(MPU6050_ADDR, MPU_REG_GYRO_CONFIG, 0x08)) {
        return false;
    }

    /* 5. ACCEL_CONFIG (0x1C): AFS_SEL = 1 -> диапазон ±4g (чувствительность 8192 LSB/g) */
    if (!i2c_write_reg(MPU6050_ADDR, MPU_REG_ACCEL_CONFIG, 0x08)) {
        return false;
    }

    first_sample = true;
    return true;
}

bool mpu6050_read(mpu6050_data_t *out_data) {
    out_data->valid = false;

    /* Читаем 14 байт подряд: Accel(6) + Temp(2) + Gyro(6) */
    uint8_t raw[14];
    if (!i2c_read_burst(MPU6050_ADDR, MPU_REG_ACCEL_XOUT_H, raw, 14)) {
        return false;
    }

    out_data->ax = (int16_t)(((uint16_t)raw[0]  << 8) | raw[1]);
    out_data->ay = (int16_t)(((uint16_t)raw[2]  << 8) | raw[3]);
    out_data->az = (int16_t)(((uint16_t)raw[4]  << 8) | raw[5]);
    /* raw[6..7] — встроенный датчик температуры, пропускаем */
    out_data->gx = (int16_t)(((uint16_t)raw[8]  << 8) | raw[9]);
    out_data->gy = (int16_t)(((uint16_t)raw[10] << 8) | raw[11]);
    out_data->gz = (int16_t)(((uint16_t)raw[12] << 8) | raw[13]);

    if (first_sample) {
        out_data->jerk_sum = 0;
        first_sample = false;
    } else {
        out_data->jerk_sum = abs_diff_i16(out_data->ax, prev_ax) +
                             abs_diff_i16(out_data->ay, prev_ay) +
                             abs_diff_i16(out_data->az, prev_az);
    }

    prev_ax = out_data->ax;
    prev_ay = out_data->ay;
    prev_az = out_data->az;

    out_data->valid = true;
    return true;
}
