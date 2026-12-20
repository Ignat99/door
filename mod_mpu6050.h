#ifndef MOD_MPU6050_H
#define MOD_MPU6050_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    int16_t  ax;        /* Ускорение по X (±4g, 8192 LSB/g) */
    int16_t  ay;        /* Ускорение по Y */
    int16_t  az;        /* Ускорение по Z */
    int16_t  gx;        /* Угловая скорость по X (±500 °/с, 65.5 LSB/(°/с)) */
    int16_t  gy;        /* Угловая скорость по Y */
    int16_t  gz;        /* Угловая скорость по Z (основная ось вращения створки) */
    uint32_t jerk_sum;  /* Производная ускорения |dAx|+|dAy|+|dAz| для детекции удара (Impact) */
    bool     valid;
} mpu6050_data_t;

/**
 * @brief Инициализация MPU6050 (0x68): выход из сна, настройка DLPF 42 Гц,
 *        диапазон акселерометра ±4g, гироскопа ±500 °/с.
 * @return true, если датчик ответил по I2C и прошёл проверку WHO_AM_I.
 */
bool mpu6050_init(void);

/**
 * @brief Пакетное чтение 14 байт (Accel + Temp + Gyro) и расчёт рывка (Jerk).
 */
bool mpu6050_read(mpu6050_data_t *out_data);

#endif /* MOD_MPU6050_H */
