#ifndef CSV_LOGGER_H
#define CSV_LOGGER_H

#include <stdint.h>
#include <stdbool.h>
#include "door_hal.h"

/* Коды состояний трассировки для колонки state в CSV */
#define CSV_STATE_IDLE     0
#define CSV_STATE_PREPARE  1
#define CSV_STATE_CLOSING  2
#define CSV_STATE_DONE     3
#define CSV_STATE_ABORTED  4

/**
 * @brief Начало CSV-сессии: отправляет маркер старта и заголовок столбцов.
 */
void csv_logger_begin(const door_hal_t *hal);

/**
 * @brief Вывод одной строки телеметрии в формате CSV:
 *        t_ms,pwm_us,mag_sum,gyro_z,jerk_sum,shunt_mv,state
 */
void csv_logger_sample(const door_hal_t *hal,
                       uint32_t t_ms,
                       uint16_t pwm_us,
                       const mag_data_t *mag,
                       const mpu6050_data_t *mpu,
                       uint16_t shunt_mv,
                       uint8_t state);

/**
 * @brief Завершение CSV-сессии: отправляет маркер конца трассы.
 */
void csv_logger_end(const door_hal_t *hal);

#endif /* CSV_LOGGER_H */
