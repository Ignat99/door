#include "csv_logger.h"

static void print_i16_plain(const door_hal_t *hal, int16_t val) {
    uint32_t abs_v;
    if (val < 0) {
        hal->uart_print_msg("-");
        abs_v = (uint32_t)(-(int32_t)val);
    } else {
        abs_v = (uint32_t)val;
    }
    hal->uart_print_u32(abs_v);
}

void csv_logger_begin(const door_hal_t *hal) {
    hal->uart_print_msg("\r\n===CSV_START===\r\n");
    hal->uart_print_msg("t_ms,pwm_us,mag_sum,gyro_z,jerk_sum,shunt_mv,state\r\n");
}

void csv_logger_sample(const door_hal_t *hal,
                       uint32_t t_ms,
                       uint16_t pwm_us,
                       const mag_data_t *mag,
                       const mpu6050_data_t *mpu,
                       uint16_t shunt_mv,
                       uint8_t state) {
    uint32_t mag_val  = (mag != 0 && mag->valid) ? mag->mag_sum : 0;
    int16_t  gyro_val = (mpu != 0 && mpu->valid) ? mpu->gz : 0;
    uint32_t jerk_val = (mpu != 0 && mpu->valid) ? mpu->jerk_sum : 0;

    hal->uart_print_u32(t_ms);
    hal->uart_print_msg(",");
    hal->uart_print_u32((uint32_t)pwm_us);
    hal->uart_print_msg(",");
    hal->uart_print_u32(mag_val);
    hal->uart_print_msg(",");
    print_i16_plain(hal, gyro_val);
    hal->uart_print_msg(",");
    hal->uart_print_u32(jerk_val);
    hal->uart_print_msg(",");
    hal->uart_print_u32((uint32_t)shunt_mv);
    hal->uart_print_msg(",");
    hal->uart_print_u32((uint32_t)state);
    hal->uart_print_msg("\r\n");
}

void csv_logger_end(const door_hal_t *hal) {
    hal->uart_print_msg("===CSV_END===\r\n");
}
