#ifndef DOOR_HAL_H
#define DOOR_HAL_H

#include <stdint.h>
#include <stdbool.h>
#include "mod_mag.h"
#include "mod_mpu6050.h"

typedef struct {
    uint16_t min_us;
    uint16_t max_us;
    uint16_t step_delay_ms;
} servo_cal_data_t;

typedef struct {
    void     (*init)(void);
    void     (*set_servo_pulse_us)(uint16_t pulse_us);
    bool     (*read_cal_button)(void);
    uint16_t (*read_servo_shunt_mv)(void);

    bool     (*oled_is_present)(void);
    void     (*oled_show_cal)(uint16_t pulse_us, int8_t dir, bool moving);

    bool     (*mag_is_present)(void);
    bool     (*mag_reinit)(void);
    bool     (*mag_get_data)(mag_data_t *out_data);

    bool     (*mpu_is_present)(void);
    bool     (*mpu_reinit)(void);
    bool     (*mpu_get_data)(mpu6050_data_t *out_data);

    void     (*uart_show_status)(uint16_t pulse_us, uint16_t min_us, uint16_t max_us,
                                 uint16_t delay_ms, bool moving, uint16_t shunt_mv,
                                 bool mag_present, const mag_data_t *mag,
                                 bool mpu_present, const mpu6050_data_t *mpu);
    void     (*uart_print_msg)(const char *msg);
    void     (*uart_print_u32)(uint32_t val);
    int16_t  (*uart_read_char)(void);

    bool     (*eeprom_load_cal)(servo_cal_data_t *out_data);
    void     (*eeprom_save_cal)(const servo_cal_data_t *in_data);
    void     (*delay_ms)(uint16_t ms);
} door_hal_t;

const door_hal_t* hal_olimexino_get(void);

#endif /* DOOR_HAL_H */
