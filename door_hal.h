#ifndef DOOR_HAL_H
#define DOOR_HAL_H

#include <stdint.h>
#include <stdbool.h>
#include "mod_mag.h"

typedef struct {
    uint16_t min_us;
    uint16_t max_us;
    uint16_t step_delay_ms;
} servo_cal_data_t;

typedef struct {
    void     (*init)(void);
    void     (*set_servo_pulse_us)(uint16_t pulse_us);
    bool     (*read_cal_button)(void);
    void     (*oled_show_cal)(uint16_t pulse_us, int8_t dir, bool moving);
    void     (*uart_show_status)(uint16_t pulse_us, uint16_t min_us, uint16_t max_us,
                                 uint16_t delay_ms, bool moving,
                                 bool mag_present, const mag_data_t *mag);
    void     (*uart_print_msg)(const char *msg);
    int16_t  (*uart_read_char)(void);
    bool     (*mag_is_present)(void);
    bool     (*mag_reinit)(void);
    bool     (*mag_get_data)(mag_data_t *out_data);
    bool     (*eeprom_load_cal)(servo_cal_data_t *out_data);
    void     (*eeprom_save_cal)(const servo_cal_data_t *in_data);
    void     (*delay_ms)(uint16_t ms);
} door_hal_t;

/* Получить указатель на реализацию HAL для OLIMEXINO-32U4 */
const door_hal_t* hal_olimexino_get(void);

#endif /* DOOR_HAL_H */
