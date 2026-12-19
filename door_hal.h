#ifndef DOOR_HAL_H
#define DOOR_HAL_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    void     (*init)(void);
    void     (*set_servo_pulse_us)(uint16_t pulse_us);
    bool     (*read_cal_button)(void);
    void     (*oled_show_cal)(uint16_t pulse_us, int8_t dir, bool moving);
    void     (*uart_show_cal)(uint16_t pulse_us, int8_t dir, bool moving);
    int16_t  (*uart_read_char)(void);
    void     (*delay_ms)(uint16_t ms);
} door_hal_t;

/* Получить указатель на реализацию HAL для OLIMEXINO-32U4 */
const door_hal_t* hal_olimexino_get(void);

#endif /* DOOR_HAL_H */
