#include "door_hal.h"

#define START_PULSE_US  1500
#define MIN_PULSE_US    900
#define MAX_PULSE_US    2100
#define STEP_US         10    /* Шаг изменения импульса (10 мкс ~ 1 градус) */
#define STEP_DELAY_MS   40    /* Скорость движения при удержании (250 мкс/сек) */

int main(void) {
    const door_hal_t *hal = hal_olimexino_get();
    hal->init();

    uint16_t current_us = START_PULSE_US;
    int8_t   direction  = 1;     /* +1: увеличение, -1: уменьшение */
    bool     was_pressed = false;

    hal->set_servo_pulse_us(current_us);
    hal->oled_show_cal(current_us, direction, false);

    while (1) {
        bool is_pressed = hal->read_cal_button();

        if (is_pressed) {
            /* Подавление дребезга при первом касании */
            if (!was_pressed) {
                hal->delay_ms(25);
                if (!hal->read_cal_button()) continue;
                was_pressed = true;
            }

            /* Сдвигаем позицию в текущем направлении */
            int32_t next_us = (int32_t)current_us + (direction * STEP_US);
            if (next_us > MAX_PULSE_US) next_us = MAX_PULSE_US;
            if (next_us < MIN_PULSE_US) next_us = MIN_PULSE_US;

            current_us = (uint16_t)next_us;
            hal->set_servo_pulse_us(current_us);
            hal->oled_show_cal(current_us, direction, true);

            hal->delay_ms(STEP_DELAY_MS);
        } else {
            /* Кнопка отпущена: меняем направление для следующего нажатия */
            if (was_pressed) {
                hal->delay_ms(25); /* Антидребезг при отпускании */
                direction = -direction;
                was_pressed = false;
                hal->oled_show_cal(current_us, direction, false);
            }
            hal->delay_ms(10);
        }
    }

    return 0;
}
