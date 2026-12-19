#include "door_hal.h"

#define START_PULSE_US  1500
#define MIN_PULSE_US    900
#define MAX_PULSE_US    2100
#define STEP_US         10    /* Шаг изменения импульса (10 мкс ~ 1 градус) */
#define STEP_DELAY_MS   40    /* Скорость движения при удержании (250 мкс/сек) */

static void update_ui(const door_hal_t *hal, uint16_t pulse_us, int8_t dir, bool moving) {
    hal->oled_show_cal(pulse_us, dir, moving);
    hal->uart_show_cal(pulse_us, dir, moving);
}

int main(void) {
    const door_hal_t *hal = hal_olimexino_get();
    hal->init();

    uint16_t current_us = START_PULSE_US;
    int8_t   direction  = 1;     /* +1: увеличение, -1: уменьшение */
    bool     was_pressed = false;

    hal->set_servo_pulse_us(current_us);
    update_ui(hal, current_us, direction, false);

    while (1) {
        /* 1. Обработка команд через USB-SERIAL-M (minicom) */
        int16_t cmd = hal->uart_read_char();
        if (cmd >= 0) {
            bool changed = false;

            if (cmd == '+' || cmd == '=' || cmd == 'w' || cmd == 'W') {
                direction = 1;
                if (current_us + STEP_US <= MAX_PULSE_US) {
                    current_us += STEP_US;
                } else {
                    current_us = MAX_PULSE_US;
                }
                changed = true;
            } else if (cmd == '-' || cmd == '_' || cmd == 's' || cmd == 'S') {
                direction = -1;
                if (current_us >= MIN_PULSE_US + STEP_US) {
                    current_us -= STEP_US;
                } else {
                    current_us = MIN_PULSE_US;
                }
                changed = true;
            } else if (cmd == 'c' || cmd == 'C' || cmd == ' ') {
                current_us = START_PULSE_US;
                changed = true;
            } else if (cmd == 'o' || cmd == 'O') {
                current_us = MIN_PULSE_US;
                changed = true;
            } else if (cmd == 'l' || cmd == 'L') {
                current_us = MAX_PULSE_US;
                changed = true;
            }

            if (changed) {
                hal->set_servo_pulse_us(current_us);
                update_ui(hal, current_us, direction, false);
            }
        }

        /* 2. Обработка аппаратной кнопки BUT */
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
            update_ui(hal, current_us, direction, true);

            hal->delay_ms(STEP_DELAY_MS);
        } else {
            /* Кнопка отпущена: меняем направление для следующего нажатия */
            if (was_pressed) {
                hal->delay_ms(25); /* Антидребезг при отпускании */
                direction = -direction;
                was_pressed = false;
                update_ui(hal, current_us, direction, false);
            }
            hal->delay_ms(10);
        }
    }

    return 0;
}
