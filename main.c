#include "door_hal.h"

#define CENTER_PULSE_US     1500
#define ABS_MIN_PULSE_US    900
#define ABS_MAX_PULSE_US    2100

/* Значения по умолчанию */
#define DEFAULT_MIN_US      1270
#define DEFAULT_MAX_US      1790
#define DEFAULT_DELAY_MS    15

#define STEP_US             5
#define MIN_DELAY_MS        0
#define MAX_DELAY_MS        50
#define DELAY_STEP_MS       5

static void print_help(const door_hal_t *hal) {
    hal->uart_print_msg("\r\n=======================================================================\r\n");
    hal->uart_print_msg("  OLIMEXINO-32U4 SERVO & MOD-MAG TEST BENCH\r\n");
    hal->uart_print_msg("  [+] / [-] : Move +5 / -5 us      | [c] : Smooth to CENTER (1500)\r\n");
    hal->uart_print_msg("  [o]       : Smooth to saved MIN  | [l] : Smooth to saved MAX\r\n");
    hal->uart_print_msg("  [m]       : Save current as MIN  | [M] (Shift+m) : Save as MAX\r\n");
    hal->uart_print_msg("  [[] / []] : Smoothness (-5/+5ms) | [r] : Re-scan MOD-MAG | [h] Help\r\n");
    hal->uart_print_msg("=======================================================================\r\n");
}

static void update_ui(const door_hal_t *hal, uint16_t cur, int8_t dir, const servo_cal_data_t *cal, bool moving) {
    mag_data_t mag = {0};
    bool mag_present = hal->mag_is_present();
    if (mag_present) {
        hal->mag_get_data(&mag);
    }

    hal->oled_show_cal(cur, dir, moving);
    hal->uart_show_status(cur, cal->min_us, cal->max_us, cal->step_delay_ms, moving, mag_present, &mag);
}

static void smooth_move_to(const door_hal_t *hal, uint16_t *cur_us, uint16_t target_us, int8_t *dir, const servo_cal_data_t *cal) {
    if (*cur_us == target_us) return;

    *dir = (target_us > *cur_us) ? 1 : -1;

    while (*cur_us != target_us) {
        if (*dir > 0) {
            if (*cur_us + STEP_US >= target_us) *cur_us = target_us;
            else *cur_us += STEP_US;
        } else {
            if (*cur_us <= target_us + STEP_US) *cur_us = target_us;
            else *cur_us -= STEP_US;
        }

        hal->set_servo_pulse_us(*cur_us);
        update_ui(hal, *cur_us, *dir, cal, true);

        if (cal->step_delay_ms > 0) {
            hal->delay_ms(cal->step_delay_ms);
        }
    }
    update_ui(hal, *cur_us, *dir, cal, false);
}

int main(void) {
    const door_hal_t *hal = hal_olimexino_get();
    hal->init();

    servo_cal_data_t cal;
    if (!hal->eeprom_load_cal(&cal)) {
        cal.min_us        = DEFAULT_MIN_US;
        cal.max_us        = DEFAULT_MAX_US;
        cal.step_delay_ms = DEFAULT_DELAY_MS;
        hal->eeprom_save_cal(&cal);
        hal->uart_print_msg("\r\n[INFO] EEPROM empty. Loaded defaults (1270..1790 us).\r\n");
    } else {
        hal->uart_print_msg("\r\n[INFO] Loaded calibration from EEPROM.\r\n");
    }

    /* Однократная проверка наличия MOD-MAG при старте */
    if (hal->mag_is_present()) {
        hal->uart_print_msg("[OK]   MOD-MAG (MAG3110, 0x0E) detected and initialized.\r\n");
    } else {
        hal->uart_print_msg("[WARN] MOD-MAG (0x0E) not detected. Sensor readout disabled.\r\n");
    }

    print_help(hal);

    uint16_t current_us   = CENTER_PULSE_US;
    int8_t   direction    = 1;
    bool     was_pressed  = false;
    uint16_t idle_poll_ms = 0;

    hal->set_servo_pulse_us(current_us);
    update_ui(hal, current_us, direction, &cal, false);

    while (1) {
        int16_t cmd = hal->uart_read_char();
        if (cmd >= 0) {
            if (cmd == '+' || cmd == '=' || cmd == 'w' || cmd == 'W') {
                direction = 1;
                if (current_us + STEP_US <= ABS_MAX_PULSE_US) current_us += STEP_US;
                else current_us = ABS_MAX_PULSE_US;
                hal->set_servo_pulse_us(current_us);
                update_ui(hal, current_us, direction, &cal, false);

            } else if (cmd == '-' || cmd == '_' || cmd == 's' || cmd == 'S') {
                direction = -1;
                if (current_us >= ABS_MIN_PULSE_US + STEP_US) current_us -= STEP_US;
                else current_us = ABS_MIN_PULSE_US;
                hal->set_servo_pulse_us(current_us);
                update_ui(hal, current_us, direction, &cal, false);

            } else if (cmd == 'c' || cmd == 'C' || cmd == ' ') {
                smooth_move_to(hal, &current_us, CENTER_PULSE_US, &direction, &cal);

            } else if (cmd == 'o' || cmd == 'O') {
                smooth_move_to(hal, &current_us, cal.min_us, &direction, &cal);

            } else if (cmd == 'l' || cmd == 'L') {
                smooth_move_to(hal, &current_us, cal.max_us, &direction, &cal);

            } else if (cmd == '[') {
                if (cal.step_delay_ms >= DELAY_STEP_MS) cal.step_delay_ms -= DELAY_STEP_MS;
                else cal.step_delay_ms = MIN_DELAY_MS;
                hal->eeprom_save_cal(&cal);
                update_ui(hal, current_us, direction, &cal, false);

            } else if (cmd == ']') {
                if (cal.step_delay_ms + DELAY_STEP_MS <= MAX_DELAY_MS) cal.step_delay_ms += DELAY_STEP_MS;
                else cal.step_delay_ms = MAX_DELAY_MS;
                hal->eeprom_save_cal(&cal);
                update_ui(hal, current_us, direction, &cal, false);

            } else if (cmd == 'm') {
                if (current_us >= CENTER_PULSE_US || current_us >= cal.max_us) {
                    hal->uart_print_msg("\r\n[ERROR] Cannot save as MIN: current value is >= CENTER (1500) or >= MAX!\r\n");
                    hal->uart_print_msg("        Hint: Press capital [M] (Shift+m) to save as MAX instead.\r\n");
                } else {
                    cal.min_us = current_us;
                    hal->eeprom_save_cal(&cal);
                    hal->uart_print_msg("\r\n[OK] New MIN position saved to EEPROM!\r\n");
                }
                update_ui(hal, current_us, direction, &cal, false);

            } else if (cmd == 'M') {
                if (current_us <= CENTER_PULSE_US || current_us <= cal.min_us) {
                    hal->uart_print_msg("\r\n[ERROR] Cannot save as MAX: current value is <= CENTER (1500) or <= MIN!\r\n");
                    hal->uart_print_msg("        Hint: Press lowercase [m] to save as MIN instead.\r\n");
                } else {
                    cal.max_us = current_us;
                    hal->eeprom_save_cal(&cal);
                    hal->uart_print_msg("\r\n[OK] New MAX position saved to EEPROM!\r\n");
                }
                update_ui(hal, current_us, direction, &cal, false);

            } else if (cmd == 'r' || cmd == 'R') {
                if (hal->mag_reinit()) {
                    hal->uart_print_msg("\r\n[OK]   MOD-MAG re-initialized successfully.\r\n");
                } else {
                    hal->uart_print_msg("\r\n[WARN] MOD-MAG still not responding on 0x0E.\r\n");
                }
                update_ui(hal, current_us, direction, &cal, false);

            } else if (cmd == 'h' || cmd == 'H' || cmd == '?') {
                print_help(hal);
                update_ui(hal, current_us, direction, &cal, false);
            }
        }

        /* Аппаратная кнопка BUT на плате */
        bool is_pressed = hal->read_cal_button();
        if (is_pressed) {
            if (!was_pressed) {
                hal->delay_ms(25);
                if (!hal->read_cal_button()) continue;
                was_pressed = true;
            }

            int32_t next_us = (int32_t)current_us + (direction * STEP_US);
            if (next_us > ABS_MAX_PULSE_US) next_us = ABS_MAX_PULSE_US;
            if (next_us < ABS_MIN_PULSE_US) next_us = ABS_MIN_PULSE_US;

            current_us = (uint16_t)next_us;
            hal->set_servo_pulse_us(current_us);
            update_ui(hal, current_us, direction, &cal, true);

            hal->delay_ms(cal.step_delay_ms > 0 ? cal.step_delay_ms : 15);
        } else {
            if (was_pressed) {
                hal->delay_ms(25);
                direction = -direction;
                was_pressed = false;
                update_ui(hal, current_us, direction, &cal, false);
            }
            hal->delay_ms(10);

            /* Периодический опрос магнитометра в простое (раз в 100 мс) */
            if (hal->mag_is_present()) {
                idle_poll_ms += 10;
                if (idle_poll_ms >= 100) {
                    idle_poll_ms = 0;
                    update_ui(hal, current_us, direction, &cal, false);
                }
            }
        }
    }

    return 0;
}
