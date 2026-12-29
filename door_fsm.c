#include "door_fsm.h"
#include <stdlib.h>

/* Жёсткие аппаратные ограничители диапазона A0 / сервопривода MS-1.3-9 */
#define HARD_LIMIT_MIN_US       1200U
#define HARD_LIMIT_MAX_US       1800U

/* Параметры траектории из снятой телеметрии (шаг 5 мкс каждые 15 мс) */
#define STEP_PERIOD_MS          15U
#define STEP_NORMAL_US          5U
#define STEP_REVERSE_US         15U   /* Ускоренный откат при защемлении (EN 16005) */
#define STEP_CAL_US             5U

/* Пороги детекции препятствий (откалиброваны по CSV-трассе) */
#define JERK_IMPACT_NORMAL      1800U /* Порог удара на чистой дороге */
#define JERK_IMPACT_MESH_ZONE   8500U /* Порог в зоне "большого бархана" (штатный пик ~7388) */
#define GYRO_STALL_THRESH       18    /* Минимальная чистая угловая скорость (LSB) */
#define MAG_STALL_DELTA         12U   /* Минимальный сдвиг магнитного поля за шаг (LSB) */
#define STALL_CONFIRM_TICKS     4U    /* 4 * 15 мс = 60 мс подтверждения зажатия */
#define SHUNT_OVERCURRENT_MV    600U  /* Аварийный ток удержания шунта (мВ) */
#define I2C_MAX_RETRIES         3U

static inline uint16_t abs_diff_u16(uint16_t a, uint16_t b) {
    return (a > b) ? (a - b) : (b - a);
}

static inline uint16_t clamp_pwm(uint16_t val) {
    if (val < HARD_LIMIT_MIN_US) return HARD_LIMIT_MIN_US;
    if (val > HARD_LIMIT_MAX_US) return HARD_LIMIT_MAX_US;
    return val;
}

static void load_default_calibration(door_cal_profile_t *cal) {
    cal->magic            = 0xA55AU;
    cal->pwm_open_us      = 1290U;
    cal->pwm_closed_us    = 1650U;
    cal->mag_open         = 7400U;
    cal->mag_closed       = 1600U;
    cal->gyro_idle_offset = 60;
    cal->backlash_end_us  = 1360U;
    cal->mesh_zone_us     = 1545U;
    cal->mesh_zone_half_w = 30U;
    cal->t_travel_nom_ms  = 1080U;
}

static void transition_to(door_fsm_t *fsm, door_state_t next_state, uint32_t now_ms) {
    fsm->state          = next_state;
    fsm->state_enter_ms = now_ms;
    fsm->last_step_ms   = now_ms;
    fsm->stall_ticks    = 0U;
}

void door_fsm_init(door_fsm_t *fsm, const door_hal_t *hal, const door_cal_profile_t *saved_cal) {
    fsm->hal = hal;
    if (saved_cal != NULL && saved_cal->magic == 0xA55AU) {
        fsm->cal = *saved_cal;
    } else {
        load_default_calibration(&fsm->cal);
    }

    fsm->current_pwm_us = clamp_pwm(fsm->cal.pwm_open_us);
    fsm->i2c_err_count  = 0U;
    fsm->prev_mag_sum   = fsm->cal.mag_open;

    fsm->hal->set_servo_pulse_us(fsm->current_pwm_us);
    transition_to(fsm, STATE_IDLE, fsm->hal->get_tick_ms());
}

door_state_t door_fsm_get_state(const door_fsm_t *fsm) {
    return fsm->state;
}

void door_fsm_step(door_fsm_t *fsm, door_cmd_t cmd) {
    uint32_t now_ms = fsm->hal->get_tick_ms();
    door_sensors_t sens;

    /* 1. Опрос разнородных датчиков (IEC 61508) */
    if (!fsm->hal->read_sensors(&sens) || !sens.i2c_ok) {
        if (++fsm->i2c_err_count >= I2C_MAX_RETRIES) {
            transition_to(fsm, STATE_FAULT, now_ms);
        }
        return;
    }
    fsm->i2c_err_count = 0U;

    /* 2. Аппаратный контроль перегрузки по току шунта (A0) */
    if (sens.shunt_mv > SHUNT_OVERCURRENT_MV && fsm->state != STATE_FAULT) {
        transition_to(fsm, STATE_FAULT, now_ms);
        return;
    }

    /* Расчёт интегральной метрики поля |X| + |Y| + |Z| и углового рывка без float */
    uint16_t mag_sum  = (uint16_t)(abs(sens.mag_x) + abs(sens.mag_y) + abs(sens.mag_z));
    uint16_t jerk_sum = (uint16_t)(abs(sens.accel_x) + abs(sens.accel_y) + abs(sens.accel_z));

    /* Обработка кнопки на плате (запуск калибровки или сброс аварии) */
    if (fsm->hal->read_cal_button()) {
        if (fsm->state == STATE_FAULT) {
            cmd = CMD_RESET_FAULT;
        } else if (fsm->state == STATE_IDLE) {
            cmd = CMD_CALIBRATE;
        }
    }

    /* 3. Логика переходов конечного автомата */
    switch (fsm->state) {

        case STATE_IDLE:
            /* Состояние 0: Покой на нижней границе A0_MIN */
            if (cmd == CMD_CALIBRATE) {
                fsm->cal_peak_jerk_val = 0U;
                fsm->cal_peak_jerk_us  = fsm->cal.pwm_open_us;
                fsm->cal_gyro_acc      = 0;
                fsm->cal_gyro_samples  = 0U;
                fsm->current_pwm_us    = clamp_pwm(fsm->cal.pwm_open_us);
                fsm->hal->set_servo_pulse_us(fsm->current_pwm_us);
                transition_to(fsm, STATE_CALIBRATING, now_ms);
            } else if (cmd == CMD_CLOSE) {
                fsm->prev_mag_sum = mag_sum;
                transition_to(fsm, STATE_CLOSING, now_ms);
            }
            break;

        case STATE_CALIBRATING:
            /* Фаза Teach-In: измерение дороги (1200..1800) и запись координат барханов */
            if ((now_ms - fsm->last_step_ms) >= STEP_PERIOD_MS) {
                fsm->last_step_ms = now_ms;

                /* Первые 150 мс в покое снимаем дрейф нуля гироскопа */
                if ((now_ms - fsm->state_enter_ms) < 150U) {
                    fsm->cal_gyro_acc += sens.gyro_z;
                    fsm->cal_gyro_samples++;
                    if (fsm->cal_gyro_samples > 0U) {
                        fsm->cal.gyro_idle_offset = (int16_t)(fsm->cal_gyro_acc / fsm->cal_gyro_samples);
                    }
                    fsm->cal.mag_open = mag_sum;
                    break;
                }

                /* Запись главного пика ("большого бархана") в средней трети хода */
                if (fsm->current_pwm_us > (fsm->cal.pwm_open_us + 80U) &&
                    fsm->current_pwm_us < (fsm->cal.pwm_closed_us - 40U)) {
                    if (jerk_sum > fsm->cal_peak_jerk_val) {
                        fsm->cal_peak_jerk_val = jerk_sum;
                        fsm->cal_peak_jerk_us  = fsm->current_pwm_us;
                    }
                }

                /* Продвижение до верхней границы дороги */
                if (fsm->current_pwm_us < fsm->cal.pwm_closed_us) {
                    fsm->current_pwm_us = clamp_pwm(fsm->current_pwm_us + STEP_CAL_US);
                    fsm->hal->set_servo_pulse_us(fsm->current_pwm_us);
                } else {
                    /* Фиксация конца маршрута и сохранение карты барханов */
                    fsm->cal.mag_closed      = mag_sum;
                    fsm->cal.mesh_zone_us    = fsm->cal_peak_jerk_us;
                    fsm->cal.t_travel_nom_ms = (uint16_t)(now_ms - fsm->state_enter_ms);
                    transition_to(fsm, STATE_OPENING, now_ms);
                }
            }
            break;

        case STATE_CLOSING:
            /* Состояние 2: Рабочий ход с двухканальным контролем EN 16005 */
            if (cmd == CMD_OPEN) {
                transition_to(fsm, STATE_OPENING, now_ms);
                break;
            }

            /* Контроль таймаута по IEC 61508 (1.3 * T_nominal) */
            if ((now_ms - fsm->state_enter_ms) > ((uint32_t)fsm->cal.t_travel_nom_ms * 13U) / 10U) {
                transition_to(fsm, STATE_FAULT, now_ms);
                break;
            }

            if ((now_ms - fsm->last_step_ms) >= STEP_PERIOD_MS) {
                fsm->last_step_ms = now_ms;

                /* Проверка: находимся ли мы сейчас на гребне штатного "бархана" */
                bool in_mesh_zone = (abs_diff_u16(fsm->current_pwm_us, fsm->cal.mesh_zone_us) <= fsm->cal.mesh_zone_half_w);
                uint16_t active_jerk_limit = in_mesh_zone ? JERK_IMPACT_MESH_ZONE : JERK_IMPACT_NORMAL;

                /* Канал 1 (Удар / Impact): резкий скачок ускорения */
                if (jerk_sum > active_jerk_limit) {
                    transition_to(fsm, STATE_OBSTACLE_REVERSE, now_ms);
                    break;
                }

                /* Канал 2 (Зажатие / Pinch): после выборки люфта (pwm > backlash_end_us) */
                if (fsm->current_pwm_us > fsm->cal.backlash_end_us &&
                    fsm->current_pwm_us < (fsm->cal.pwm_closed_us - 15U)) {

                    int16_t net_gyro = sens.gyro_z - fsm->cal.gyro_idle_offset;
                    uint16_t d_mag   = abs_diff_u16(mag_sum, fsm->prev_mag_sum);

                    /* Если обе створки замерли (и по гироскопу, и по магниту) — препятствие */
                    if (abs(net_gyro) < GYRO_STALL_THRESH && d_mag < MAG_STALL_DELTA) {
                        if (++fsm->stall_ticks >= STALL_CONFIRM_TICKS) {
                            transition_to(fsm, STATE_OBSTACLE_REVERSE, now_ms);
                            break;
                        }
                    } else {
                        fsm->stall_ticks = 0U;
                    }
                }

                fsm->prev_mag_sum = mag_sum;

                /* Штатный шаг ШИМ к верхней границе A0_MAX */
                if (fsm->current_pwm_us < fsm->cal.pwm_closed_us) {
                    fsm->current_pwm_us = clamp_pwm(fsm->current_pwm_us + STEP_NORMAL_US);
                    fsm->hal->set_servo_pulse_us(fsm->current_pwm_us);
                } else {
                    transition_to(fsm, STATE_CLOSED_HOLD, now_ms);
                }
            }
            break;

        case STATE_CLOSED_HOLD:
            /* Состояние 3: Удержание в конечной точке (1650 мкс) */
            if (cmd == CMD_OPEN) {
                transition_to(fsm, STATE_OPENING, now_ms);
            }
            break;

        case STATE_OPENING:
            /* Возврат по дороге к нижней границе A0_MIN (1290 мкс) */
            if ((now_ms - fsm->last_step_ms) >= STEP_PERIOD_MS) {
                fsm->last_step_ms = now_ms;
                if (fsm->current_pwm_us > fsm->cal.pwm_open_us) {
                    uint16_t next = (fsm->current_pwm_us > STEP_NORMAL_US)
                                    ? (fsm->current_pwm_us - STEP_NORMAL_US)
                                    : fsm->cal.pwm_open_us;
                    if (next < fsm->cal.pwm_open_us) {
                        next = fsm->cal.pwm_open_us;
                    }
                    fsm->current_pwm_us = clamp_pwm(next);
                    fsm->hal->set_servo_pulse_us(fsm->current_pwm_us);
                } else {
                    transition_to(fsm, STATE_IDLE, now_ms);
                }
            }
            break;

        case STATE_OBSTACLE_REVERSE:
            /* Немедленный откат при обнаружении аномального препятствия (EN 16005) */
            if ((now_ms - fsm->last_step_ms) >= STEP_PERIOD_MS) {
                fsm->last_step_ms = now_ms;
                if (fsm->current_pwm_us > fsm->cal.pwm_open_us) {
                    uint16_t next = (fsm->current_pwm_us > STEP_REVERSE_US)
                                    ? (fsm->current_pwm_us - STEP_REVERSE_US)
                                    : fsm->cal.pwm_open_us;
                    if (next < fsm->cal.pwm_open_us) {
                        next = fsm->cal.pwm_open_us;
                    }
                    fsm->current_pwm_us = clamp_pwm(next);
                    fsm->hal->set_servo_pulse_us(fsm->current_pwm_us);
                } else {
                    transition_to(fsm, STATE_IDLE, now_ms);
                }
            }
            break;

        case STATE_FAULT:
            /* Безопасное состояние отказа по IEC 61508 (привод зафиксирован) */
            if (cmd == CMD_RESET_FAULT) {
                fsm->i2c_err_count = 0U;
                transition_to(fsm, STATE_OPENING, now_ms);
            }
            break;

        default:
            transition_to(fsm, STATE_FAULT, now_ms);
            break;
    }
}
