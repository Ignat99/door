#ifndef DOOR_FSM_H
#define DOOR_FSM_H

#include <stdint.h>
#include <stdbool.h>
#include "door_hal.h"

/* Состояния конечного автомата (соответствуют полю state в CSV и TPDO1) */
typedef enum {
    STATE_IDLE             = 0,  /* Покой в открытом положении (A0_MIN) */
    STATE_CALIBRATING      = 1,  /* Эталонный прогон Teach-In (поиск границ и барханов) */
    STATE_CLOSING          = 2,  /* Рабочее закрывание с маскированием штатных пиков */
    STATE_CLOSED_HOLD      = 3,  /* Удержание в закрытом положении (A0_MAX) */
    STATE_OPENING          = 4,  /* Штатное открывание */
    STATE_OBSTACLE_REVERSE = 5,  /* Аварийный реверс при препятствии (EN 16005) */
    STATE_FAULT            = 6   /* Безопасный отказ (IEC 61508: I2C, таймаут, перегрузка) */
} door_state_t;

/* Входные команды верхнего уровня */
typedef enum {
    CMD_NONE = 0,
    CMD_OPEN,
    CMD_CLOSE,
    CMD_CALIBRATE,
    CMD_RESET_FAULT
} door_cmd_t;

/* Профиль калибровки и карта эталонных пиков ("барханов"), сохраняемые в EEPROM */
typedef struct {
    uint16_t magic;              /* Маркер валидности EEPROM (0xA55A) */
    uint16_t pwm_open_us;        /* Нижняя граница дороги A0_MIN (по осциллограмме: ~1290 мкс) */
    uint16_t pwm_closed_us;      /* Верхняя граница дороги A0_MAX (по осциллограмме: ~1650 мкс) */
    uint16_t mag_open;           /* Поле MAG3110 в начале (по осциллограмме: ~7400 LSB) */
    uint16_t mag_closed;         /* Поле MAG3110 в конце (по осциллограмме: ~1600 LSB) */
    int16_t  gyro_idle_offset;   /* Статический дрейф нуля Gyro_Z (по осциллограмме: +60 LSB) */
    uint16_t backlash_end_us;    /* Конец зоны стартового люфта (по осциллограмме: ~1360 мкс) */
    uint16_t mesh_zone_us;       /* Центр "большого бархана" натяга шестерён (~1545 мкс) */
    uint16_t mesh_zone_half_w;   /* Полуширина окна маскирования натяга (~30 мкс) */
    uint16_t t_travel_nom_ms;    /* Номинальное время полного хода (~1080 мс) */
} door_cal_profile_t;

/* Контекст экземпляра конечного автомата */
typedef struct {
    const door_hal_t  *hal;
    door_state_t       state;
    door_cal_profile_t cal;

    uint16_t           current_pwm_us;
    uint32_t           state_enter_ms;
    uint32_t           last_step_ms;

    /* Переменные для контроля движения (разнородная избыточность MAG + IMU) */
    uint16_t           prev_mag_sum;
    uint16_t           stall_ticks;
    uint8_t            i2c_err_count;

    /* Вспомогательные аккумуляторы для фазы калибровки */
    uint16_t           cal_peak_jerk_us;
    uint16_t           cal_peak_jerk_val;
    int32_t            cal_gyro_acc;
    uint16_t           cal_gyro_samples;
} door_fsm_t;

void         door_fsm_init(door_fsm_t *fsm, const door_hal_t *hal, const door_cal_profile_t *saved_cal);
void         door_fsm_step(door_fsm_t *fsm, door_cmd_t cmd);
door_state_t door_fsm_get_state(const door_fsm_t *fsm);

#endif /* DOOR_FSM_H */
