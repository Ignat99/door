#include <stdint.h>
#include <stdbool.h>

/* 1. Универсальные состояния (не зависят от типа привода) */
typedef enum {
    ST_UNCONFIGURED = 0,
    ST_CALIBRATING,
    ST_IDLE_OPEN,
    ST_CLOSING_MASKED,   /* Маскирование стартового люфта */
    ST_CLOSING_ACTIVE,   /* Активный контроль препятствий */
    ST_IDLE_CLOSED,
    ST_REVERSE_SAFE,     /* Аварийный реверс по EN 16005 */
    ST_FAULT_LOCKOUT,    /* Безопасное состояние по IEC 61508 */
    ST_COUNT
} fsm_state_t;

/* 2. Универсальные события (генерируются слоем нормализации сенсоров) */
typedef enum {
    EV_NONE = 0,
    EV_CMD_CALIBRATE,
    EV_CAL_DONE,
    EV_CMD_CLOSE,
    EV_CMD_OPEN,
    EV_MASK_EXPIRED,     /* Время стартового люфта вышло */
    EV_POS_REACHED,      /* Нормализованная позиция >= 970 (из 1000) */
    EV_OBSTACLE_HARD,    /* Превышен порог рывка (Jerk) или отскок Gyro */
    EV_OBSTACLE_SOFT,    /* Плато позиции при активном токе (Stall) */
    EV_HW_FAULT,         /* Таймаут шины, обрыв датчика, превышение T_max */
    EV_COUNT
} fsm_event_t;

/* 3. Нормализованный контекст (все физические единицы приведены к [0..1000]) */
typedef struct {
    uint16_t pos_norm;       /* 0 = полностью открыто, 1000 = закрыто */
    int16_t  vel_norm;       /* Нормализованная скорость */
    uint16_t force_norm;     /* Ток/усилие в промилле от U_shunt_max */
    uint32_t state_timer_ms; /* Время пребывания в текущем состоянии */
    uint16_t mask_time_ms;   /* Измеренный при Teach-In люфт (мс) */
    uint16_t max_travel_ms;  /* Измеренное время полного хода * 1.3 */
} fsm_ctx_t;

typedef void (*fsm_action_fn)(fsm_ctx_t *ctx);

typedef struct {
    fsm_state_t   next_state;
    fsm_action_fn action;
} fsm_cell_t;

/* Прототипы действий (реализуются через HAL) */
void act_nop(fsm_ctx_t *ctx);
void act_start_cal(fsm_ctx_t *ctx);
void act_drive_close(fsm_ctx_t *ctx);
void act_drive_open(fsm_ctx_t *ctx);
void act_stop_hold(fsm_ctx_t *ctx);
void act_safe_halt(fsm_ctx_t *ctx);

/* 4. Детерминированная матрица переходов [Состояние][Событие] */
static const fsm_cell_t fsm_table[ST_COUNT][EV_COUNT] = {
    [ST_UNCONFIGURED] = {
        [EV_CMD_CALIBRATE] = { ST_CALIBRATING,    act_start_cal },
        [EV_HW_FAULT]      = { ST_FAULT_LOCKOUT,  act_safe_halt }
    },
    [ST_CALIBRATING] = {
        [EV_CAL_DONE]      = { ST_IDLE_OPEN,      act_stop_hold },
        [EV_HW_FAULT]      = { ST_FAULT_LOCKOUT,  act_safe_halt }
    },
    [ST_IDLE_OPEN] = {
        [EV_CMD_CLOSE]     = { ST_CLOSING_MASKED, act_drive_close },
        [EV_CMD_CALIBRATE] = { ST_CALIBRATING,    act_start_cal },
        [EV_HW_FAULT]      = { ST_FAULT_LOCKOUT,  act_safe_halt }
    },
    [ST_CLOSING_MASKED] = {
        /* В фазе люфта игнорируем EV_OBSTACLE_SOFT (нулевую скорость), но ловим жесткий удар */
        [EV_MASK_EXPIRED]  = { ST_CLOSING_ACTIVE, act_nop },
        [EV_OBSTACLE_HARD] = { ST_REVERSE_SAFE,   act_drive_open },
        [EV_HW_FAULT]      = { ST_FAULT_LOCKOUT,  act_safe_halt }
    },
    [ST_CLOSING_ACTIVE] = {
        [EV_POS_REACHED]   = { ST_IDLE_CLOSED,    act_stop_hold },
        [EV_OBSTACLE_HARD] = { ST_REVERSE_SAFE,   act_drive_open },
        [EV_OBSTACLE_SOFT] = { ST_REVERSE_SAFE,   act_drive_open },
        [EV_HW_FAULT]      = { ST_FAULT_LOCKOUT,  act_safe_halt }
    },
    [ST_IDLE_CLOSED] = {
        [EV_CMD_OPEN]      = { ST_REVERSE_SAFE,   act_drive_open },
        [EV_HW_FAULT]      = { ST_FAULT_LOCKOUT,  act_safe_halt }
    },
    [ST_REVERSE_SAFE] = {
        [EV_POS_REACHED]   = { ST_IDLE_OPEN,      act_stop_hold },
        [EV_HW_FAULT]      = { ST_FAULT_LOCKOUT,  act_safe_halt }
    },
    [ST_FAULT_LOCKOUT] = {
        /* Выход только через аппаратный сброс или перекалибровку */
        [EV_CMD_CALIBRATE] = { ST_CALIBRATING,    act_start_cal }
    }
};

/* Шаг автомата: O(1) по времени, без ветвлений if-else */
fsm_state_t fsm_step(fsm_state_t current, fsm_event_t event, fsm_ctx_t *ctx) {
    if (current >= ST_COUNT || event >= EV_COUNT) {
        act_safe_halt(ctx);
        return ST_FAULT_LOCKOUT;
    }
    const fsm_cell_t cell = fsm_table[current][event];
    if (cell.action != NULL) {
        cell.action(ctx);
    }
    /* Если переход не задан в таблице (next_state == 0 при current != 0), остаемся в текущем */
    if (cell.next_state == ST_UNCONFIGURED && current != ST_UNCONFIGURED) {
        return current;
    }
    return cell.next_state;
}
