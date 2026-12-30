#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

typedef uint16_t Signal;

enum ReservedSignals {
    SIG_EMPTY = 0,
    SIG_ENTRY,   /* Вход в состояние */
    SIG_EXIT,    /* Выход из состояния */
    SIG_INIT,    /* Начальный переход внутрь суперсостояния */
    SIG_SUPER,   /* Запрос родительского состояния */
    SIG_USER     /* Начало пользовательских событий */
};

typedef struct {
    Signal sig;
    /* Сюда добавляется payload события (например, код ошибки или данные) */
} Event;

typedef enum {
    RET_HANDLED,    /* Событие обработано без смены состояния */
    RET_IGNORED,    /* Событие проигнорировано */
    RET_TRAN,       /* Выполнен переход в новое состояние */
    RET_SUPER       /* Делегировать событие родительскому состоянию */
} StateStatus;

struct Hsm;
typedef StateStatus (*StateHandler)(struct Hsm *me, const Event *e);

typedef struct Hsm {
    StateHandler state; /* Текущее активное листовое состояние */
    StateHandler temp;  /* Временный указатель для маршрутизации переходов */
} Hsm;

/* Вспомогательные макросы для чистоты кода */
#define TRAN(target_)  (((Hsm *)me)->temp = (StateHandler)(target_), RET_TRAN)
#define SUPER(parent_) (((Hsm *)me)->temp = (StateHandler)(parent_), RET_SUPER)
