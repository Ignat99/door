enum AppSignals {
    EV_START_FWD = SIG_USER,
    EV_START_REV,
    EV_STOP,
    EV_HW_FAULT,
    EV_ESTOP,
    EV_RESET
};

typedef struct {
    Hsm super;           /* Наследование базовой структуры HSM */
    uint32_t faultCount; /* Контекстная память автомата */
} DriveController;

/* Прототипы состояний */
StateStatus Drive_Initial(DriveController *me, const Event *e);
StateStatus Drive_Operational(DriveController *me, const Event *e);
StateStatus Drive_Idle(DriveController *me, const Event *e);
StateStatus Drive_Moving(DriveController *me, const Event *e);
StateStatus Drive_Reverse(DriveController *me, const Event *e);
StateStatus Drive_Fault(DriveController *me, const Event *e);

/* Начальный псевдо-состояние */
StateStatus Drive_Initial(DriveController *me, const Event *e) {
    (void)e;
    me->faultCount = 0;
    return TRAN(&Drive_Operational);
}

/* Суперсостояние: оборачивает все штатные режимы */
StateStatus Drive_Operational(DriveController *me, const Event *e) {
    switch (e->sig) {
        case SIG_ENTRY:
            /* Включить питание силовой части */
            return RET_HANDLED;

        case SIG_INIT:
            /* При входе в Operational по умолчанию попадаем в Idle */
            return TRAN(&Drive_Idle);

        case SIG_EXIT:
            /* Безопасно обесточить привод при любом выходе из Operational */
            return RET_HANDLED;

        /* Централизованный перехват аварий для IDLE, MOVING и REVERSE */
        case EV_HW_FAULT:
        case EV_ESTOP:
            me->faultCount++;
            return TRAN(&Drive_Fault);
    }
    return SUPER(&Hsm_Top);
}

StateStatus Drive_Idle(DriveController *me, const Event *e) {
    switch (e->sig) {
        case EV_START_FWD: return TRAN(&Drive_Moving);
        case EV_START_REV: return TRAN(&Drive_Reverse);
    }
    /* Все остальные события (включая EV_ESTOP) делегируются в Operational */
    return SUPER(&Drive_Operational);
}

StateStatus Drive_Moving(DriveController *me, const Event *e) {
    switch (e->sig) {
        case SIG_ENTRY: /* Запустить ШИМ вперёд */ return RET_HANDLED;
        case SIG_EXIT:  /* Остановить ШИМ */       return RET_HANDLED;
        case EV_STOP:   return TRAN(&Drive_Idle);
    }
    return SUPER(&Drive_Operational);
}

StateStatus Drive_Reverse(DriveController *me, const Event *e) {
    switch (e->sig) {
        case SIG_ENTRY: /* Запустить ШИМ назад */ return RET_HANDLED;
        case SIG_EXIT:  /* Остановить ШИМ */      return RET_HANDLED;
        case EV_STOP:   return TRAN(&Drive_Idle);
    }
    return SUPER(&Drive_Operational);
}

StateStatus Drive_Fault(DriveController *me, const Event *e) {
    switch (e->sig) {
        case SIG_ENTRY: /* Активировать аппаратный тормоз */ return RET_HANDLED;
        case EV_RESET:  return TRAN(&Drive_Operational);
    }
    return SUPER(&Hsm_Top);
}
