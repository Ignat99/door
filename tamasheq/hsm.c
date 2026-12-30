static const Event entryEvt = { SIG_ENTRY };
static const Event exitEvt  = { SIG_EXIT };
static const Event initEvt  = { SIG_INIT };
static const Event superEvt = { SIG_SUPER };

StateStatus Hsm_Top(Hsm *me, const Event *e) {
    (void)me;
    (void)e;
    return RET_IGNORED; /* Корень иерархии поглощает необработанные события */
}

void Hsm_Init(Hsm *me, StateHandler initial) {
    StateHandler path[8]; /* Максимальная глубина вложенности (без рекурсии и кучи) */
    int8_t ip = -1;

    me->state = &Hsm_Top;
    (*initial)(me, &initEvt); /* Выполняем начальный переход */

    /* Спускаемся по начальным переходам суперсостояний до листа */
    StateHandler t = me->temp;
    while (t != me->state) {
        ip = 0;
        path[0] = t;
        (*t)(me, &superEvt);
        while (me->temp != me->state) {
            path[++ip] = me->temp;
            (*me->temp)(me, &superEvt);
        }
        while (ip >= 0) {
            (*path[ip--])(me, &entryEvt);
        }
        me->state = t;
        if ((*t)(me, &initEvt) != RET_TRAN) {
            break;
        }
        t = me->temp;
    }
}

void Hsm_Dispatch(Hsm *me, const Event *e) {
    StateHandler s = me->state;
    StateHandler t;
    StateStatus r;

    /* 1. Всплытие события по иерархии от текущего состояния к Hsm_Top */
    do {
        t = s;
        r = (*t)(me, e);
        if (r == RET_SUPER) {
            s = me->temp; /* Переходим к родителю */
        }
    } while (r == RET_SUPER);

    /* 2. Если произошёл переход (RET_TRAN) */
    if (r == RET_TRAN) {
        StateHandler path[8];
        int8_t ip = -1;

        path[0] = me->temp; /* Целевое состояние */
        path[1] = t;        /* Источник перехода (состояние, которое вернуло RET_TRAN) */

        /* Выходим из всех вложенных состояний от текущего (me->state) до источника (t) */
        for (s = me->state; s != t; ) {
            if ((*s)(me, &exitEvt) == RET_HANDLED) {
                (*s)(me, &superEvt);
            }
            s = me->temp;
        }

        /* Поиск LCA (Lowest Common Ancestor) между источником (t) и целью (path[0]) */
        StateHandler target = path[0];
        if (t == target) { /* Самопереход (Self-transition) */
            (*t)(me, &exitEvt);
            ip = 0;
        } else {
            (*target)(me, &superEvt);
            target = me->temp;
            if (t == target) { /* Цель — прямой потомок источника */
                ip = 0;
            } else {
                (*t)(me, &superEvt);
                if (me->temp == target) { /* Общий родитель */
                    (*t)(me, &exitEvt);
                    ip = 0;
                } else {
                    /* Общий случай: строим путь от цели вверх и ищем пересечение с предками источника */
                    ip = 1;
                    path[1] = target;
                    while (target != &Hsm_Top) {
                        (*target)(me, &superEvt);
                        target = me->temp;
                        path[++ip] = target;
                    }
                    /* Ищем LCA, поднимаясь от t вверх */
                    int8_t iq;
                    bool lcaFound = false;
                    while (!lcaFound) {
                        for (iq = 0; iq <= ip; ++iq) {
                            if (t == path[iq]) {
                                ip = iq - 1;
                                lcaFound = true;
                                break;
                            }
                        }
                        if (!lcaFound) {
                            (*t)(me, &exitEvt);
                            (*t)(me, &superEvt);
                            t = me->temp;
                        }
                    }
                }
            }
        }

        /* Входим во все состояния вниз по найденному пути до цели */
        while (ip >= 0) {
            (*path[ip--])(me, &entryEvt);
        }

        t = path[0];
        me->state = t;

        /* Если целевое состояние само является суперсостоянием — обрабатываем его SIG_INIT */
        while ((*t)(me, &initEvt) == RET_TRAN) {
            ip = 0;
            path[0] = me->temp;
            (*me->temp)(me, &superEvt);
            while (me->temp != t) {
                path[++ip] = me->temp;
                (*me->temp)(me, &superEvt);
            }
            while (ip >= 0) {
                (*path[ip--])(me, &entryEvt);
            }
            t = path[0];
            me->state = t;
        }
    }
}
