#ifndef MOD_MAG_H
#define MOD_MAG_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    int16_t  x;
    int16_t  y;
    int16_t  z;
    uint32_t mag_sum; /* |X| + |Y| + |Z| для быстрой оценки градиента */
    bool     valid;
} mag_data_t;

/* Инициализация MAG3110 (0x0E). Возвращает true, если чип ответил и WHO_AM_I == 0xC4 */
bool mag_init(void);

/* Чтение 3 осей X, Y, Z. Возвращает false при обрыве связи или помехах на I2C */
bool mag_read(mag_data_t *out_data);

#endif /* MOD_MAG_H */
