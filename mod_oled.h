#ifndef MOD_OLED_H
#define MOD_OLED_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Инициализация OLED-дисплея MOD-OLED-128x64 на контроллере SSD1306 по I2C.
 * @return true, если дисплей ответил подтверждением ACK на шине I2C, иначе false.
 */
bool oled_init(void);

/**
 * @brief Полная очистка видеопамяти (GDDRAM) дисплея (заполнение нулями).
 */
void oled_clear(void);

/**
 * @brief Вывод текущего статуса калибровки сервопривода на экран.
 */
void oled_show_cal(uint16_t pulse_us, int8_t dir, bool moving);

#endif /* MOD_OLED_H */
