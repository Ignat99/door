#ifndef MOD_OLED_H
#define MOD_OLED_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Инициализация OLED-дисплея MOD-OLED-128x64 на контроллере SSD1306 по I2C.
 * @note  Требует предварительно инициализированного аппаратного модуля TWI (I2C)
 *        и поданного напряжения 3.3 В на шину UEXT (пин D8 = LOW).
 */
void oled_init(void);

/**
 * @brief Полная очистка видеопамяти (GDDRAM) дисплея (заполнение нулями).
 */
void oled_clear(void);

/**
 * @brief Вывод текущего статуса калибровки сервопривода на экран.
 *
 * @param pulse_us Текущая длительность импульса ШИМ в микросекундах (например, 1500).
 * @param dir      Направление движения: > 0 отображает '+', <= 0 отображает '-'.
 * @param moving   Флаг активного движения: true отображает индикатор '>', false — пробел.
 */
void oled_show_cal(uint16_t pulse_us, int8_t dir, bool moving);

#endif /* MOD_OLED_H */
