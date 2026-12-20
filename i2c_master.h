#ifndef I2C_MASTER_H
#define I2C_MASTER_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief Инициализация аппаратного модуля TWI (I2C) ATmega32U4 на частоте 100 кГц.
 * @note  Отключает внутренние подтягивающие резисторы к 5 В на пинах PD0 (SCL) и PD1 (SDA)
 *        для безопасной работы с периферией 3.3 В на шине UEXT.
 */
void i2c_init(void);

/**
 * @brief Формирует условие START (или Repeated START) и передаёт 7-битный адрес с битом R/W.
 * @param addr_7bit 7-битный I2C-адрес устройства (например, 0x3C, 0x0E, 0x68).
 * @param read      false — режим записи (W = 0), true — режим чтения (R = 1).
 * @return true, если ведомое устройство ответило подтверждением (ACK).
 */
bool i2c_start(uint8_t addr_7bit, bool read);

/**
 * @brief Передаёт один байт данных по шине I2C.
 * @param data Байт для отправки.
 * @return true, если получено подтверждение (ACK) от ведомого устройства.
 */
bool i2c_write(uint8_t data);

/**
 * @brief Считывает один байт данных с шины I2C.
 * @param out_byte Указатель для сохранения принятого байта.
 * @param send_ack true — отправить ACK (для чтения следующих байтов), false — отправить NACK (последний байт).
 * @return true при успешном приёме без таймаута.
 */
bool i2c_read(uint8_t *out_byte, bool send_ack);

/**
 * @brief Формирует условие STOP и освобождает шину I2C.
 */
void i2c_stop(void);

/**
 * @brief Запись одного байта в указанный регистр устройства (START -> Addr+W -> Reg -> Val -> STOP).
 */
bool i2c_write_reg(uint8_t addr_7bit, uint8_t reg, uint8_t val);

/**
 * @brief Чтение одного байта из указанного регистра устройства (START -> Addr+W -> Reg -> RepSTART -> Addr+R -> Read(NACK) -> STOP).
 */
bool i2c_read_reg(uint8_t addr_7bit, uint8_t reg, uint8_t *out_val);

/**
 * @brief Пакетное чтение нескольких байтов подряд начиная с указанного регистра (auto-increment).
 */
bool i2c_read_burst(uint8_t addr_7bit, uint8_t start_reg, uint8_t *buf, uint8_t len);

#endif /* I2C_MASTER_H */
