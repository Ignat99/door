#include "i2c_master.h"
#include <avr/io.h>
#include <util/twi.h>

/* Максимальное число итераций ожидания ответа на шине I2C (защита от зависания) */
#define I2C_TIMEOUT  5000

void i2c_init(void) {
    /* Отключаем внутреннюю подтяжку к 5V на PD0 (SCL) и PD1 (SDA) для защиты 3.3V устройств */
    DDRD  &= ~((1 << PD0) | (1 << PD1));
    PORTD &= ~((1 << PD0) | (1 << PD1));

    /* Частота 100 кГц при F_CPU = 16 МГц: ((16000000 / 100000) - 16) / 2 = 72 */
    TWSR = 0x00;
    TWBR = 72;
    TWCR = (1 << TWEN);
}

bool i2c_start(uint8_t addr_7bit, bool read) {
    /* 1. Отправка условия START */
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    uint16_t t = I2C_TIMEOUT;
    while (!(TWCR & (1 << TWINT))) {
        if (--t == 0) return false;
    }

    uint8_t st = TW_STATUS;
    if (st != TW_START && st != TW_REP_START) {
        return false;
    }

    /* 2. Передача адреса устройства + бит направления (0 = Write, 1 = Read) */
    TWDR = (uint8_t)((addr_7bit << 1) | (read ? 1 : 0));
    TWCR = (1 << TWINT) | (1 << TWEN);
    t = I2C_TIMEOUT;
    while (!(TWCR & (1 << TWINT))) {
        if (--t == 0) return false;
    }

    st = TW_STATUS;
    return (st == TW_MT_SLA_ACK || st == TW_MR_SLA_ACK);
}

bool i2c_write(uint8_t data) {
    TWDR = data;
    TWCR = (1 << TWINT) | (1 << TWEN);
    uint16_t t = I2C_TIMEOUT;
    while (!(TWCR & (1 << TWINT))) {
        if (--t == 0) return false;
    }
    return (TW_STATUS == TW_MT_DATA_ACK);
}

bool i2c_read(uint8_t *out_byte, bool send_ack) {
    TWCR = (1 << TWINT) | (1 << TWEN) | (send_ack ? (1 << TWEA) : 0);
    uint16_t t = I2C_TIMEOUT;
    while (!(TWCR & (1 << TWINT))) {
        if (--t == 0) return false;
    }
    *out_byte = TWDR;
    return true;
}

void i2c_stop(void) {
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
}

bool i2c_write_reg(uint8_t addr_7bit, uint8_t reg, uint8_t val) {
    if (!i2c_start(addr_7bit, false)) {
        i2c_stop();
        return false;
    }
    if (!i2c_write(reg) || !i2c_write(val)) {
        i2c_stop();
        return false;
    }
    i2c_stop();
    return true;
}

bool i2c_read_reg(uint8_t addr_7bit, uint8_t reg, uint8_t *out_val) {
    if (!i2c_start(addr_7bit, false)) {
        i2c_stop();
        return false;
    }
    if (!i2c_write(reg)) {
        i2c_stop();
        return false;
    }
    if (!i2c_start(addr_7bit, true)) {
        i2c_stop();
        return false;
    }
    bool ok = i2c_read(out_val, false);
    i2c_stop();
    return ok;
}

bool i2c_read_burst(uint8_t addr_7bit, uint8_t start_reg, uint8_t *buf, uint8_t len) {
    if (len == 0) return true;

    if (!i2c_start(addr_7bit, false)) {
        i2c_stop();
        return false;
    }
    if (!i2c_write(start_reg)) {
        i2c_stop();
        return false;
    }
    if (!i2c_start(addr_7bit, true)) {
        i2c_stop();
        return false;
    }

    for (uint8_t i = 0; i < len; i++) {
        bool send_ack = (i < (len - 1));
        if (!i2c_read(&buf[i], send_ack)) {
            i2c_stop();
            return false;
        }
    }
    i2c_stop();
    return true;
}
