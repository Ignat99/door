#define F_CPU 16000000UL
#include "door_hal.h"
#include "mod_oled.h"
#include <avr/io.h>
#include <util/delay.h>
#include <avr/eeprom.h>

#define MIN_US       900
#define MAX_US       2100
#define EEPROM_MAGIC 0xA55A

typedef struct {
    uint16_t magic;
    servo_cal_data_t data;
} eeprom_storage_t;

static eeprom_storage_t EEMEM ee_cal_storage;
static bool g_mag_present = false;

/* --- Аппаратный UART1 (115200 8-N-1) --- */
static void uart1_init(void) {
    UCSR1A = (1 << U2X1);
    UBRR1H = 0;
    UBRR1L = 16;
    UCSR1B = (1 << RXEN1) | (1 << TXEN1);
    UCSR1C = (1 << UCSZ11) | (1 << UCSZ10);
}

static void uart1_putc(char c) {
    while (!(UCSR1A & (1 << UDRE1))) {}
    UDR1 = (uint8_t)c;
}

static void uart1_puts(const char *s) {
    while (*s) {
        uart1_putc(*s++);
    }
}

static void uart1_print_u16_4d(uint16_t val) {
    uart1_putc((char)('0' + (val / 1000) % 10));
    uart1_putc((char)('0' + (val / 100)  % 10));
    uart1_putc((char)('0' + (val / 10)   % 10));
    uart1_putc((char)('0' + (val % 10)));
}

static void uart1_print_u16_2d(uint16_t val) {
    uart1_putc((char)('0' + (val / 10) % 10));
    uart1_putc((char)('0' + (val % 10)));
}

static void uart1_print_i16(int16_t val) {
    uint16_t abs_v;
    if (val < 0) {
        uart1_putc('-');
        abs_v = (uint16_t)(-(int32_t)val);
    } else {
        uart1_putc('+');
        abs_v = (uint16_t)val;
    }
    char buf[6];
    uint8_t idx = 0;
    if (abs_v == 0) {
        uart1_putc('0');
        return;
    }
    while (abs_v > 0) {
        buf[idx++] = (char)('0' + (abs_v % 10));
        abs_v /= 10;
    }
    while (idx > 0) {
        uart1_putc(buf[--idx]);
    }
}

static void uart1_print_u32(uint32_t val) {
    char buf[11];
    uint8_t idx = 0;
    if (val == 0) {
        uart1_putc('0');
        return;
    }
    while (val > 0) {
        buf[idx++] = (char)('0' + (val % 10));
        val /= 10;
    }
    while (idx > 0) {
        uart1_putc(buf[--idx]);
    }
}

/* --- Аппаратный I2C (TWI) 100 кГц --- */
static void twi_init(void) {
    /* Отключаем внутреннюю подтяжку к 5V на PD0 (SCL) и PD1 (SDA) */
    DDRD  &= ~((1 << PD0) | (1 << PD1));
    PORTD &= ~((1 << PD0) | (1 << PD1));

    /* 100 кГц при F_CPU = 16 МГц */
    TWSR = 0x00;
    TWBR = 72;
    TWCR = (1 << TWEN);
}

/* --- Реализация методов HAL --- */
static void hw_init(void) {
    /* 1. Включаем питание 3.3V на шине UEXT: пин D8 (PB4) = OUTPUT, LOW */
    DDRB  |= (1 << PB4);
    PORTB &= ~(1 << PB4);

    /* 2. Кнопка BUT: пин PE2 на вход с подтяжкой */
    DDRE  &= ~(1 << PE2);
    PORTE |= (1 << PE2);

    /* 3. Timer1 для ШИМ 50 Гц на пине D9 (PB5) */
    DDRB |= (1 << PB5);
    TCCR1A = (1 << COM1A1) | (1 << WGM11);
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);
    ICR1   = 39999;
    OCR1A  = 1500 * 2;

    /* 4. UART1 и I2C */
    uart1_init();
    twi_init();

    /* Ждем стабилизации питания 3.3V на UEXT */
    _delay_ms(60);

    /* 5. Периферия на шине I2C */
    oled_init();
    g_mag_present = mag_init();
}

static void hw_set_servo_pulse_us(uint16_t pulse_us) {
    if (pulse_us < MIN_US) pulse_us = MIN_US;
    if (pulse_us > MAX_US) pulse_us = MAX_US;
    OCR1A = pulse_us * 2;
}

static bool hw_read_cal_button(void) {
    return !(PINE & (1 << PE2));
}

static void hw_uart_show_status(uint16_t pulse_us, uint16_t min_us, uint16_t max_us,
                                uint16_t delay_ms, bool moving,
                                bool mag_present, const mag_data_t *mag) {
    uart1_puts("\rPWM:");
    uart1_print_u16_4d(pulse_us);
    uart1_puts(" [");
    uart1_print_u16_4d(min_us);
    uart1_puts("..");
    uart1_print_u16_4d(max_us);
    uart1_puts("] Sm:");
    uart1_print_u16_2d(delay_ms);
    uart1_puts("ms ");
    uart1_puts(moving ? "[MOV] " : "[IDL] ");

    if (mag_present) {
        if (mag != 0 && mag->valid) {
            uart1_puts("| MAG X:");
            uart1_print_i16(mag->x);
            uart1_puts(" Y:");
            uart1_print_i16(mag->y);
            uart1_puts(" Z:");
            uart1_print_i16(mag->z);
            uart1_puts(" |M|:");
            uart1_print_u32(mag->mag_sum);
            uart1_puts("    ");
        } else {
            uart1_puts("| MAG: [I2C READ ERROR]          ");
        }
    } else {
        uart1_puts("| MAG: N/A                       ");
    }
}

static void hw_uart_print_msg(const char *msg) {
    uart1_puts(msg);
}

static int16_t hw_uart_read_char(void) {
    if (UCSR1A & (1 << RXC1)) {
        return (int16_t)UDR1;
    }
    return -1;
}

static bool hw_mag_is_present(void) {
    return g_mag_present;
}

static bool hw_mag_reinit(void) {
    g_mag_present = mag_init();
    return g_mag_present;
}

static bool hw_mag_get_data(mag_data_t *out_data) {
    if (!g_mag_present) return false;
    return mag_read(out_data);
}

static bool hw_eeprom_load_cal(servo_cal_data_t *out_data) {
    eeprom_storage_t tmp;
    eeprom_read_block(&tmp, &ee_cal_storage, sizeof(eeprom_storage_t));
    if (tmp.magic == EEPROM_MAGIC) {
        *out_data = tmp.data;
        return true;
    }
    return false;
}

static void hw_eeprom_save_cal(const servo_cal_data_t *in_data) {
    eeprom_storage_t tmp;
    tmp.magic = EEPROM_MAGIC;
    tmp.data  = *in_data;
    eeprom_update_block(&tmp, &ee_cal_storage, sizeof(eeprom_storage_t));
}

static void hw_delay_ms(uint16_t ms) {
    while (ms--) {
        _delay_ms(1);
    }
}

static const door_hal_t olimexino_hal = {
    .init               = hw_init,
    .set_servo_pulse_us = hw_set_servo_pulse_us,
    .read_cal_button    = hw_read_cal_button,
    .oled_show_cal      = oled_show_cal,
    .uart_show_status   = hw_uart_show_status,
    .uart_print_msg     = hw_uart_print_msg,
    .uart_read_char     = hw_uart_read_char,
    .mag_is_present     = hw_mag_is_present,
    .mag_reinit         = hw_mag_reinit,
    .mag_get_data       = hw_mag_get_data,
    .eeprom_load_cal    = hw_eeprom_load_cal,
    .eeprom_save_cal    = hw_eeprom_save_cal,
    .delay_ms           = hw_delay_ms
};

const door_hal_t* hal_olimexino_get(void) {
    return &olimexino_hal;
}
