#include "door_hal.h"
#include <avr/io.h>
#include <util/delay.h>
#include <avr/pgmspace.h>
#include <avr/eeprom.h>

#define SSD1306_ADDR 0x3C
#define MIN_US       900
#define MAX_US       2100
#define EEPROM_MAGIC 0xA55A

typedef struct {
    uint16_t magic;
    servo_cal_data_t data;
} eeprom_storage_t;

static eeprom_storage_t EEMEM ee_cal_storage;
static bool g_mag_present = false;

static const uint8_t font8x16[][16] PROGMEM = {
    {0x00,0xE0,0x10,0x08,0x08,0x10,0xE0,0x00, 0x00,0x0F,0x10,0x20,0x20,0x10,0x0F,0x00}, // 0
    {0x00,0x10,0x10,0xF8,0x00,0x00,0x00,0x00, 0x00,0x20,0x20,0x3F,0x20,0x20,0x00,0x00}, // 1
    {0x00,0x70,0x08,0x08,0x08,0x88,0x70,0x00, 0x00,0x30,0x28,0x24,0x22,0x21,0x30,0x00}, // 2
    {0x00,0x30,0x08,0x88,0x88,0x48,0x30,0x00, 0x00,0x18,0x20,0x20,0x20,0x11,0x0E,0x00}, // 3
    {0x00,0x00,0xC0,0x20,0x10,0xF8,0x00,0x00, 0x00,0x07,0x04,0x24,0x24,0x3F,0x24,0x00}, // 4
    {0x00,0xF8,0x08,0x88,0x88,0x08,0x08,0x00, 0x00,0x19,0x21,0x20,0x20,0x11,0x0E,0x00}, // 5
    {0x00,0xE0,0x10,0x88,0x88,0x18,0x00,0x00, 0x00,0x0F,0x11,0x20,0x20,0x11,0x0E,0x00}, // 6
    {0x00,0x38,0x08,0x08,0xC8,0x38,0x08,0x00, 0x00,0x00,0x00,0x3F,0x00,0x00,0x00,0x00}, // 7
    {0x00,0x70,0x88,0x08,0x08,0x88,0x70,0x00, 0x00,0x1C,0x22,0x21,0x21,0x22,0x1C,0x00}, // 8
    {0x00,0xE0,0x10,0x08,0x08,0x10,0xE0,0x00, 0x00,0x00,0x31,0x22,0x22,0x11,0x0F,0x00}, // 9
    {0x00,0x00,0x80,0x00,0x00,0x80,0x00,0x00, 0x00,0x00,0x1F,0x20,0x20,0x10,0x3F,0x20}, // u (10)
    {0x00,0x00,0x80,0x80,0x80,0x80,0x00,0x00, 0x00,0x00,0x19,0x24,0x24,0x24,0x12,0x00}, // s (11)
    {0x00,0x00,0x00,0xE0,0x00,0x00,0x00,0x00, 0x00,0x02,0x02,0x1F,0x02,0x02,0x00,0x00}, // + (12)
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00, 0x00,0x02,0x02,0x02,0x02,0x02,0x00,0x00}, // - (13)
    {0x00,0x10,0x20,0x40,0x80,0x00,0x00,0x00, 0x00,0x10,0x08,0x04,0x02,0x01,0x00,0x00}, // > (14)
    {0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00, 0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00}  // ' ' (15)
};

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

    /* 100 кГц при F_CPU = 16 МГц: ((16000000 / 100000) - 16) / 2 = 72 */
    TWSR = 0x00;
    TWBR = 72;
    TWCR = (1 << TWEN);
}

static bool twi_start(uint8_t addr_rw) {
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    uint16_t timeout = 5000;
    while (!(TWCR & (1 << TWINT))) {
        if (--timeout == 0) return false;
    }
    TWDR = addr_rw;
    TWCR = (1 << TWINT) | (1 << TWEN);
    timeout = 5000;
    while (!(TWCR & (1 << TWINT))) {
        if (--timeout == 0) return false;
    }
    return true;
}

static void twi_write(uint8_t data) {
    TWDR = data;
    TWCR = (1 << TWINT) | (1 << TWEN);
    uint16_t timeout = 5000;
    while (!(TWCR & (1 << TWINT))) {
        if (--timeout == 0) break;
    }
}

static void twi_stop(void) {
    TWCR = (1 << TWINT) | (1 << TWSTO) | (1 << TWEN);
}

/* --- Драйвер SSD1306 --- */
static void oled_cmd(uint8_t cmd) {
    if (!twi_start((SSD1306_ADDR << 1) | 0)) return;
    twi_write(0x00);
    twi_write(cmd);
    twi_stop();
}

static void oled_clear(void) {
    for (uint8_t page = 0; page < 8; page++) {
        oled_cmd(0xB0 + page);
        oled_cmd(0x00);
        oled_cmd(0x10);
        if (!twi_start((SSD1306_ADDR << 1) | 0)) return;
        twi_write(0x40);
        for (uint8_t col = 0; col < 128; col++) {
            twi_write(0x00);
        }
        twi_stop();
    }
}

static void oled_init(void) {
    const uint8_t init_seq[] = {
        0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x02, 0xA1, 0xC8, 0xDA, 0x12,
        0x81, 0xCF, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6, 0xAF
    };
    for (uint8_t i = 0; i < sizeof(init_seq); i++) {
        oled_cmd(init_seq[i]);
    }
    oled_clear();
}

static void oled_draw_char8x16(uint8_t x, uint8_t page_top, uint8_t glyph_idx) {
    for (uint8_t half = 0; half < 2; half++) {
        oled_cmd(0xB0 + page_top + half);
        oled_cmd(0x00 | (x & 0x0F));
        oled_cmd(0x10 | ((x >> 4) & 0x0F));
        if (!twi_start((SSD1306_ADDR << 1) | 0)) return;
        twi_write(0x40);
        for (uint8_t col = 0; col < 8; col++) {
            uint8_t byte = pgm_read_byte(&font8x16[glyph_idx][half * 8 + col]);
            twi_write(byte);
        }
        twi_stop();
    }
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

static void hw_oled_show_cal(uint16_t pulse_us, int8_t dir, bool moving) {
    oled_draw_char8x16(16, 1, moving ? 14 : 15);
    oled_draw_char8x16(28, 1, (dir > 0) ? 12 : 13);

    oled_draw_char8x16(24, 4, (pulse_us / 1000) % 10);
    oled_draw_char8x16(34, 4, (pulse_us / 100)  % 10);
    oled_draw_char8x16(44, 4, (pulse_us / 10)   % 10);
    oled_draw_char8x16(54, 4, pulse_us % 10);
    oled_draw_char8x16(68, 4, 10);
    oled_draw_char8x16(78, 4, 11);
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
    .oled_show_cal      = hw_oled_show_cal,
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
