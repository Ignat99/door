#define F_CPU 16000000UL
#include "door_hal.h"
#include <avr/io.h>
#include <util/delay.h>
#include <avr/pgmspace.h>

#define SSD1306_ADDR 0x3C  /* Стандартный I2C адрес MOD-OLED-128x64 */
#define MIN_US       900
#define MAX_US       2100

/* --- Компактный шрифт 8x16 (только нужные символы) во Flash --- */
/* Индексы: 0..9 = '0'..'9', 10 = 'u', 11 = 's', 12 = '+', 13 = '-', 14 = '>', 15 = ' ' */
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

/* --- Аппаратный UART1 (пины D0=RX1/PD2, D1=TX1/PD3, 115200 8-N-1) --- */
static void uart1_init(void) {
    /* 115200 бод при F_CPU = 16 МГц с удвоением скорости (U2X1 = 1): UBRR1 = 16 */
    UCSR1A = (1 << U2X1);
    UBRR1H = 0;
    UBRR1L = 16;
    UCSR1B = (1 << RXEN1) | (1 << TXEN1);
    UCSR1C = (1 << UCSZ11) | (1 << UCSZ10); /* 8 бит, без чётности, 1 стоп-бит */
}

static void uart1_putc(char c) {
    while (!(UCSR1A & (1 << UDRE1))) {
        /* Ожидание освобождения буфера передатчика */
    }
    UDR1 = (uint8_t)c;
}

static void uart1_puts(const char *s) {
    while (*s) {
        uart1_putc(*s++);
    }
}

static void uart1_print_u16(uint16_t val) {
    uart1_putc((char)('0' + (val / 1000) % 10));
    uart1_putc((char)('0' + (val / 100)  % 10));
    uart1_putc((char)('0' + (val / 10)   % 10));
    uart1_putc((char)('0' + (val % 10)));
}

/* --- Аппаратный I2C (TWI) --- */
static void twi_init(void) {
    /* Отключаем внутреннюю подтяжку к 5V на PD0 (SCL) и PD1 (SDA) для защиты 3.3V OLED! */
    DDRD  &= ~((1 << PD0) | (1 << PD1));
    PORTD &= ~((1 << PD0) | (1 << PD1));

    TWSR = 0x00;
    TWBR = 12; /* 400 кГц при F_CPU = 16 МГц */
    TWCR = (1 << TWEN);
}

static bool twi_start(uint8_t addr_rw) {
    TWCR = (1 << TWINT) | (1 << TWSTA) | (1 << TWEN);
    uint16_t timeout = 10000;
    while (!(TWCR & (1 << TWINT))) {
        if (--timeout == 0) return false;
    }
    TWDR = addr_rw;
    TWCR = (1 << TWINT) | (1 << TWEN);
    timeout = 10000;
    while (!(TWCR & (1 << TWINT))) {
        if (--timeout == 0) return false;
    }
    return true;
}

static void twi_write(uint8_t data) {
    TWDR = data;
    TWCR = (1 << TWINT) | (1 << TWEN);
    uint16_t timeout = 10000;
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
    twi_write(0x00); /* Co = 0, D/C# = 0 (Команда) */
    twi_write(cmd);
    twi_stop();
}

static void oled_clear(void) {
    for (uint8_t page = 0; page < 8; page++) {
        oled_cmd(0xB0 + page);
        oled_cmd(0x00);
        oled_cmd(0x10);
        if (!twi_start((SSD1306_ADDR << 1) | 0)) return;
        twi_write(0x40); /* Данные */
        for (uint8_t col = 0; col < 128; col++) {
            twi_write(0x00);
        }
        twi_stop();
    }
}

static void oled_init(void) {
    _delay_ms(50); /* Ждем стабилизации 3.3V после включения UEXT_PWR */
    const uint8_t init_seq[] = {
        0xAE,       // Display OFF
        0xD5, 0x80, // Clock divide
        0xA8, 0x3F, // Multiplex 64
        0xD3, 0x00, // Display offset 0
        0x40,       // Start line 0
        0x8D, 0x14, // Charge pump ON
        0x20, 0x02, // Page addressing mode
        0xA1,       // Segment remap (поворот по горизонтали)
        0xC8,       // COM scan dec (поворот по вертикали)
        0xDA, 0x12, // COM pins
        0x81, 0xCF, // Contrast
        0xD9, 0xF1, // Pre-charge
        0xDB, 0x40, // VCOMH
        0xA4,       // Display all on resume
        0xA6,       // Normal display
        0xAF        // Display ON
    };
    for (uint8_t i = 0; i < sizeof(init_seq); i++) {
        oled_cmd(init_seq[i]);
    }
    oled_clear();
}

/* Вывод символа 8x16 в заданную строку страниц (page_top: 0, 2, 4, 6) и колонку X */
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

    /* 2. Настраиваем встроенную кнопку BUT: пин PE2 на вход с подтяжкой */
    DDRE  &= ~(1 << PE2);
    PORTE |= (1 << PE2);

    /* 3. Настраиваем Timer1 для ШИМ 50 Гц на пине D9 (PB5) */
    DDRB |= (1 << PB5);
    TCCR1A = (1 << COM1A1) | (1 << WGM11);
    TCCR1B = (1 << WGM13) | (1 << WGM12) | (1 << CS11);
    ICR1   = 39999;
    OCR1A  = 1500 * 2;

    /* 4. Инициализируем UART1 для USB-SERIAL-M (minicom) */
    uart1_init();
    uart1_puts("\r\n=== OLIMEXINO-32U4 SERVO CALIBRATION ===\r\n");
    uart1_puts("Keys: [+] / [=] +10us | [-] / [_] -10us | [c] center 1500us | [o] 900us | [l] 2100us\r\n");

    /* 5. Инициализируем I2C и OLED */
    twi_init();
    oled_init();
}

static void hw_set_servo_pulse_us(uint16_t pulse_us) {
    if (pulse_us < MIN_US) pulse_us = MIN_US;
    if (pulse_us > MAX_US) pulse_us = MAX_US;
    OCR1A = pulse_us * 2;
}

static bool hw_read_cal_button(void) {
    /* Кнопка замыкает PE2 на GND (активный уровень 0) */
    return !(PINE & (1 << PE2));
}

static void hw_oled_show_cal(uint16_t pulse_us, int8_t dir, bool moving) {
    /* Верхняя строка (page 1): индикатор активности '>' и направление '+' или '-' */
    oled_draw_char8x16(16, 1, moving ? 14 : 15);
    oled_draw_char8x16(28, 1, (dir > 0) ? 12 : 13);

    /* Нижняя строка (page 4): 4 цифры значения в мкс + "us" */
    uint8_t d1 = (pulse_us / 1000) % 10;
    uint8_t d2 = (pulse_us / 100)  % 10;
    uint8_t d3 = (pulse_us / 10)   % 10;
    uint8_t d4 = pulse_us % 10;

    oled_draw_char8x16(24, 4, d1);
    oled_draw_char8x16(34, 4, d2);
    oled_draw_char8x16(44, 4, d3);
    oled_draw_char8x16(54, 4, d4);
    oled_draw_char8x16(68, 4, 10); // 'u'
    oled_draw_char8x16(78, 4, 11); // 's'
}

static void hw_uart_show_cal(uint16_t pulse_us, int8_t dir, bool moving) {
    /* \r перезаписывает текущую строку в minicom без засорения экрана */
    uart1_puts("\rPWM: ");
    uart1_print_u16(pulse_us);
    uart1_puts(" us | Dir: ");
    uart1_putc((dir > 0) ? '+' : '-');
    uart1_puts(moving ? " [RUN] " : " [IDLE]");
}

static int16_t hw_uart_read_char(void) {
    if (UCSR1A & (1 << RXC1)) {
        return (int16_t)UDR1;
    }
    return -1;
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
    .uart_show_cal      = hw_uart_show_cal,
    .uart_read_char     = hw_uart_read_char,
    .delay_ms           = hw_delay_ms
};

const door_hal_t* hal_olimexino_get(void) {
    return &olimexino_hal;
}
