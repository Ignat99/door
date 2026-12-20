#define F_CPU 16000000UL
#include "door_hal.h"
#include "i2c_master.h"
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

static bool g_oled_present = false;
static bool g_mag_present  = false;
static bool g_mpu_present  = false;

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

/* --- АЦП для контроля тока по шунту на пине A0 (PF7 / ADC7) --- */
static void adc_init(void) {
    /* Отключаем цифровой буфер на PF7 (ADC7 = пин A0 на Arduino Leonardo / OLIMEXINO-32U4) */
    DIDR0 |= (1 << ADC7D);
    /* Опорное напряжение: внутреннее 2.56 В (REFS1=1, REFS0=1), канал ADC7 (MUX2..0 = 0b111) */
    ADMUX  = (1 << REFS1) | (1 << REFS0) | (1 << MUX2) | (1 << MUX1) | (1 << MUX0);
    /* Предделитель 128 (16 МГц / 128 = 125 кГц) */
    ADCSRA = (1 << ADEN) | (1 << ADPS2) | (1 << ADPS1) | (1 << ADPS0);
}

static uint16_t hw_read_servo_shunt_mv(void) {
    ADCSRA |= (1 << ADSC);
    while (ADCSRA & (1 << ADSC)) {}
    uint16_t raw = ADC; /* 0..1023 при 2560 мВ -> 1 LSB = 2.5 мВ */
    return (uint16_t)(((uint32_t)raw * 2560UL) / 1024UL);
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

    /* 4. UART1, АЦП (A0) и шина I2C */
    uart1_init();
    adc_init();
    i2c_init();

    /* Ждем стабилизации питания 3.3V на UEXT */
    _delay_ms(60);

    /* 5. Периферия на шине I2C */
    g_oled_present = oled_init();
    g_mag_present  = mag_init();
    g_mpu_present  = mpu6050_init();
}

static void hw_set_servo_pulse_us(uint16_t pulse_us) {
    if (pulse_us < MIN_US) pulse_us = MIN_US;
    if (pulse_us > MAX_US) pulse_us = MAX_US;
    OCR1A = pulse_us * 2;
}

static bool hw_read_cal_button(void) {
    return !(PINE & (1 << PE2));
}

static bool hw_oled_is_present(void) {
    return g_oled_present;
}

static void hw_oled_show_cal(uint16_t pulse_us, int8_t dir, bool moving) {
    if (!g_oled_present) return;
    oled_show_cal(pulse_us, dir, moving);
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

static bool hw_mpu_is_present(void) {
    return g_mpu_present;
}

static bool hw_mpu_reinit(void) {
    g_mpu_present = mpu6050_init();
    return g_mpu_present;
}

static bool hw_mpu_get_data(mpu6050_data_t *out_data) {
    if (!g_mpu_present) return false;
    return mpu6050_read(out_data);
}

static void hw_uart_show_status(uint16_t pulse_us, uint16_t min_us, uint16_t max_us,
                                uint16_t delay_ms, bool moving, uint16_t shunt_mv,
                                bool mag_present, const mag_data_t *mag,
                                bool mpu_present, const mpu6050_data_t *mpu) {
    uart1_puts("\rPWM:");
    uart1_print_u16_4d(pulse_us);
    uart1_puts(" [");
    uart1_print_u16_4d(min_us);
    uart1_puts("..");
    uart1_print_u16_4d(max_us);
    uart1_puts("] ");
    uart1_puts(moving ? "[MOV]" : "[IDL]");

    /* Токовый шунт A0 (мВ) */
    uart1_puts(" A0:");
    uart1_print_u16_4d(shunt_mv);
    uart1_puts("mV");

    /* Блок MAG3110 */
    if (mag_present) {
        if (mag != 0 && mag->valid) {
            uart1_puts(" | MAG |M|:");
            uart1_print_u32(mag->mag_sum);
        } else {
            uart1_puts(" | MAG:[ERR]");
        }
    } else {
        uart1_puts(" | MAG:N/A");
    }

    /* Блок MPU6050 */
    if (mpu_present) {
        if (mpu != 0 && mpu->valid) {
            uart1_puts(" | MPU GZ:");
            uart1_print_i16(mpu->gz);
            uart1_puts(" Jerk:");
            uart1_print_u32(mpu->jerk_sum);
            uart1_puts(" AX:");
            uart1_print_i16(mpu->ax);
            uart1_puts(" AY:");
            uart1_print_i16(mpu->ay);
        } else {
            uart1_puts(" | MPU:[ERR]");
        }
    } else {
        uart1_puts(" | MPU:N/A");
    }

    uart1_puts("    ");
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
    .init                = hw_init,
    .set_servo_pulse_us  = hw_set_servo_pulse_us,
    .read_cal_button     = hw_read_cal_button,
    .read_servo_shunt_mv = hw_read_servo_shunt_mv,
    .oled_is_present     = hw_oled_is_present,
    .oled_show_cal       = hw_oled_show_cal,
    .mag_is_present      = hw_mag_is_present,
    .mag_reinit          = hw_mag_reinit,
    .mag_get_data        = hw_mag_get_data,
    .mpu_is_present      = hw_mpu_is_present,
    .mpu_reinit          = hw_mpu_reinit,
    .mpu_get_data        = hw_mpu_get_data,
    .uart_show_status    = hw_uart_show_status,
    .uart_print_msg      = hw_uart_print_msg,
    .uart_read_char      = hw_uart_read_char,
    .eeprom_load_cal     = hw_eeprom_load_cal,
    .eeprom_save_cal     = hw_eeprom_save_cal,
    .delay_ms            = hw_delay_ms
};

const door_hal_t* hal_olimexino_get(void) {
    return &olimexino_hal;
}
