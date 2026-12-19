!#/bin/sh

avr-gcc -mmcu=atmega32u4 -Os -std=c99 -Wall main.c hal_olimexino.c -o cal.elf && avr-objcopy -O ihex -R .eeprom cal.elf firmware.hex
