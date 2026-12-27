#ifndef DEVICE_OLED_H
#define DEVICE_OLED_H

#include "main.h"

void print_oled_fmt(uint8_t y, uint8_t x, const char *format, ...);
void show_oled_data(void);

#endif
