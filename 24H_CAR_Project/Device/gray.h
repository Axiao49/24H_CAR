#ifndef DEVICE_GRAY_H
#define DEVICE_GRAY_H

#include "main.h"

void get_gray_pin_state(void);
uint8_t get_gray_data(void);
void convert_gray_data_to_str(uint8_t gray_data, char *out);

#endif
