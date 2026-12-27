#ifndef DEVICE_UART_H
#define DEVICE_UART_H

#include "main.h"
#include "usart.h"

void init_bluetooth(void);
void analyse_uart_data(void);
void send_bt_string(void);

extern volatile uint8_t enable_flag;
extern volatile float target_speed;

#endif
