#ifndef DEVICE_BEE_H
#define DEVICE_BEE_H

#include "main.h"

/* BEE_MS、BEE_PORT、BEE_PIN 定义于 params.h */

/* 由 bee.c 定义，供 main.c / uart.c 访问 */
extern volatile uint32_t bee_tick;
extern volatile uint8_t bee_flag;
extern volatile uint8_t bee_wait_to_stop;

void init_bee(void);
void start_bee(void);
void stop_bee(void);

#endif
