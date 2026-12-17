#ifndef _DEVICE_BEE_H_
#define _DEVICE_BEE_H_

#include "main.h"

/* BEE_MS 定义于 params.h */

/* 由 bee.c 定义，供 main.c / uart.c 访问 */
extern volatile uint32_t bee_tick;
extern volatile uint8_t bee_flag;
extern volatile uint8_t bee_WaitToStop;

void Bee_Init(void);
void bee_stop(void);
void bee_start(void);

#endif
