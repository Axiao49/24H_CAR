#ifndef _DEVICE_UART_H_
#define _DEVICE_UART_H_

#include "main.h"
#include "usart.h"


void BlueTooth_Init(void);
void Data_Analyse(void);   
void BT_SendString(void);
extern volatile uint8_t Enable_flag;
extern volatile float target_speed;//调参，调完删



#endif
