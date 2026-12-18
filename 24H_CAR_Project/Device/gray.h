#ifndef _DEVICE_GRAY_H_
#define _DEVICE_GRAY_H_

#include "main.h"


// char *gray_data_read(UART_HandleTypeDef *huart);

void Gray_PinState_Get(void);
uint8_t Gray_Data_Get(void);
void Gray_Data_Trans_Str(uint8_t data, char *out);


#endif
