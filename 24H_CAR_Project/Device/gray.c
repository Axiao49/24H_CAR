#include "main.h"
#include "uart.h"
#include <string.h>

int D1=0,D2=0,D3=0,D4=0,D5=0,D6=0,D7=0,D8=0;
char *gray_data_read(UART_HandleTypeDef *huart)
{
   static char gray_str[9];

  D1=HAL_GPIO_ReadPin(D1_GPIO_Port,D1_Pin);
  D2=HAL_GPIO_ReadPin(D2_GPIO_Port,D2_Pin);
  D3=HAL_GPIO_ReadPin(D3_GPIO_Port,D3_Pin);
  D4=HAL_GPIO_ReadPin(D4_GPIO_Port,D4_Pin);
  D5=HAL_GPIO_ReadPin(D5_GPIO_Port,D5_Pin);
  D6=HAL_GPIO_ReadPin(D6_GPIO_Port,D6_Pin);
  D7=HAL_GPIO_ReadPin(D7_GPIO_Port,D7_Pin);
  D8=HAL_GPIO_ReadPin(D8_GPIO_Port,D8_Pin);

  gray_str[0]='1'-D1;
  gray_str[1]='1'-D2;
  gray_str[2]='1'-D3;
  gray_str[3]='1'-D4;
  gray_str[4]='1'-D5;
  gray_str[5]='1'-D6;
  gray_str[6]='1'-D7;
  gray_str[7]='1'-D8;
  gray_str[8]='\0';

  return gray_str;

}
