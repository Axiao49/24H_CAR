#include "main.h"

// #include "uart.h"
#include <string.h>
#include "params.h"

#include "uart.h"
#include <stdio.h>
#include <string.h>
#include "stdlib.h"

volatile uint8_t PinState [8]={0};//用数组接收灰度传感器各个引脚的状态




// int D1=0,D2=0,D3=0,D4=0,D5=0,D6=0,D7=0,D8=0;
// char *gray_data_read(UART_HandleTypeDef *huart)
// {
//    static char gray_str[9];

//   D1=HAL_GPIO_ReadPin(D1_GPIO_Port,D1_Pin);
//   D2=HAL_GPIO_ReadPin(D2_GPIO_Port,D2_Pin);
//   D3=HAL_GPIO_ReadPin(D3_GPIO_Port,D3_Pin);
//   D4=HAL_GPIO_ReadPin(D4_GPIO_Port,D4_Pin);
//   D5=HAL_GPIO_ReadPin(D5_GPIO_Port,D5_Pin);
//   D6=HAL_GPIO_ReadPin(D6_GPIO_Port,D6_Pin);
//   D7=HAL_GPIO_ReadPin(D7_GPIO_Port,D7_Pin);
//   D8=HAL_GPIO_ReadPin(D8_GPIO_Port,D8_Pin);

//   gray_str[0]='1'-D1;
//   gray_str[1]='1'-D2;
//   gray_str[2]='1'-D3;
//   gray_str[3]='1'-D4;
//   gray_str[4]='1'-D5;
//   gray_str[5]='1'-D6;
//   gray_str[6]='1'-D7;
//   gray_str[7]='1'-D8;
//   gray_str[8]='\0';

//   return gray_str;

// }



/*函数：获取灰度引脚状态*/
void Gray_PinState_Get(void)
{

    PinState [0]=HAL_GPIO_ReadPin(D1_Port,D1_Pin);
    PinState [1]=HAL_GPIO_ReadPin(D2_Port,D2_Pin);
    PinState [2]=HAL_GPIO_ReadPin(D3_Port,D3_Pin);
    PinState [3]=HAL_GPIO_ReadPin(D4_Port,D4_Pin);
    PinState [4]=HAL_GPIO_ReadPin(D5_Port,D5_Pin);
    PinState [5]=HAL_GPIO_ReadPin(D6_Port,D6_Pin);
    PinState [6]=HAL_GPIO_ReadPin(D7_Port,D7_Pin);
    PinState [7]=HAL_GPIO_ReadPin(D8_Port,D8_Pin);

}


/*函数：将灰度传感器数据拼接成一个数据，方便后续判断*/
/*输出：灰度传感器八个引脚状态拼接而成的数据*/
uint8_t Gray_Data_Get(void)
{
    Gray_PinState_Get();

    uint8_t data =0;

    for(int i=0;i<8;i++)
    {
        if(PinState [i] == 1)
        {
            data |= (PinState [i] <<i);
        }

    }

    return data;
}

void gray_test(void)
{
    uint8_t Gray_Data_Get();
    uint8_t data =Gray_Data_Get();
    HAL_UART_Transmit(&huart_bluetooth,&data,1,20);

}
