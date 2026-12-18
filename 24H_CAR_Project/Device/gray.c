#include "main.h"
#include "string.h"
#include "params.h"
#include "uart.h"
#include "stdio.h"
#include "string.h"
#include "stdlib.h"

volatile uint8_t PinState [8]={0};//用数组接收灰度传感器各个引脚的状态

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

// 函数：把 8 位灰度数据转成字符串，比如这样的形式：11011101 左 D1 右 D8
void Gray_Data_Trans_Str(uint8_t gray_data, char *out)
{
    uint8_t i;

    for(i = 0; i < 8; i++)
    {
        out[i] = ((gray_data >> i) & 0x01u) ? '1' : '0';   /* bit0=D1 放最左 */
    }
    out[8] = '\0';
}

