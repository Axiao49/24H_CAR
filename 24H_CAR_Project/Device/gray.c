#include "main.h"
#include "string.h"
#include "params.h"
#include "uart.h"
#include "stdio.h"
#include "stdlib.h"
#include "gray.h"

volatile uint8_t gray_pin_state[8] = {0}; // 用数组接收灰度传感器各个引脚的状态

/* 函数：读取灰度传感器各引脚电平状态 */
void get_gray_pin_state(void)
{
    gray_pin_state[0] = HAL_GPIO_ReadPin(D1_PORT, D1_PIN);
    gray_pin_state[1] = HAL_GPIO_ReadPin(D2_PORT, D2_PIN);
    gray_pin_state[2] = HAL_GPIO_ReadPin(D3_PORT, D3_PIN);
    gray_pin_state[3] = HAL_GPIO_ReadPin(D4_PORT, D4_PIN);
    gray_pin_state[4] = HAL_GPIO_ReadPin(D5_PORT, D5_PIN);
    gray_pin_state[5] = HAL_GPIO_ReadPin(D6_PORT, D6_PIN);
    gray_pin_state[6] = HAL_GPIO_ReadPin(D7_PORT, D7_PIN);
    gray_pin_state[7] = HAL_GPIO_ReadPin(D8_PORT, D8_PIN);
}

/* 函数：将灰度传感器 8 路引脚状态拼接为一个字节，方便后续判断
   输出：8 位灰度数据（bit0=D1 … bit7=D8，白底=0、黑线=1） */
uint8_t get_gray_data(void)
{
    get_gray_pin_state();

    uint8_t data = 0;

    for (int i = 0; i < 8; i++)
    {
        if (gray_pin_state[i] == 1)
        {
            data |= (uint8_t)(gray_pin_state[i] << i);
        }
    }

    return data;
}

/* 函数：把 8 位灰度数据转成字符串，例如 "11011101"（左 D1 右 D8） */
void convert_gray_data_to_str(uint8_t gray_data, char *out)
{
    uint8_t i;

    for (i = 0; i < 8; i++)
    {
        out[i] = ((gray_data >> i) & 0x01u) ? '1' : '0'; /* bit0=D1 放最左 */
    }
    out[8] = '\0';
}
