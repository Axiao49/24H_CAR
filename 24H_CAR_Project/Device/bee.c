#include "bee.h"

volatile uint32_t bee_tick = 0;
volatile uint8_t bee_flag = 0, bee_WaitToStop = 0;

void Bee_Init(void)
{
    bee_tick = 0;
    bee_flag = 0;
    bee_WaitToStop=0;
    bee_stop();          /* 上电默认关闭蜂鸣器（低电平触发） */
}

void bee_start(void)
{
    bee_tick = HAL_GetTick();
    HAL_GPIO_WritePin(BEE_GPIO_Port, BEE_Pin, GPIO_PIN_RESET);
    bee_flag = 0;
    bee_WaitToStop=1;
}
void bee_stop(void)
{
 HAL_GPIO_WritePin(BEE_GPIO_Port, BEE_Pin, GPIO_PIN_SET);
 bee_WaitToStop=0;
}

