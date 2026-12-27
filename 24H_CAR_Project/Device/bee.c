#include "bee.h"
#include "params.h"

volatile uint32_t bee_tick = 0;
volatile uint8_t bee_flag = 0;
volatile uint8_t bee_wait_to_stop = 0;

/* 函数：初始化蜂鸣器状态 */
void init_bee(void)
{
    bee_tick = 0;
    bee_flag = 0;
    bee_wait_to_stop = 0;
    stop_bee(); /* 上电默认关闭蜂鸣器（低电平触发） */
}

/* 函数：启动蜂鸣器发声并记录起始时间戳 */
void start_bee(void)
{
    bee_tick = HAL_GetTick();
    HAL_GPIO_WritePin(BEE_PORT, BEE_PIN, GPIO_PIN_RESET);
    bee_flag = 0;
    bee_wait_to_stop = 1;
}

/* 函数：停止蜂鸣器发声 */
void stop_bee(void)
{
    HAL_GPIO_WritePin(BEE_PORT, BEE_PIN, GPIO_PIN_SET);
    bee_wait_to_stop = 0;
}
