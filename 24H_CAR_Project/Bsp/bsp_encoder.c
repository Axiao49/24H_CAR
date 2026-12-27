#include "main.h"
#include "tim.h"

/* 函数：开启编码器 */
void start_bsp_encoder(void)
{
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
}
