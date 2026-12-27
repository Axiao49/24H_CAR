#include "main.h"
#include "tim.h"

/* 函数：开启 PWMA/B */
void init_bsp_motor_pwm(void)
{
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1); // PWMA
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4); // PWMB
}

/* 函数：开启 PWMA/B，且能反映是否正常开启 */
// HAL_StatusTypeDef init_bsp_motor_pwm(void)
// {
//     if(HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
//     {
//         return HAL_ERROR;
//     }
//
//     if(HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4) != HAL_OK) // PWMB
//     {
//         return HAL_ERROR;
//     }
//     return HAL_OK;
// }
