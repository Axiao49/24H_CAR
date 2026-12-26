#include "main.h"
#include "stdlib.h"
#include "tim.h"
#include "motor.h"
#include "params.h"
#include "pid.h"

// 比较寄存器值CCR 是 16 位正整数，所以用 uint16_t
uint16_t Motor_L_Pwm_Ccr = 0;
uint16_t Motor_R_Pwm_Ccr = 0;

// 占空比绝对值(0~100) 转 CCR：一般 duty = CCR / (ARR+1), CCR = (ARR+1) * duty / 100 
// 用 uint32_t 做中间计算避免溢出，再转成 uint16_t
static uint16_t Motor_Duty_To_Ccr(int duty)
{
    uint32_t ccr = (uint32_t)(Motor_Pwm_Arr + 1) * (uint32_t)duty / 100u;

    if(ccr > (uint32_t)Motor_Pwm_Arr)  
    {
        ccr = (uint32_t)Motor_Pwm_Arr;
    }
    return (uint16_t)ccr;
}

// 函数：直接设置电机 PWM 占空比，不用 PI，用于停车等需要立即生效的场景
// 输入：motor - MOTORA/MOTORB，speed - 占空比(-100~100，正负代表方向)
void Motor_SetPwm(int motor, int speed)
{
    /* 占空比限幅到 -100~100 */
    if(speed > 100)
    {
        speed = 100;
    }
    else if(speed < -100)
    {
        speed = -100;
    }

    if(motor == MOTORA)
    {
        /* 用占空比的正负决定方向引脚 */
        if(speed > 0)
        {
            HAL_GPIO_WritePin(MOTOR_L_IN1_PORT,MOTOR_L_IN1_PIN,GPIO_PIN_SET);
            HAL_GPIO_WritePin(MOTOR_L_IN2_PORT,MOTOR_L_IN2_PIN,GPIO_PIN_RESET);
        }
        else if(speed < 0)
        {
            HAL_GPIO_WritePin(MOTOR_L_IN1_PORT,MOTOR_L_IN1_PIN,GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_L_IN2_PORT,MOTOR_L_IN2_PIN,GPIO_PIN_SET);
        }
        else
        {
            HAL_GPIO_WritePin(MOTOR_L_IN1_PORT,MOTOR_L_IN1_PIN,GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_L_IN2_PORT,MOTOR_L_IN2_PIN,GPIO_PIN_RESET);
        }

        Motor_L_Pwm_Ccr = Motor_Duty_To_Ccr(abs(speed));   /* 取绝对值算占空比大小 */
        __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,(uint32_t)Motor_L_Pwm_Ccr);
    }
    else if(motor == MOTORB)
    {
        if(speed > 0)
        {
            HAL_GPIO_WritePin(MOTOR_R_IN1_PORT,MOTOR_R_IN1_PIN,GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_R_IN2_PORT,MOTOR_R_IN2_PIN,GPIO_PIN_SET);
        }
        else if(speed < 0)
        {
            HAL_GPIO_WritePin(MOTOR_R_IN1_PORT,MOTOR_R_IN1_PIN,GPIO_PIN_SET);
            HAL_GPIO_WritePin(MOTOR_R_IN2_PORT,MOTOR_R_IN2_PIN,GPIO_PIN_RESET);
        }
        else
        {
            HAL_GPIO_WritePin(MOTOR_R_IN1_PORT,MOTOR_R_IN1_PIN,GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_R_IN2_PORT,MOTOR_R_IN2_PIN,GPIO_PIN_RESET);
        }

        Motor_R_Pwm_Ccr = Motor_Duty_To_Ccr(abs(speed));
        __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_4,(uint32_t)Motor_R_Pwm_Ccr);
    }
}

void Car_Stop(void)
{
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,0);
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_4,0);
    Speed_PI_Reset(&Speed_PI_L);
    Speed_PI_Reset(&Speed_PI_R);
}

// 函数：用 PI 的电机设置，PI 全程 float，最后写电机时才强转 int
// 输入：motor - MOTORA/MOTORB，target_speed - 目标速度，actual_speed - 编码器实测速度
void Motor_Set(int motor, float target_speed, float actual_speed)
{
    float pwm;

    if(motor == MOTORA)
    {
        pwm = Speed_PI_Update(&Speed_PI_L, target_speed, actual_speed);
    }
    else if(motor == MOTORB)
    {
        pwm = Speed_PI_Update(&Speed_PI_R, target_speed, actual_speed);
    }
    else
    {
        return;
    }

    Motor_SetPwm(motor, (int)pwm);    /* 唯一一次 float -> int 强转 */
}
