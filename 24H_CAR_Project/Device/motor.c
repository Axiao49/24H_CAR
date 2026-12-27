#include "main.h"
#include "stdlib.h"
#include "tim.h"
#include "motor.h"
#include "params.h"
#include "pid.h"

// 比较寄存器值 CCR 是 16 位无符号整数，使用 uint16_t
uint16_t motor_l_pwm_ccr = 0;
uint16_t motor_r_pwm_ccr = 0;

// 占空比绝对值(0~100) 转 CCR：duty = CCR / (ARR+1)，CCR = (ARR+1) * duty / 100
// 用 uint32_t 做中间计算避免溢出，再转成 uint16_t
static uint16_t convert_motor_duty_to_ccr(int duty)
{
    uint32_t ccr = (uint32_t)(MOTOR_PWM_ARR + 1) * (uint32_t)duty / 100u;

    if (ccr > (uint32_t)MOTOR_PWM_ARR)
    {
        ccr = (uint32_t)MOTOR_PWM_ARR;
    }
    return (uint16_t)ccr;
}

/* 函数：直接设置电机 PWM 占空比，不用 PI，用于停车、原地转向等需要立即生效的场景
   输入：motor - MOTOR_A / MOTOR_B，speed - 占空比(-100~100，正负代表方向) */
void set_motor_pwm(int motor, int speed)
{
    /* 占空比限幅到 -100~100 */
    if (speed > 100)
    {
        speed = 100;
    }
    else if (speed < -100)
    {
        speed = -100;
    }

    if (motor == MOTOR_A)
    {
        /* 用占空比的正负决定方向引脚 */
        if (speed > 0)
        {
            HAL_GPIO_WritePin(MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN, GPIO_PIN_SET);
            HAL_GPIO_WritePin(MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN, GPIO_PIN_RESET);
        }
        else if (speed < 0)
        {
            HAL_GPIO_WritePin(MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN, GPIO_PIN_SET);
        }
        else
        {
            HAL_GPIO_WritePin(MOTOR_L_IN1_PORT, MOTOR_L_IN1_PIN, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_L_IN2_PORT, MOTOR_L_IN2_PIN, GPIO_PIN_RESET);
        }

        motor_l_pwm_ccr = convert_motor_duty_to_ccr(abs(speed)); /* 取绝对值算占空比大小 */
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)motor_l_pwm_ccr);
    }
    else if (motor == MOTOR_B)
    {
        if (speed > 0)
        {
            HAL_GPIO_WritePin(MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN, GPIO_PIN_SET);
        }
        else if (speed < 0)
        {
            HAL_GPIO_WritePin(MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN, GPIO_PIN_SET);
            HAL_GPIO_WritePin(MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN, GPIO_PIN_RESET);
        }
        else
        {
            HAL_GPIO_WritePin(MOTOR_R_IN1_PORT, MOTOR_R_IN1_PIN, GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_R_IN2_PORT, MOTOR_R_IN2_PIN, GPIO_PIN_RESET);
        }

        motor_r_pwm_ccr = convert_motor_duty_to_ccr(abs(speed));
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, (uint32_t)motor_r_pwm_ccr);
    }
}

/* 函数：立即停车（方向引脚拉低 + PWM CCR 清零 + 复位左右轮 PI） */
void stop_car(void)
{
    set_motor_pwm(MOTOR_A, 0);
    set_motor_pwm(MOTOR_B, 0);
    reset_speed_pi(&speed_pi_l);
    reset_speed_pi(&speed_pi_r);
}

/* 函数：用 PI 闭环设置电机速度，PI 全程 float，最后写电机时才强转 int
   输入：motor - MOTOR_A / MOTOR_B，target_speed - 目标速度，actual_speed - 编码器实测速度 */
void set_motor_speed(int motor, float target_speed, float actual_speed)
{
    float pwm;

    if (motor == MOTOR_A)
    {
        pwm = update_speed_pi(&speed_pi_l, target_speed, actual_speed);
    }
    else if (motor == MOTOR_B)
    {
        pwm = update_speed_pi(&speed_pi_r, target_speed, actual_speed);
    }
    else
    {
        return;
    }

    set_motor_pwm(motor, (int)pwm); /* 唯一一次 float -> int 强转 */
}
