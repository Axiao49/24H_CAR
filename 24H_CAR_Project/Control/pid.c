#include "params.h"
#include "encoder.h"
#include "motor.h"
#include "pid.h"

/* 左轮速度 PI 控制器 */
speed_pi_t speed_pi_l;
/* 右轮速度 PI 控制器 */
speed_pi_t speed_pi_r;

/* 函数：速度 PI 控制器内部参数初始化和状态标志位置 0
   输入：pi - speed_pi_l（左轮）/ speed_pi_r（右轮）
        motor_id - 电机编号（MOTOR_A / MOTOR_B）
        kp - 比例增益，ki - 积分增益，fil_weight - 滤波权重 */
void init_speed_pi(speed_pi_t *pi, uint8_t motor_id, float kp, float ki, float fil_weight)
{
    pi->kp = kp;
    pi->ki = ki;
    pi->motor_id = motor_id;

    pi->last_error = 0.0f;
    pi->integral = 0.0f;

    pi->fil_weight = fil_weight;
    pi->fil_speed = 0.0f;

    pi->output = 0.0f;

    pi->speed_fil_flag = 0;
}

/* 函数：增量式速度 PI 更新计算 */
float update_speed_pi(speed_pi_t *pi, float target_speed, float actual_speed)
{
    // 1. 一阶低通滤波
    if (pi->speed_fil_flag == 0)
    {
        pi->speed_fil_flag = 1;
        /* 首次直接取实测值，使速度响应更快 */
        pi->fil_speed = actual_speed;
    }
    else
    {
        pi->fil_speed = (1.0f - pi->fil_weight) * pi->fil_speed + pi->fil_weight * actual_speed;
    }

    // 2. 计算误差
    float error = target_speed - pi->fil_speed;

    // 3. 计算 P 项增量：kp * (本次误差 - 上次误差)
    float delta_p = pi->kp * (error - pi->last_error);

    // 更新误差值
    pi->last_error = error;

    // 4. 计算 I 项积分量：上一次的积分量 + ki * 本次误差
    float last_integral = pi->integral;
    pi->integral = last_integral + pi->ki * error;

    // 5. 积分限幅判断，防止一直累计
    if (pi->integral > SPEED_I_UPLIMIT)
    {
        pi->integral = SPEED_I_UPLIMIT;
    }
    else if (pi->integral < SPEED_I_LOWLIMIT)
    {
        pi->integral = SPEED_I_LOWLIMIT;
    }

    // 6. 计算 I 项增量：现在积分量 - 上一次积分量
    float delta_i = pi->integral - last_integral;

    // 7. 输出 PWM 占空比：上一次的输出 + P 项增量 + I 项增量
    float last_output = pi->output;
    pi->output = last_output + delta_p + delta_i;

    // 8. 判断输出是否到达上限/下限并抑制 I 项继续饱和，防止后续速度变化后响应过慢
    if ((pi->output > PWM_OUTPUT_UPLIMIT && delta_i > 0.0f) ||
        (pi->output < PWM_OUTPUT_LOWLIMIT && delta_i < 0.0f))
    {
        pi->integral = last_integral;
        delta_i = 0.0f;
        /* 超过后重新计算输出值：上一次的输出值 + P 项增量 */
        pi->output = last_output + delta_p;
    }

    // 9. 判断输出值是否超过限定范围
    if (pi->output > PWM_OUTPUT_UPLIMIT)
    {
        pi->output = PWM_OUTPUT_UPLIMIT;
    }
    else if (pi->output < PWM_OUTPUT_LOWLIMIT)
    {
        pi->output = PWM_OUTPUT_LOWLIMIT;
    }

    return pi->output;
}

/* 函数：重置 PI 控制器里的状态参数和标志位（不清除 kp、ki、fil_weight）
   输入：pi - speed_pi_l（左轮）/ speed_pi_r（右轮） */
void reset_speed_pi(speed_pi_t *pi)
{
    pi->last_error = 0.0f;
    pi->integral = 0.0f;
    pi->fil_speed = 0.0f;
    pi->output = 0.0f;
    pi->speed_fil_flag = 0;
}
