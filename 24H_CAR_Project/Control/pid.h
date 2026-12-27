#ifndef CONTROL_PID_H
#define CONTROL_PID_H

#include "main.h"

typedef struct
{
    float kp;
    float ki;

    // 上一次的误差
    float last_error;

    // 误差累计值
    float integral;

    // 滤波权重
    float fil_weight;

    // 滤波后的速度
    float fil_speed;

    // 最终输出值，是 PWM 占空比而非速度
    float output;

    // 判断是否是第一次获取实际值
    uint8_t speed_fil_flag;
    uint8_t motor_id;
} speed_pi_t;

extern speed_pi_t speed_pi_l;
extern speed_pi_t speed_pi_r;

void init_speed_pi(speed_pi_t *pi, uint8_t motor_id, float kp, float ki, float fil_weight);
float update_speed_pi(speed_pi_t *pi, float target_speed, float actual_speed);
void reset_speed_pi(speed_pi_t *pi);

#endif
