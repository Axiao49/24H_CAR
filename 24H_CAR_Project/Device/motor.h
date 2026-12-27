#ifndef DEVICE_MOTOR_H
#define DEVICE_MOTOR_H

#include "main.h"

/* 底层：直接设置占空比（不走 PI） */
void set_motor_pwm(int motor, int speed);
/* 带速度 PI：目标速度 + 实测速度 -> PI -> 占空比 */
void set_motor_speed(int motor, float target_speed, float actual_speed);
void test_motor(void);
void stop_car(void);

#endif
