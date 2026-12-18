#ifndef _DEVICE_MOTOR_H_
#define _DEVICE_MOTOR_H_

#include "main.h"

//底层：直接设置占空比（不用 PI）
void Motor_SetPwm(int motor, int speed);
/*带速度 PI：目标速度 + 实测速度 -> PI -> 占空比*/
void Motor_Set(int motor, float target_speed, float actual_speed);
void Motor_Test(void);
void Car_Stop(void);

#endif
