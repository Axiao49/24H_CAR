#ifndef _CONTROL_ANGLE_H_
#define _CONTROL_ANGLE_H_

#include "main.h"

/* MPU6050 陀螺仪量程 ±500°/s（GYRO_CONFIG=0x08），灵敏度 65.5 LSB/(°/s) */
#define GYRO_Z_SENSITIVITY  65.5f

/* Z 轴角度积分周期：5ms */
#define ANGLE_Z_PERIOD_MS   5
#define ANGLE_Z_DT_S        (ANGLE_Z_PERIOD_MS / 1000.0f)
#define SAMPLE_COUNT 1000 //采样次数


float GyroZ_Bias_Calibrate(uint16_t sample_count);


float GyroZ_Bias_Get(void);


void Angle_Z_Clear(void);


float Angle_Z_Get(void);


void Task_1(void);

#endif
