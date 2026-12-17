#ifndef _CONTROL_ANGLE_H_
#define _CONTROL_ANGLE_H_

#include "main.h"

/* MPU6050 陀螺仪量程 ±500°/s（GYRO_CONFIG=0x08），灵敏度 65.5 LSB/(°/s) */
#define GYRO_Z_SENSITIVITY  65.5f

/* Z 轴角度积分周期：10ms */
#define ANGLE_Z_PERIOD_MS   10
#define ANGLE_Z_DT_S        (ANGLE_Z_PERIOD_MS / 1000.0f)
#define SAMPLE_COUNT 1000 //采样次数


float GyroZ_Bias_Calibrate(uint16_t sample_count);


float GyroZ_Bias_Get(void);


float Gyro_Z_Filter(float raw);


void GyroZ_Filter_Clear(void);


/*按滤波后的 Z 轴角速度积分航向角，返回累计角度（度）*/
float GyroZ_Integrate(float gyro_z_fil, float gyro_z_bias);


void Angle_Z_Clear(void);


float Angle_Z_Get(void);

#endif
