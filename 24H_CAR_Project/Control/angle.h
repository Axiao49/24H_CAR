#ifndef _CONTROL_ANGLE_H_
#define _CONTROL_ANGLE_H_

#include "main.h"

float GyroZ_Bias_Calibrate(uint16_t sample_count);


float GyroZ_Bias_Get(void);


float Gyro_Z_Filter(float raw);


void GyroZ_Filter_Clear(void);


/*按滤波后的 Z 轴角速度积分航向角，返回累计角度（度）*/
float GyroZ_Integrate(float gyro_z_fil, float gyro_z_bias);


void Angle_Z_Clear(void);


float Angle_Z_Get(void);

#endif
