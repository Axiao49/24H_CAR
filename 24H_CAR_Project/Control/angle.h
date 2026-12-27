#ifndef CONTROL_ANGLE_H
#define CONTROL_ANGLE_H

#include "main.h"

float calibrate_gyro_z_bias(uint16_t sample_count);
float get_gyro_z_bias(void);
float filter_gyro_z(float raw);
void clear_gyro_z_filter(void);

/* 按滤波后的 Z 轴角速度积分航向角，返回累计角度（度） */
float integrate_gyro_z(float gyro_z_fil, float gyro_z_bias);

void clear_angle_z(void);
float get_angle_z(void);

#endif
