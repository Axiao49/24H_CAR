#ifndef DEVICE_MPU6050_H
#define DEVICE_MPU6050_H

#include "main.h"

typedef struct
{
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t temp;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} mpu_data_t;

extern mpu_data_t mpu_data;

void init_mpu6050(void);
void update_mpu_raw_data(void);

#endif
