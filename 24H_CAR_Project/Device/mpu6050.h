#ifndef _DEVICE_MPU6050_H_
#define _DEVICE_MPU6050_H_

#include "main.h"

typedef struct 
{
    int16_t Accel_X;
    int16_t Accel_Y;
    int16_t Accel_Z;
    int16_t temp;
    int16_t Gyro_X;
    int16_t Gyro_Y;
    int16_t Gyro_Z;
}MPUD;

extern MPUD Mpu_Data;

void MPU_Init(void);
void MPU_RawData(void);

#endif
