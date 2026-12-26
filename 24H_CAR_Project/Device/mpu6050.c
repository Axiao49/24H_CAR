#include "main.h"
#include "i2c.h"
#include "params.h"
#include "uart.h"
#include "stdio.h"
#include "string.h"
#include "stdlib.h"

uint8_t mpudata_buffer [14]={0};//接收数据的数组
volatile int8_t mpuRe_fin=0;//接收完成标志位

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
MPUD Mpu_Data={0}; 

/*函数：初始化MPU6050*/
void MPU_Init(void)
{

    //解除休眠模式
    uint8_t data=0x01;
    HAL_I2C_Mem_Write(&MPU6050_I2C,MPU6050_ADDR,MPU6050_PWR_MGMT_1,1,&data,1,20);
    //打开低通滤波
    data=0X03;
    HAL_I2C_Mem_Write(&MPU6050_I2C,MPU6050_ADDR,MPU6050_CONFIG,1,&data,1,20);
    //采样频率200Hz，与TIM2定时器中断响应频率相同
    data=0X04;
    HAL_I2C_Mem_Write(&MPU6050_I2C,MPU6050_ADDR,MPU6050_SMPLRT_DIV,1,&data,1,20);
    //陀螺仪量程+-500°/s
    data=0x08;
    HAL_I2C_Mem_Write(&MPU6050_I2C,MPU6050_ADDR,MPU6050_GYRO_CONFIG,1,&data,1,20);
    //加速度计量程+-2g
    data=0x00;
    HAL_I2C_Mem_Write(&MPU6050_I2C,MPU6050_ADDR,MPU6050_ACCEL_CONFIG,1,&data,1,20);

}



/*函数：中断触发数据读取*/
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if(htim->Instance == TIM2)
    {
        if(mpuRe_fin==0)
        {
            HAL_I2C_Mem_Read_DMA(&MPU6050_I2C,MPU6050_ADDR,MPU6050_ACCEL_XOUT_H,1,mpudata_buffer,14);
        }

    }

}

/*函数：DAM接收完成*/
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{

    if(hi2c==&MPU6050_I2C)
    {
        mpuRe_fin=1;
    }

}

/*函数：拼接数据*/
void MPU_RawData(void)
{

    if(mpuRe_fin==1)
    {
        Mpu_Data.Accel_X=(int16_t)(mpudata_buffer [0]<<8 )| mpudata_buffer [1];
        Mpu_Data.Accel_Y=(int16_t)(mpudata_buffer [2]<<8 )| mpudata_buffer [3];
        Mpu_Data.Accel_Z=(int16_t)(mpudata_buffer [4]<<8 )| mpudata_buffer [5];
        Mpu_Data.Gyro_X=(int16_t)(mpudata_buffer [8]<<8 )| mpudata_buffer [9];
        Mpu_Data.Gyro_Y=(int16_t)(mpudata_buffer [10]<<8 )| mpudata_buffer [11];
        Mpu_Data.Gyro_Z=(int16_t)(mpudata_buffer [12]<<8 )| mpudata_buffer [13];

        mpuRe_fin=0;
        
    }

    
}



