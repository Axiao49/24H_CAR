#include "main.h"
#include "i2c.h"
#include "params.h"
#include "uart.h"
#include "mpu6050.h"
#include "stdio.h"
#include "string.h"
#include "stdlib.h"

uint8_t mpu_data_buffer[14] = {0}; // 接收数据的缓冲区
volatile int8_t mpu_rx_fin = 0;    // DMA 接收完成标志位
mpu_data_t mpu_data = {0};

/* 函数：初始化 MPU6050 */
void init_mpu6050(void)
{
    // 解除休眠模式
    uint8_t data = 0x01;
    HAL_I2C_Mem_Write(&MPU6050_I2C, MPU6050_ADDR, MPU6050_PWR_MGMT_1, 1, &data, 1, 20);
    // 打开低通滤波
    data = 0x03;
    HAL_I2C_Mem_Write(&MPU6050_I2C, MPU6050_ADDR, MPU6050_CONFIG, 1, &data, 1, 20);
    // 采样频率 200Hz，与 TIM2 定时器中断响应频率相同
    data = 0x04;
    HAL_I2C_Mem_Write(&MPU6050_I2C, MPU6050_ADDR, MPU6050_SMPLRT_DIV, 1, &data, 1, 20);
    // 陀螺仪量程 ±500°/s
    data = 0x08;
    HAL_I2C_Mem_Write(&MPU6050_I2C, MPU6050_ADDR, MPU6050_GYRO_CONFIG, 1, &data, 1, 20);
    // 加速度计量程 ±2g
    data = 0x00;
    HAL_I2C_Mem_Write(&MPU6050_I2C, MPU6050_ADDR, MPU6050_ACCEL_CONFIG, 1, &data, 1, 20);
}

/* 函数：TIM2 周期中断回调，触发 MPU6050 DMA 读取（HAL 弱符号回调，保持原名） */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)
    {
        if (mpu_rx_fin == 0)
        {
            HAL_I2C_Mem_Read_DMA(&MPU6050_I2C, MPU6050_ADDR, MPU6050_ACCEL_XOUT_H, 1, mpu_data_buffer, 14);
        }
    }
}

/* 函数：I2C DMA 接收完成回调（HAL 弱符号回调，保持原名） */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c == &MPU6050_I2C)
    {
        mpu_rx_fin = 1;
    }
}

/* 函数：拼接 MPU6050 原始数据 */
void update_mpu_raw_data(void)
{
    if (mpu_rx_fin == 1)
    {
        mpu_data.accel_x = (int16_t)((mpu_data_buffer[0] << 8) | mpu_data_buffer[1]);
        mpu_data.accel_y = (int16_t)((mpu_data_buffer[2] << 8) | mpu_data_buffer[3]);
        mpu_data.accel_z = (int16_t)((mpu_data_buffer[4] << 8) | mpu_data_buffer[5]);
        mpu_data.gyro_x  = (int16_t)((mpu_data_buffer[8] << 8) | mpu_data_buffer[9]);
        mpu_data.gyro_y  = (int16_t)((mpu_data_buffer[10] << 8) | mpu_data_buffer[11]);
        mpu_data.gyro_z  = (int16_t)((mpu_data_buffer[12] << 8) | mpu_data_buffer[13]);

        mpu_rx_fin = 0;
    }
}
