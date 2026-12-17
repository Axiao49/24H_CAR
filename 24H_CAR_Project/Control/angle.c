#include "angle.h"
#include "mpu6050.h"
#include "motor.h"
#include "params.h"
#include "encoder.h"
#include "gray.h"
#include "bee.h"
#include "stdlib.h"
#include "math.h"
#include "pid.h"

/* Z 轴角速度零偏（原始 LSB，带符号：可能为 + 也可能为 -） */
static float gyro_z_bias = 0.0f;

/* Z 轴累计航向角（单位：度，+ 逆时针 / - 顺时针） */
static float angle_z = 0.0f;


// MPU6050 一阶低通滤波权重 α（0~1）：小则平滑，大则跟随变化快
#define MPU_FILTER_WEIGHT 0.3f

/*函数：MPU6050 绕 Z 轴角速度去零偏校准（保持静止时调用）*/
/*返回：零偏值，原始 LSB，带符号*/
float GyroZ_Bias_Calibrate(uint16_t sample_count)
{
    int32_t sum = 0;
    uint16_t i;

    if(sample_count == 0)
    {
        sample_count = 1;                 //防止除 0
    }

    for(i = 0; i < sample_count; i++)
    {
        MPU_RawData();
        sum += (int32_t)Mpu_Data.Gyro_Z;  //原始值带符号，直接累加
        HAL_Delay(ANGLE_Z_PERIOD_MS);
    }

    gyro_z_bias = (float)sum / (float)sample_count;
    return gyro_z_bias;
}

/*函数：读取当前零偏值*/
float GyroZ_Bias_Get(void)
{
    return gyro_z_bias;
}

/* Z 轴滤波状态 */
static float gyro_z_fil = 0.0f;
static uint8_t gyro_z_fil_init = 0;

/*函数：MPU6050 绕 Z 轴角速度一阶低通滤波*/
/*输入：raw - 当前 Z 轴角速度原始值（带符号），输出：滤波后的 Z 轴角速度*/
float Gyro_Z_Filter(float raw)
{
    if(gyro_z_fil_init == 0)
    {
        gyro_z_fil_init = 1;
        gyro_z_fil = raw;          /* 第一次直接取实测值，避免从 0 开始过慢 */
    }
    else
    {
        /* 一阶低通：fil = (1-α)*旧值 + α*新值，α 越小越平滑 */
        gyro_z_fil = (1.0f - MPU_FILTER_WEIGHT) * gyro_z_fil + MPU_FILTER_WEIGHT * raw;
    }
    return gyro_z_fil;
}


/*函数：积分航向角*/
 float GyroZ_Integrate(float gyro_z_fil, float gyro_z_bias)
{
    float gyro_z_dps;//滤波且去零偏后的角速度
    gyro_z_dps = (gyro_z_fil - gyro_z_bias) / GYRO_Z_SENSITIVITY;
    angle_z += gyro_z_dps * ANGLE_Z_DT_S;   // 10ms,正负随角速度自然保留

    return angle_z;
}


/*函数：清除滤波状态（重新开始前调用）*/
void GyroZ_Filter_Clear(void)
{
    gyro_z_fil = 0.0f;
    gyro_z_fil_init = 0;
}

/*清零累计航向角*/
void Angle_Z_Clear(void)
{
    angle_z = 0.0f;
}

/*读取累计航向角（单位：度）*/
float Angle_Z_Get(void)
{
    return angle_z;
}


