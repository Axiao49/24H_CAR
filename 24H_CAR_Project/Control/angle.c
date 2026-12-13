#include "angle.h"
#include "mpu6050.h"
#include "motor.h"
#include "params.h"
#include "encoder.h"
#include "gray.h"
#include "bee.h"
#include <stdlib.h>
#include <math.h>

/* Z 轴角速度零偏（原始 LSB，带符号：可能为 + 也可能为 -） */
static float gyro_z_bias = 0.0f;

/* Z 轴累计航向角（单位：度，+ 逆时针 / - 顺时针） */
static float angle_z = 0.0f;

/* Task_1 调度时基 */
static uint32_t task_1_tick = 0;

/* 直线纠偏参数 */
#define ANGLE_DEADZONE   2.0f     /* 航向角纠偏死区，单位：度 */
#define ANGLE_KP         2.0f     /* 航向角纠偏系数 */
#define DIST_DEADZONE    2.0f     /* 左右轮里程差纠偏死区，单位：cm */
#define DIST_KP          1.5f     /* 里程差纠偏系数 */
#define MOTOR_SPEED_MAX  100      /* 电机速度上限（Motor_Set 亦会限幅） */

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

/*直线行驶，每 5ms 执行一次*/
void Task_1(void)
{
    float gyro_z_dps;
    float dist_l, dist_r, dist_diff;
    int speed_l, speed_r, corr;
    uint32_t now = HAL_GetTick();

    /* 5ms 调度*/
    if(now - task_1_tick < ANGLE_Z_PERIOD_MS)
    {
        return;
    }
    task_1_tick = now;

    //1.刷新 MPU 数据,积分航向角
    MPU_RawData();
    gyro_z_dps = ((float)Mpu_Data.Gyro_Z - gyro_z_bias) / GYRO_Z_SENSITIVITY;
    angle_z += gyro_z_dps * ANGLE_Z_DT_S;   //正负随角速度自然保留

    //2.速度（用 int，避免下溢)
    speed_l = SPEED_L_INIT;
    speed_r = SPEED_R_INIT;

    // 3.航向角纠偏：正负两个方向对称处理
           angle_z > 0（逆时针偏航）→ 左轮加速、右轮减速 → 顺时针回正
           angle_z < 0（顺时针偏航）→ 左轮减速、右轮加速 → 逆时针回正 */
    if(fabsf(angle_z) > ANGLE_DEADZONE)//注意浮点数要用fabsf
    {
        corr = (int)(ANGLE_KP * angle_z); 
        speed_l += corr;
        speed_r -= corr;
    }

    // 4.里程差纠偏：两轮里程均为正值（编码器取绝对值累计）
           dist_diff > 0（左轮走得多）→ 左减速、右加速 */
    dist_l = Encoder_Distance_Get(MOTORA);
    dist_r = Encoder_Distance_Get(MOTORB);
    dist_diff = dist_l - dist_r;
    if(fabsf(dist_diff) >= DIST_DEADZONE)
    {
        corr = (int)(DIST_KP * dist_diff);
        speed_l -= corr;
        speed_r += corr;
    }

    // 5.限幅100保护
    if(speed_l > MOTOR_SPEED_MAX)  speed_l = MOTOR_SPEED_MAX;
    if(speed_l < -MOTOR_SPEED_MAX) speed_l = -MOTOR_SPEED_MAX;
    if(speed_r > MOTOR_SPEED_MAX)  speed_r = MOTOR_SPEED_MAX;
    if(speed_r < -MOTOR_SPEED_MAX) speed_r = -MOTOR_SPEED_MAX;

    // 6.输出电机
    Motor_Set(MOTORA, speed_l);
    Motor_Set(MOTORB, speed_r);

    //7.停车条件：里程达标且检测到黑线，或里程严重超标 
    if((dist_l > 80.0f && dist_r > 80.0f && Gray_Data_Get() != 0)
       || (dist_l > 105.0f && dist_r > 105.0f))
    {
        Motor_Set(MOTORA, 0);
        Motor_Set(MOTORB, 0);
        bee_flag = 1;
        Task_x = 0;
    }
}
