#include "task.h"
#include "angle.h"
#include "mpu6050.h"
#include "pid.h"
#include "motor.h"
#include "params.h"
#include "encoder.h"
#include "gray.h"
#include "bee.h"
#include "math.h"
#include "line_follow.h"

/* 直线纠偏参数 */
#define ANGLE_DEADZONE   1.0f     /* 航向角纠偏死区，单位：度 */
#define ANGLE_KP         2.2f     /* 航向角纠偏系数 */
#define DIST_DEADZONE    2.0f     /* 左右轮里程差纠偏死区，单位：cm */
#define DIST_KP          1.7f     /* 里程差纠偏系数 */

/*函数：根据任务号调度对应任务*/
/*输入：task - 当前任务号（1~4）*/
void Switch_Task(uint8_t task)
{
    switch(task)
    {
       case 1: Task_1(); break;
       case 2: Task_2(); break;
       case 3: Task_3(); break;
       case 4: Task_4(); break;
       default: break;
    }
}

/*函数：直线行驶，每 10ms 调用一次*/
/*流程：滤波去偏积分航向角 → 航向/里程纠偏 → 双轮 PI 闭环 → 停车判断*/
void Task_1(void)
{
    float dist_l, dist_r, dist_diff;
    float speed_l, speed_r, corr;
    float angle_z;
    float pwm;

    // 1.获取滤波且去零偏后的角速度，积分航向角
    GyroZ_Integrate(Gyro_Z_Filter((float)Mpu_Data.Gyro_Z), GyroZ_Bias_Get());
    angle_z = Angle_Z_Get();

    // 2.速度
    speed_l = (float)SPEED_L_INIT;
    speed_r = (float)SPEED_R_INIT;

    /*3.航向角纠偏:
      angle_z>死区 正值（逆时针偏）→ 左加速、右减速  负值（顺时针偏）→ 左减速、右加速 */
    if(fabsf(angle_z) > ANGLE_DEADZONE)//注意浮点数要用fabsf
    {
        corr = ANGLE_KP * angle_z-ANGLE_DEADZONE * (angle_z > 0 ? 1.0f : -1.0f); //根据偏差方向调整符号
        speed_l += corr;
        speed_r -= corr;
    }

    /*4.里程差纠偏：两轮里程均为正值（编码器取绝对值累计）
           dist_diff > 0（左轮走得多）→ 左减速、右加速
           dist_diff < 0（右轮走得多）→ 左加速、右减速 */
    dist_l = Encoder_Distance_Get(MOTORA);
    dist_r = Encoder_Distance_Get(MOTORB);
    dist_diff = dist_l - dist_r;

    if(fabsf(dist_diff) >= DIST_DEADZONE)
    {
        corr = DIST_KP * dist_diff;
        speed_l -= corr;
        speed_r += corr;
    }

    // 5.输出电机：左/右轮各自速度 PI 闭环
    pwm = Speed_PI_Update(&Speed_PI_L, speed_l, Encoder_Speed_Get(MOTORA));
    Motor_Set(MOTORA, (int)(pwm));
    pwm = Speed_PI_Update(&Speed_PI_R, speed_r, Encoder_Speed_Get(MOTORB));
    Motor_Set(MOTORB, (int)(pwm));

    // 6.停车条件：里程达标且检测到黑线，或里程严重超标
    if((dist_l > 90.0f && dist_r > 90.0f && Gray_Data_Get() != 0)
       || (dist_l > 110.0f && dist_r > 110.0f))
    {
        Motor_Set(MOTORA, 0);
        Motor_Set(MOTORB, 0);
        Speed_PI_Reset(&Speed_PI_L);
        Speed_PI_Reset(&Speed_PI_R);
        bee_flag = 1;
        Task_x = 0;
    }
}


void Task_2(void)
{
}

void Task_3(void)
{
}

void Task_4(void)
{
}
