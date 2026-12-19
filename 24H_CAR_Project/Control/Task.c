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
#include "string.h"
uint8_t gray;               // 灰度数据
uint8_t straight_flag = 1,  // 直道标志
        straight_init = 1;  // 直道初始化清零标志
float   angle_z;            // 航向角积分
/* 圆弧状态 arc_flag/arc_finish/arc_lost_cnt/turn_flag 定义于 line_follow.c，
   经 line_follow.h extern 引入，此处不再重复定义 */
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

/* 函数：复位所有任务状态，使任务可以重复下发执行
  在 uart.c 收到 T1~T4 指令时调用；不清这些标志会导致二次下发时任务瞬间结束/状态错乱*/
void Task_Reset(void)
{
    straight_flag = 1;
    straight_init = 1;
    angle_z       = 0.0f;

    Line_Follow_Reset();   // 复位圆弧状态 arc_flag,finish,lost_cnt,turn_flag

    Encoder_Data_Clear();
    Angle_Z_Clear();
    GyroZ_Filter_Clear();
}

/*函数：直线行驶，每 10ms 调用一次*/
/*流程：滤波去偏积分航向角 → 航向/里程纠偏 → 双轮 PI 闭环 → 停车判断*/
void Task_1(void)
{
    float dist_l, dist_r, dist_diff;
    float speed_l, speed_r, corr;

    // 1.读取主循环已积分好的航向角（积分统一在 main.c 每10ms做，此处只读）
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

    // 5.输出电机：目标速度 + 实测速度给 Motor_Set 内部 PI 闭环
    
    Motor_Set(MOTORA, speed_l, Encoder_Speed_Get(MOTORA));
    Motor_Set(MOTORB, speed_r, Encoder_Speed_Get(MOTORB));

    // 6.停车条件：里程达标且检测到黑线，或里程严重超标
    if(((Task_x = 1 || Task_x == 2) && dist_l > STOP_DIST_NEAR && dist_r > STOP_DIST_NEAR && !Gray_Data_Get() )
       || (dist_l > STOP_DIST_FAR_TASK_1 && dist_r > STOP_DIST_FAR_TASK_1))
    {
        Car_Stop();
        bee_flag = 1;
        Task_x = 0;
    }
}



/* 函数：弯道灰度循迹
   流程：直道复用 Task_1 → 直道结束后进入弯道 → 8 路灰度加权求偏差 → 差速循迹 → 全丢黑线结束本次弯道
   灰度数据 Gray_Data_Get() 为 8 位：bit0=D1 … bit7=D8，左~右 1~8 路，白底=0、黑线=1   */
void Task_2(void)
{
    gray = Gray_Data_Get();
    angle_z = Angle_Z_Get();   // 只读主循环积分好的航向角，不重复积分
    if(arc_finish == 2 && Gray_Data_Get() == 0 && arc_lost_cnt >= ARC_LOST_JUDGEMENT)
    // 已走完两次弯道且6帧全丢黑线：任务2结束，停车
    {
        Car_Stop();
        Task_x = 0;
        bee_flag = 1;
        return;
    }

    // 第一次出弧后的右转调整：原地缓慢右转，直到积分航向角降到 TURN_ADJUST_ANGLE(-175°)
    // 角度在函数开头全程积分，这里直接判 angle_z，含return,期间独占控制,不走直道
    if(turn_flag)
    {
        if(angle_z <= TURN_ADJUST_ANGLE)// 右调是负角，所以是 <
        {
            //调整到位：停车 → 清编码器,航向角积分,滤波-> 切回直道
            Car_Stop();
            Encoder_Data_Clear();
            Angle_Z_Clear();
            GyroZ_Filter_Clear();
            angle_z = 0.0f;
            arc_lost_cnt = 0;   //清丢线计数，避免第二段弯道用残留值误判出弧
            turn_flag = 0;
            straight_flag = 1;
            arc_flag = 0;
            straight_init = 1;
        }
        else
        {
            //原地右转：左轮前进(MOTORA 正)、右轮后退(MOTORB 负) → 顺时针 → angle_z 递减
            Motor_SetPwm(MOTORA,  TURN_ADJUST_PWM);
            Motor_SetPwm(MOTORB, -TURN_ADJUST_PWM);
        }
        return;
    }

    //直道段：复用 Task_1 走直线，清零在刚进直道时做一次
    if(straight_flag)
    {
        if(straight_init)
        {
            Encoder_Data_Clear();
            Angle_Z_Clear();
            GyroZ_Filter_Clear();
            straight_init = 0;
        }
        Task_1();
    }

    // Task_1 到达终点会令 Task_x=0，任务号要回到 2，并切入弯道
    if(!Task_x)
    {
        Task_x = 2;
        
        if(gray!=0)
        {
            straight_flag = 0;
            arc_flag = 1;
        }
        else //走完直线确实找不到弧怎么办？
        {

        }
    }

    // 整个圆弧循迹已封装到line_follow.c
    if(arc_flag)
    {
        Line_Follow_Arc(gray, angle_z);
    }
}

void Task_3(void) // 实测X圈转角：A点起步右调车身：积分到-32°，A-C-B: B点处应积分到 +215°
{
    
}

void Task_4(void)
{
}
