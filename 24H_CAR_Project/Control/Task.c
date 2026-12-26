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
        straight_init = 1,  // 直道初始化清零标志
        distance_init = 1,  // 里程初始化标志
        task_4_cnt = 0,    // 任务四计圈
        lower_speed_flag = 0;// 降速标志，X圈直线走到120cm后要降速
float   angle_z;            // 航向角积分

//圆弧状态 arc_flag/arc_finish/arc_lost_cnt/turn_flag 定义于 line_follow.c，

//函数：根据任务号调度任务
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

/* 函数：复位一圈以内的任务/圆弧状态（不清任务四的圈数计数 task_4_cnt）
  Task_4 每跑完一圈后调用，用于开始下一圈*/
static void Task_Lap_Reset(void)
{
    straight_flag = 1;
    straight_init = 1;
    distance_init = 1;

    Line_Follow_Reset();   // 复位圆弧状态 arc_flag,finish,lost_cnt,turn_flag_ing,X_turn_cnt

    Encoder_Data_Clear();
    GyroZ_Filter_Clear();
    Speed_PI_Reset(&Speed_PI_L);
    Speed_PI_Reset(&Speed_PI_R);
}

// 函数：复位所有任务状态，使任务可以重复下发执行，在 uart.c 收到 T1~T4 指令时调用
void Task_Reset(void)
{
    task_4_cnt = 0;        // 任务四圈数从 0 开始
    Task_Lap_Reset();
    Angle_Z_Clear();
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
        corr = ANGLE_KP * (angle_z - ANGLE_DEADZONE * (angle_z > 0 ? 1.0f : -1.0f)); //根据偏差方向减去死区，避免边界跳变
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
    if(( dist_l > STOP_DIST_NEAR_TASK_1  && dist_r > STOP_DIST_NEAR_TASK_1 && Gray_Data_Get() )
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
    // 任务结束守卫：两段弧已跑完（arc_finish>=2）强制停车,退出任务
    if(arc_finish >= 2)
    {
        Car_Stop();
        Task_x = 0;
        return;
    }
    gray = Gray_Data_Get();
    angle_z = Angle_Z_Get();   // 只读主循环积分好的航向角，不重复积分

    // 第一次出弧后的右转调整：原地缓慢右转，直到积分航向角降到 TURN_ADJUST_ANGLE(-175°)
    // 角度在函数开头全程积分，这里直接判 angle_z，含return,期间独占控制,不走直道
    if(turn_flag_ing)
    {
        if(angle_z <= TASK_1_TURN_ADJUST_ANGLE)// 右调是负角，所以是 <
        {
            //调整到位：停车 → 清编码器,航向角积分,滤波-> 切回直道
            Car_Stop();
            Encoder_Data_Clear();
            Angle_Z_Clear();
            GyroZ_Filter_Clear();
            angle_z = 0.0f;
            arc_lost_cnt = 0;   //清丢线计数，避免第二段弯道用残留值误判出弧
            turn_flag_ing = 0;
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

    // Task_1 到达终点会令 Task_x = 0，任务号要回到 2，并切入弯道
    if(Task_x == 0)
    {
        Task_x = 2;
        straight_flag = 0;
        
        if(gray!=0)
        {
            arc_lost_cnt = 0;
            arc_flag = 1;
        }
    }
    // 直道已结束、找不到线没进弧、也不在出弧调整，自主寻线
    if(!straight_flag && !arc_flag && !turn_flag_ing)
    {
        if(gray != 0)
        {
        arc_lost_cnt = 0;
        arc_flag = 1;
        }
        else
        {
        // 缓慢前进左调找线
        Motor_SetPwm(MOTORA,  TURN_ADJUST_PWM);
        Motor_SetPwm(MOTORB, TURN_ADJUST_PWM - 10.0f );
        }
    return;
    }
    
    // 整个圆弧循迹已封装到line_follow.c（Task_2 模式：丢线先右调再左调）
    if(arc_flag)
    {
        Line_Follow_Arc(gray, angle_z, LINE_ARC_MODE_TASK2);
    }
}

void Task_3(void) // 实测X圈转角：A点起步右调车身：积分到-30°左右，A-C-B: B点处应积分到 +210°左右
{
     /* 首先要全程积分航向角，丢线要用丢线帧连续判断
        起点当 cnt = 0 时，向右调整角度直至达到 宏 TASK_3_TURN_ADJUST_ANGLE_A  -32°，记一次 X_TURN_CNT
        启动直线，与task_1相似，但距离 STOP_DIST_FAR_TASK_3 判断要延长，角度以 TASK_3_TURN_ADJUST_ANGLE_A 为基准
        结合里程环保持直线，直至距离达标且识别到黑线Gray_Data_Get(),到达 C
        启动弧线循迹到B点，直至！Gray_Data_Get() 5次 且积分航向角 fabsf(angle) > ANGLE_JUDGEMENT 155
        cnt 为1时，向左调整角度直至达到 宏 TASK_3_TURN_ADJUST_ANGLE_B  +215°，记一次 X_TURN_CNT
        同上，启动直线，与task_1相似，距离 STOP_DIST_FAR_TASK_3 判断要延长，角度以 TASK_3_TURN_ADJUST_ANGLE_B 为基准
        结合里程环保持直线，直至距离达标且识别到黑线Gray_Data_Get(),到达D
        启动弧线循迹到A点，直至！Gray_Data_Get() 6次 且积分航向角 fabsf(angle) 小于45°
        因为循迹时回不到 0 °左右，停车，cnt = 2 时回到 0 ° (方便Task_4)
     */
    gray = Gray_Data_Get();
    angle_z = Angle_Z_Get();   // 只读主循环积分好的航向角，不重复积分
    
    if(X_turn_cnt == 0)    // A点第一次转角,转向对角的C, 应调至-30°左右
    {
        if(angle_z >TASK_3_TURN_ADJUST_ANGLE_A )
        {
        //原地右转：左轮前进(MOTORA 正)、右轮后退(MOTORB 负) → 顺时针 → angle_z 递减
        Motor_SetPwm(MOTORA,  TURN_ADJUST_PWM);
        Motor_SetPwm(MOTORB, -TURN_ADJUST_PWM);
        return;
        }
        else // 达到就马上停车
        {
            Car_Stop();
            distance_init = 1;
            /*straight_flag = 1; 这行可以不用，因为每圈有RESET*/
            X_turn_cnt ++;
            return;
        }
    }
    
    if(X_turn_cnt == 1 && arc_finish == 1)  // 第一次出弧后在B点调整角,转向对角的D, 应调至+210°左右
    {
        if(angle_z < TASK_3_TURN_ADJUST_ANGLE_B)
        {
         //原地左转：左轮后退(MOTORA 负)、右轮前进(MOTORB 正) → 逆时针 → angle_z 递增
         Motor_SetPwm(MOTORA, -TURN_ADJUST_PWM);
         Motor_SetPwm(MOTORB, TURN_ADJUST_PWM);
         return;
        }
        else // 达到就马上停车
        {
         Car_Stop();
         X_turn_cnt ++;
         distance_init = 1;
         straight_flag = 1;  // 这行必须要 
         return;
        }

    }
    
    /* 一圈结束（第二次出弧后）：把航向转回 0° 附近再停车，回到 A 点姿态
       Task_4 以"arc_finish==2 且角度已在死区内"判断一圈完成 */
    if(arc_finish == 2 && !arc_flag)
    {
        if(angle_z > ANGLE_DEADZONE)        //航向偏正：原地右转使其减小
        {
            Motor_SetPwm(MOTORA,  TURN_ADJUST_PWM);
            Motor_SetPwm(MOTORB, -TURN_ADJUST_PWM);
            return;
        }
        if(angle_z < -ANGLE_DEADZONE)       //航向偏负：原地左转使其增大
        {
            Motor_SetPwm(MOTORA, -TURN_ADJUST_PWM);
            Motor_SetPwm(MOTORB,  TURN_ADJUST_PWM);
            return;
        }
        Car_Stop();                         //已在 0° 附近：停车，本圈结束
        if(Task_x == 3)                     //单独跑 Task_3：一圈结束即退出任务
        {
            Task_x = 0;
        }
        return;
    }

    if(straight_flag == 1 && X_turn_cnt == 1) //第一段直线,直道标志且已完成A点第一次原地转向
    {
     float dist_l, dist_r, dist_diff;
     float speed_l, speed_r, corr, err;
     
     if(distance_init) // 先清一遍里程,起先不降速
     {
        Encoder_Data_Clear();
        distance_init = 0;
        lower_speed_flag = 0;
     }

    /* 里程达到 STOP_DIST_NEAR_TASK_3(110cm左右)：减速更保险，检测到黑线 → 进弧；
       里程达到 STOP_DIST_FAR_TASK_3(120cm左右)：还没检测到黑线判为全丢线 → 原地左调（逆时针）找线，直到发现黑线 */
    dist_l = Encoder_Distance_Get(MOTORA);
    dist_r = Encoder_Distance_Get(MOTORB);
    if(dist_l > STOP_DIST_NEAR_TASK_3 && dist_r > STOP_DIST_NEAR_TASK_3 )
    {
        lower_speed_flag = 1;
        
       if(gray != 0) // 若见线
       {
        bee_flag = 1;
        arc_lost_cnt = 0;   //进入弯道前清丢线计数，避免残留计数导致刚进弧就误判出弧
        arc_flag = 1;
        straight_flag = 0;
        return;
       }
    }

    if(dist_l > STOP_DIST_FAR_TASK_3 && dist_r > STOP_DIST_FAR_TASK_3 )
    {
            // 原地左转,逆时针
            Motor_SetPwm(MOTORA,  LINE_SEARCH_PWM - 10.0f);
            Motor_SetPwm(MOTORB,  LINE_SEARCH_PWM);
            return;
    }
        
    

    // 1.读取主循环已积分好的航向角（积分统一在 main.c 每10ms做，此处只读）
    angle_z = Angle_Z_Get();

    // 2.速度
    speed_l = (float)SPEED_L_INIT;
    speed_r = (float)SPEED_R_INIT;
    if(lower_speed_flag)
    {
    speed_l -= LOWER_SPEED;
    speed_r -= LOWER_SPEED;
    }


    /*3.航向角纠偏：以 TASK_3_TURN_ADJUST_ANGLE_A(-30°)为基准
      err = angle_z - 基准：err>0（航向偏逆时针）→ 左加速、右减速；err<0（偏顺时针）→ 左减速、右加速 */
    err = angle_z - TASK_3_TURN_ADJUST_ANGLE_A;
    if(fabsf(err) > ANGLE_DEADZONE)
    {
        corr = ANGLE_KP * err - ANGLE_DEADZONE * (err > 0.0f ? 1.0f : -1.0f); //根据偏差方向调整符号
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

    // 6.到点已在此块开头统一处理（有线进弧 / 无线原地找线）
   }

   if(straight_flag == 1 && X_turn_cnt == 2) //第二段直线，直道标志且已完成B点第二次原地转向
    {
     float dist_l, dist_r, dist_diff;
     float speed_l, speed_r, corr, err;
     
     if(distance_init) // 先清一遍里程,不到110cm左右时不降速
     {
        Encoder_Data_Clear();
        distance_init = 0;
        lower_speed_flag = 0;
     }

    /* 里程达到 STOP_DIST_NEAR_TASK_3(110cm左右)：减速更保险，检测到黑线 → 进弧；
       里程达到 STOP_DIST_FAR_TASK_3(130cm左右上)：还没检测到黑线判为全丢线 → 原地右调（顺时针）找线，直到发现黑线 */
    dist_l = Encoder_Distance_Get(MOTORA);
    dist_r = Encoder_Distance_Get(MOTORB);
    if(dist_l > STOP_DIST_NEAR_TASK_3 && dist_r > STOP_DIST_NEAR_TASK_3 )
    {
        lower_speed_flag = 1;
        if(gray != 0) // 若见线
        {
        bee_flag = 1;
        arc_lost_cnt = 0;   //进入弯道前清丢线计数，避免残留计数导致刚进弧就误判出弧
        arc_flag = 1;
        straight_flag = 0;
        return;
        }    
        
    }

    if(dist_l > STOP_DIST_FAR_TASK_3 && dist_r > STOP_DIST_FAR_TASK_3 )
    {
            // 原地右转,顺时针
            Motor_SetPwm(MOTORA, LINE_SEARCH_PWM);
            Motor_SetPwm(MOTORB, LINE_SEARCH_PWM - 10.0f);
            return;
    }

    // 1.读取主循环已积分好的航向角（积分统一在 main.c 每10ms做，此处只读）
    angle_z = Angle_Z_Get();

    // 2.速度

    speed_l = (float)SPEED_L_INIT;
    speed_r = (float)SPEED_R_INIT;
    if(lower_speed_flag)
    {
    speed_l -= LOWER_SPEED;
    speed_r -= LOWER_SPEED;
    }

    /*3.航向角纠偏：以 TASK_3_TURN_ADJUST_ANGLE_B(+211°)为基准
      err = angle_z - 基准：err>0（航向偏逆时针）→ 左加速、右减速；err<0（偏顺时针）→ 左减速、右加速 */
    err = angle_z - TASK_3_TURN_ADJUST_ANGLE_B;
    if(fabsf(err) > ANGLE_DEADZONE)
    {
        corr = ANGLE_KP * err - ANGLE_DEADZONE * (err > 0.0f ? 1.0f : -1.0f); //根据偏差方向调整符号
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

    // 6.到点已在此块开头统一处理（有线进弧 / 无线原地找线）
   }

   
   if(arc_flag == 1) // 圆弧状态机：沿用 line_follow.c（按 X_turn_cnt 区分第一/第二段弧）
   {
       // X_turn_cnt==1：C→B 第一段弧（丢线优先左调，fabsf(angle)>ANGLE_JUDGEMENT 出弧）
       // X_turn_cnt==2：D→A 第二段弧（丢线优先右调，fabsf(angle)<ARC_END_ANGLE 出弧）
       Line_Follow_Arc(gray, angle_z, (X_turn_cnt == 1) ? LINE_ARC_MODE_TASK3_ARC1 : LINE_ARC_MODE_TASK3_ARC2);
   }
}

// 任务四：跑 4 圈 Task_3 后停车
// Task_3 每完成一圈（第二次出弧并回正到 0° 附近）后计数
void Task_4(void)
{
    angle_z = Angle_Z_Get();

    //一圈完成：第二次出弧且航向已回到 0° 死区内
    if(arc_finish == 2 && !arc_flag && fabsf(angle_z) <= ANGLE_DEADZONE)
    {
        task_4_cnt ++;
        Car_Stop();
        if(task_4_cnt >= TASK_4_LAPS)
        {
            // 不再额外响：第 4 圈的 A 点已在第二弧出弧处响过，避免同一点连响两次
            Task_x = 0;
            return;
        }
        Task_Lap_Reset();   //准备下一圈（不清 task_4_cnt）
        return;
    }

    Task_3();               //跑一圈（含出弧后的回 0° 调整）
}
