#include "line_follow.h"
#include "params.h"
#include "motor.h"
#include "encoder.h"
#include "bee.h"
#include "math.h"

// 圆弧循迹状态变量
uint8_t arc_flag     = 0;     // 弯道标志：1=圆弧循迹中
uint8_t arc_finish   = 0;     // 已完成弯道数
uint8_t arc_lost_cnt = 0;     // 连续全丢黑线帧数
uint8_t turn_flag_ing   = 0;  // 第一次出弧后右转调整标志：1 = 调整中
uint8_t X_turn_cnt = 0;       // X形转角计数

static float last_deviation = 0.0f; // 实时更新上次的偏差，在丢线时使用，让小车按有可信度的偏差调整寻线
static uint8_t  line_search_phase = 0; // 严重丢线找线状态：0=未找线 1=原地右调 2=原地左调
static uint16_t  line_search_cnt = 0;   // 右调已持续的帧数，到 LINE_SEARCH_RIGHT_FRAMES 后改左调

/*复位圆弧状态：下发任务指令 / Task_Reset 时调用，保证任务可重复执行*/
void Line_Follow_Reset(void)
{
    arc_flag     = 0;
    arc_finish   = 0;
    arc_lost_cnt = 0;
    turn_flag_ing    = 0;
    X_turn_cnt = 0;
    line_search_phase = 0;
    line_search_cnt = 0;
    last_deviation = 0.0f;
}

// 寻线偏差计算函数：1则使用偏差，0则不采用
uint8_t Line_Follow_Deviation_Get(uint8_t gray, float *deviation)
{
    /* 各路权重：D1~D8 = LINE_DEV_D1~D8 */
    const float weight[8] =
    {
        LINE_DEV_D1, LINE_DEV_D2, LINE_DEV_D3, LINE_DEV_D4,
        LINE_DEV_D5, LINE_DEV_D6, LINE_DEV_D7, LINE_DEV_D8
    };
    float sum = 0.0f;
    uint8_t count = 0; // 计数几路压线,用来求加权平均

    // 各路加权求和：压黑线数据加权计入偏差
    for(uint8_t i = 0; i < 8; i++)
    {
        if(gray & (0x01u << i))
        {
            sum += weight[i];
            count ++;
        }
    }
    if(!count) return 0; // 没有检测到线，直接不算,返回失败值
    *deviation = sum / count;
    last_deviation = *deviation;
    return 1;
}

/*函数：整个圆弧循迹
  输入：gray  - 8位灰度，bit0=D1(最左) … bit7=D8(最右)，白底=0、黑线=1
        angle - 当前积分航向角(度)
        mode  - LINE_ARC_MODE_TASK2 / TASK3_ARC1(优先左调) / TASK3_ARC2(优先右调)
        流程：8路灰度加权求偏差 → 差速 → 双轮PI闭环 → 连续丢线判出弧 → 状态切换
        严重丢线（靠上次偏差修不回来）→ 按模式优先方向原地转找线，找不到再反向

  偏差符号：deviation<0 黑线偏左 → 左轮减速、右轮加速（左转）
           deviation>0 黑线偏右 → 左轮加速、右轮减速（右转）
  权重看 params.h：左侧为负、右侧为正 */
void Line_Follow_Arc(uint8_t gray, float angle, uint8_t mode)
{
    float deviation = 0.0f;   // 本周期偏差：全丢线时沿用上次偏差
    float speed_l, speed_r;
    uint8_t line_ok;
    uint8_t prefer_left;      // 严重丢线转向优先级：1=先左调，0=先右调
    uint8_t arc_angle_ok;     // 出弧角度判据是否满足

    // 8路加权求偏差；返回 1 正常压线，返回 0 表示全丢线
    line_ok = Line_Follow_Deviation_Get(gray, &deviation);
    if(line_ok)
    {
        arc_lost_cnt = 0;          // 重新压线：清丢线计数与找线状态
        line_search_phase = 0;
        line_search_cnt = 0;
        last_deviation = deviation;
    }
    else // 丢线计数，但不一定连续丢
    {
        arc_lost_cnt++;            // 连续丢线帧数
        deviation = last_deviation; // 轻微丢线：沿用上次偏差继续跑
    }

    // 找线优先方向：Task_3 第一段弧先左调(比较特殊)；其余Task_2、Task_3 第二段弧都先右调
    prefer_left = (mode == LINE_ARC_MODE_TASK3_ARC1) ? 1 : 0;

    // 出弧角度判据：X圈第二段弧用 fabsf(angle)<ARC_END_ANGLE(40左右)(比较特殊)
    // 其余用 fabsf(angle)>ANGLE_JUDGEMENT(150左右),注意 Task_2 后半圈重置过角度
    if(mode == LINE_ARC_MODE_TASK3_ARC2)
    {
        arc_angle_ok = (fabsf(angle) < ARC_END_ANGLE) ? 1 : 0;
    }
    else
    {
        arc_angle_ok = (fabsf(angle) > ANGLE_JUDGEMENT) ? 1 : 0;
    }

    // 1.出弧判定：丢线够久且航向角已满足本段判据 → 本段圆弧结束
    // 正在找线（line_search_phase!=0）时不判出弧，避免找线转动时达到了角度判据，误判出弧
    if(!line_ok && line_search_phase == 0
       && arc_lost_cnt >= ARC_LOST_JUDGEMENT && arc_angle_ok)
    {
        arc_finish++;
        arc_flag = 0;
        arc_lost_cnt = 0;
        line_search_phase = 0;
        line_search_cnt = 0;
        bee_flag = 1;

        if(mode == LINE_ARC_MODE_TASK2)
        {
            if(arc_finish == 1)
            {
                // Task_2 第一次出弧：不直接进直道，先原地右转调整车身到 -178°左右
                // 航向角不清零（Task_2 开头全程积分，从当前值继续减到目标）
                turn_flag_ing = 1;
                Car_Stop();
            }
            else if(arc_finish == 2)
            {
                // Task_2 第二次出弧：停车结束
                Car_Stop();
                Task_x = 0;
            }
        }
        else
        {
            // Task_3：只停车退出弧状态，由 Task_3 按 arc_finish 接管
            // arc_finish==1 → B 点左调；arc_finish==2 → 回 0° 收尾 / Task_4 计圈
            Car_Stop();
        }
        return;
    }

    // 2.严重丢线（靠上次偏差也修不回来了）：原地找线
    //    先按优先方向转 LINE_SEARCH_RIGHT_FRAMES 帧，仍找不到再反向，直到重新压线
    if(!line_ok && arc_lost_cnt >= LINE_LOST_STOP_JUDGEMENT)
    {
        if(line_search_phase == 0)
        {
            line_search_phase = 1;   // 启动自主找线：先按优先方向
            line_search_cnt = 0;
        }

        if(line_search_phase == 1 )
        {
            if(prefer_left)
            {
                // 原地左转（逆时针）：左轮后退(MOTORA 负)、右轮前进(MOTORB 正)
                Motor_SetPwm(MOTORA, -LINE_SEARCH_PWM);
                Motor_SetPwm(MOTORB,  LINE_SEARCH_PWM);
            }
            else
            {
                // 原地右转（顺时针）：左轮前进(MOTORA 正)、右轮后退(MOTORB 负)
                Motor_SetPwm(MOTORA,  LINE_SEARCH_PWM);
                Motor_SetPwm(MOTORB, -LINE_SEARCH_PWM);
            }
            line_search_cnt ++;
            if(line_search_cnt >= LINE_SEARCH_RIGHT_FRAMES)
            {
                line_search_phase = 2;   // 优先方向没找到线 → 改为反向
            }
        }
        else
        {
            if(prefer_left)
            {
                // 优先是左、这里反向：原地右转
                Motor_SetPwm(MOTORA,  LINE_SEARCH_PWM);
                Motor_SetPwm(MOTORB, -LINE_SEARCH_PWM);
            }
            else
            {
                // 优先是右、这里反向：原地左转
                Motor_SetPwm(MOTORA, -LINE_SEARCH_PWM);
                Motor_SetPwm(MOTORB,  LINE_SEARCH_PWM);
            }
        }
        return;
    }

    // 3.正常循线 / 轻微丢线：按上次偏差调速，灵敏度由 LINE_DEV_KP 决定，交给 Motor_Set 闭环
    speed_l = LINE_SPEED_L + LINE_DEV_KP * deviation;
    speed_r = LINE_SPEED_R - LINE_DEV_KP * deviation;
    Motor_Set(MOTORA, speed_l, Encoder_Speed_Get(MOTORA));
    Motor_Set(MOTORB, speed_r, Encoder_Speed_Get(MOTORB));
}
