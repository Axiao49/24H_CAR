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
/*复位圆弧状态：下发任务指令 / Task_Reset 时调用，保证任务可重复执行*/
void Line_Follow_Reset(void)
{
    arc_flag     = 0;
    arc_finish   = 0;
    arc_lost_cnt = 0;
    turn_flag_ing    = 0;
    X_turn_cnt = 0;
}

/*函数：整个圆弧循迹
  流程：8路灰度加权求偏差 → 差速 → 双轮PI闭环 → 连续丢线判出弧 → 状态切换
  灰度 8 位：bit0=D1(最左) … bit7=D8(最右)，白底=0、黑线=1

  偏差符号：deviation<0 黑线偏左 → 左轮减速、右轮加速（左转）
            deviation>0 黑线偏右 → 左轮加速、右轮减速（右转）
  权重看 params.h：左侧为负、右侧为正
  前面考虑过让右侧(5~8)权重更大，使小车尽量向跑道内侧修正，现有陀螺仪修正感觉良好 */
void Line_Follow_Arc(uint8_t gray, float angle)
{
    float deviation = 0.0f;
    float speed_l, speed_r;

    /* 各路权重：D1~D8 = LINE_DEV_D1~D8 */
    const float weight[8] =
    {
        LINE_DEV_D1, LINE_DEV_D2, LINE_DEV_D3, LINE_DEV_D4,
        LINE_DEV_D5, LINE_DEV_D6, LINE_DEV_D7, LINE_DEV_D8
    };

    // 各路加权求和：压黑线数据加权计入偏差
    for(uint8_t i = 0; i < 8; i++)
    {
        if(gray & (0x01u << i))
        {
            deviation += weight[i];
        }
    }

    /* 全程 float 计算，灵敏度由 LINE_DEV_KP 决定，最后交给 Motor_Set 闭环 */
    speed_l = LINE_SPEED_L + LINE_DEV_KP * deviation;
    speed_r = LINE_SPEED_R - LINE_DEV_KP * deviation;
    Motor_Set(MOTORA, speed_l, Encoder_Speed_Get(MOTORA));
    Motor_Set(MOTORB, speed_r, Encoder_Speed_Get(MOTORB));

    // 全丢黑线：逐帧计数
    if(!gray)
    {
        arc_lost_cnt++;
        if(arc_lost_cnt >= ARC_LOST_JUDGEMENT && fabsf(angle) > ANGLE_JUDGEMENT)
        {
            arc_finish++;
            arc_flag = 0;
            bee_flag = 1;
            if(arc_finish == 1)
            {
                //第一次出弧：不直接进直道，先原地右转调整车身到 -178°上下
                //航向角不清零（Task_2 开头全程积分，从当前值继续减到目标）
                turn_flag_ing = 1;
                Car_Stop();
            }
            else if(arc_finish == 2)
            {
                //第二次出弧：停车结束
                Car_Stop();
                Task_x = 0;
                return;
            }
        }
    }
}
