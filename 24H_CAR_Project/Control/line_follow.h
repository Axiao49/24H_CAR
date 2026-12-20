#ifndef _CONTROL_LINE_FOLLOW_H_
#define _CONTROL_LINE_FOLLOW_H_

#include "main.h"

/*圆弧循迹状态变量（定义于 line_follow.c，task.c 通过这里访问）*/
extern uint8_t arc_flag;       // 弯道标志：1=圆弧循迹中
extern uint8_t arc_finish;     // 已完成弯道数
extern uint8_t arc_lost_cnt;   // 连续丢线帧数
extern uint8_t turn_flag_ing;      // 第一次出弧后右转调整标志：1=调整中
extern uint8_t X_turn_cnt;        // X形转角计数
/*函数：整个圆弧循迹——8路灰度加权差速 + 出弧判定 + 状态切换
  输入：gray  - 8位灰度，bit0=D1(最左) … bit7=D8(最右)，白底=0、黑线=1
        angle - 当前积分航向角(度)，用于出弧角度判据*/
void Line_Follow_Arc(uint8_t gray, float angle);

/*函数：复位圆弧循迹状态（下发任务指令、Task_Reset 时调用）*/
void Line_Follow_Reset(void);

#endif
