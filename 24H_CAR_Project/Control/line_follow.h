#ifndef CONTROL_LINE_FOLLOW_H
#define CONTROL_LINE_FOLLOW_H

#include "main.h"

/* 圆弧循迹状态变量（定义于 line_follow.c，Task.c 通过这里访问） */
extern uint8_t arc_flag;      // 弯道标志：1=圆弧循迹中
extern uint8_t arc_finish;    // 已完成弯道数
extern uint8_t arc_lost_cnt;  // 连续丢线帧数
extern uint8_t turn_flag_ing; // 第一次出弧后右转调整标志：1=调整中
extern uint8_t x_turn_cnt;    // X 形转角计数

/* 圆弧循迹模式（follow_arc_line 的 mode 参数）：
   决定严重丢线找线的优先方向、出弧角度判据与出弧后的动作 */
#define LINE_ARC_MODE_TASK2       0 // run_task_2 圆弧：丢线先右调再左；出弧 fabsf(angle)>ANGLE_JUDGEMENT；首次出弧右调、二次出弧结束
#define LINE_ARC_MODE_TASK3_ARC1  1 // run_task_3 第一段弧(C→B)：丢线先左调再右；出弧 fabsf(angle)>ANGLE_JUDGEMENT
#define LINE_ARC_MODE_TASK3_ARC2  2 // run_task_3 第二段弧(D→A)：丢线先右调再左；出弧 fabsf(angle)<ARC_END_ANGLE

/* 函数：整个圆弧循迹——8 路灰度加权差速 + 丢线找线 + 出弧判定 + 状态切换
   输入：gray  - 8 位灰度，bit0=D1(最左) … bit7=D8(最右)，白底=0、黑线=1
        angle - 当前积分航向角(度)，用于出弧角度判据
        mode  - LINE_ARC_MODE_TASK2 / LINE_ARC_MODE_TASK3_ARC1 / LINE_ARC_MODE_TASK3_ARC2 */
void follow_arc_line(uint8_t gray, float angle, uint8_t mode);

/* 函数：由 8 路灰度数据加权求偏差（多路压线时取平均）
   输入：gray      - 8 位灰度，bit0=D1(最左) … bit7=D8(最右)
        deviation - 输出偏差，左负右正
   返回：1=有压线、偏差有效；0=全丢线、不采用偏差 */
uint8_t get_line_follow_deviation(uint8_t gray, float *deviation);

/* 函数：复位圆弧循迹状态（下发任务指令、reset_task 时调用） */
void reset_line_follow(void);

#endif
