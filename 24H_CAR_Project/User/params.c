#include "params.h"

/* 串口可调运行期参数（上电/重启自动恢复为 params.h 中的宏默认值） */
float stop_dist_near_task_3 = STOP_DIST_NEAR_TASK_3;
float stop_dist_far_task_3 = STOP_DIST_FAR_TASK_3;

float straight_speed_l = SPEED_L_INIT;
float straight_speed_r = SPEED_R_INIT;
float arc_speed_l = LINE_SPEED_L;
float arc_speed_r = LINE_SPEED_R;

float turn_angle_a = TASK_3_TURN_ADJUST_ANGLE_A;
float turn_angle_b = TASK_3_TURN_ADJUST_ANGLE_B;
float turn_angle_c = TASK_1_TURN_ADJUST_ANGLE;

/* 函数：将串口可调参数恢复为 params.h 宏默认值 */
void reset_tune_params(void)
{
    stop_dist_near_task_3 = STOP_DIST_NEAR_TASK_3;
    stop_dist_far_task_3 = STOP_DIST_FAR_TASK_3;

    straight_speed_l = SPEED_L_INIT;
    straight_speed_r = SPEED_R_INIT;
    arc_speed_l = LINE_SPEED_L;
    arc_speed_r = LINE_SPEED_R;

    turn_angle_a = TASK_3_TURN_ADJUST_ANGLE_A;
    turn_angle_b = TASK_3_TURN_ADJUST_ANGLE_B;
    turn_angle_c = TASK_1_TURN_ADJUST_ANGLE;
}
