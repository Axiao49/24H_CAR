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

uint8_t gray;                 // 灰度数据
uint8_t straight_flag = 1;    // 直道标志
uint8_t straight_init = 1;    // 直道初始化清零标志
uint8_t distance_init = 1;    // 里程初始化标志
uint8_t task_4_cnt = 0;       // 任务四计圈
uint8_t lower_speed_flag = 0; // 降速标志，X 圈直线走到 110cm 后降速
float angle_z;                // 航向角积分

// 圆弧状态 arc_flag / arc_finish / arc_lost_cnt / turn_flag_ing / x_turn_cnt 定义于 line_follow.c

/* 函数：根据任务号调度任务 */
void switch_task(uint8_t task)
{
    switch (task)
    {
        case 1: run_task_1(); break;
        case 2: run_task_2(); break;
        case 3: run_task_3(); break;
        case 4: run_task_4(); break;
        default: break;
    }
}

/* 函数：复位一圈以内的任务/圆弧状态（不清任务四的圈数计数 task_4_cnt）
   run_task_4 每跑完一圈后调用，用于开始下一圈 */
static void reset_task_lap(void)
{
    straight_flag = 1;
    straight_init = 1;
    distance_init = 1;

    reset_line_follow(); // 复位圆弧状态 arc_flag, arc_finish, arc_lost_cnt, turn_flag_ing, x_turn_cnt

    clear_encoder_data();
    clear_gyro_z_filter();
    reset_speed_pi(&speed_pi_l);
    reset_speed_pi(&speed_pi_r);
}

/* 函数：复位所有任务状态，使任务可以重复下发执行，在 uart.c 收到 T1~T4 指令时调用 */
void reset_task(void)
{
    task_4_cnt = 0; // 任务四圈数从 0 开始
    reset_task_lap();
    clear_angle_z();
}

/* 函数：任务一（直线行驶），每 10ms 调用一次
   流程：读取航向角 → 航向/里程纠偏 → 双轮 PI 闭环 → 停车判断 */
void run_task_1(void)
{
    float dist_l, dist_r, dist_diff;
    float speed_l, speed_r, corr;

    // 1. 读取主循环已积分好的航向角（积分统一在 main.c 每 10ms 做，此处只读）
    angle_z = get_angle_z();

    // 2. 基础速度（支持串口 strspeed 在线调整）
    speed_l = straight_speed_l;
    speed_r = straight_speed_r;

    /* 3. 航向角纠偏：
       angle_z > 死区（逆时针偏）→ 左加速、右减速；负值（顺时针偏）→ 左减速、右加速 */
    if (fabsf(angle_z) > ANGLE_DEADZONE) // 注意浮点数要用 fabsf
    {
        corr = ANGLE_KP * (angle_z - ANGLE_DEADZONE * (angle_z > 0 ? 1.0f : -1.0f)); // 根据偏差方向减去死区，避免边界跳变
        speed_l += corr;
        speed_r -= corr;
    }

    /* 4. 里程差纠偏：两轮里程均为正值（编码器取绝对值累计）
       dist_diff > 0（左轮走得多）→ 左减速、右加速
       dist_diff < 0（右轮走得多）→ 左加速、右减速 */
    dist_l = get_encoder_distance(MOTOR_A);
    dist_r = get_encoder_distance(MOTOR_B);
    dist_diff = dist_l - dist_r;

    if (fabsf(dist_diff) >= DIST_DEADZONE)
    {
        corr = DIST_KP * dist_diff;
        speed_l -= corr;
        speed_r += corr;
    }

    // 5. 输出电机：目标速度 + 实测速度给 set_motor_speed 内部 PI 闭环
    set_motor_speed(MOTOR_A, speed_l, get_encoder_speed(MOTOR_A));
    set_motor_speed(MOTOR_B, speed_r, get_encoder_speed(MOTOR_B));

    // 6. 停车条件：里程达标且检测到黑线，或里程严重超标
    if ((dist_l > STOP_DIST_NEAR_TASK_1 && dist_r > STOP_DIST_NEAR_TASK_1 && get_gray_data()) ||
        (dist_l > STOP_DIST_FAR_TASK_1 && dist_r > STOP_DIST_FAR_TASK_1))
    {
        stop_car();
        bee_flag = 1;
        task_x = 0;
    }
}

/* 函数：任务二（直道 + 弯道灰度循迹一整圈）
   流程：直道复用 run_task_1 → 直道结束后进入弯道 → 8 路灰度加权求偏差 → 差速循迹 → 全丢黑线结束本次弯道
   灰度数据 get_gray_data() 为 8 位：bit0=D1 … bit7=D8，左~右 1~8 路，白底=0、黑线=1 */
void run_task_2(void)
{
    // 任务结束守卫：两段弧已跑完（arc_finish >= 2）强制停车，退出任务
    if (arc_finish >= 2)
    {
        stop_car();
        task_x = 0;
        return;
    }
    gray = get_gray_data();
    angle_z = get_angle_z(); // 只读主循环积分好的航向角，不重复积分

    // 第一次出弧（C 点）后的右转调整：原地缓慢右转，直到积分航向角降到 turn_angle_c（默认 -178°）
    // 角度在主循环全程积分，这里直接判 angle_z，含 return，期间独占控制，不走直道
    if (turn_flag_ing)
    {
        if (angle_z <= turn_angle_c) // 右调是负角，所以用 <=
        {
            // 调整到位：停车 → 清编码器、航向角积分、滤波 → 切回直道
            stop_car();
            clear_encoder_data();
            clear_angle_z();
            clear_gyro_z_filter();
            angle_z = 0.0f;
            arc_lost_cnt = 0; // 清丢线计数，避免第二段弯道用残留值误判出弧
            turn_flag_ing = 0;
            straight_flag = 1;
            arc_flag = 0;
            straight_init = 1;
        }
        else
        {
            // 原地右转：左轮前进(MOTOR_A 正)、右轮后退(MOTOR_B 负) → 顺时针 → angle_z 递减
            set_motor_pwm(MOTOR_A,  (int)TURN_ADJUST_PWM);
            set_motor_pwm(MOTOR_B, -(int)TURN_ADJUST_PWM);
        }
        return;
    }

    // 直道段：复用 run_task_1 走直线，清零在刚进直道时做一次
    if (straight_flag)
    {
        if (straight_init)
        {
            clear_encoder_data();
            clear_angle_z();
            clear_gyro_z_filter();
            straight_init = 0;
        }
        run_task_1();
    }

    // run_task_1 到达终点会令 task_x = 0，任务号要恢复回 2，并切入弯道
    if (task_x == 0)
    {
        task_x = 2;
        straight_flag = 0;

        if (gray != 0)
        {
            arc_lost_cnt = 0;
            arc_flag = 1;
        }
    }

    // 直道已结束、找不到线没进弧、也不在出弧调整，自主寻线
    if (!straight_flag && !arc_flag && !turn_flag_ing)
    {
        if (gray != 0)
        {
            arc_lost_cnt = 0;
            arc_flag = 1;
        }
        else
        {
            // 缓慢前进右边调找线
            set_motor_pwm(MOTOR_A, (int)TURN_ADJUST_PWM);
            set_motor_pwm(MOTOR_B, (int)(TURN_ADJUST_PWM - 10.0f));
        }
        return;
    }

    // 整个圆弧循迹已封装到 line_follow.c（run_task_2 模式：丢线先右调再左调）
    if (arc_flag)
    {
        follow_arc_line(gray, angle_z, LINE_ARC_MODE_TASK2);
    }
}

/* 函数：任务三（X 圈一圈：A → C → B → D → A）
   实测 X 圈转角：A 点起步右调车身积分到 -28° 左右，A-C-B 后 B 点处应积分到 +211° 左右 */
void run_task_3(void)
{
    /* 首先要全程积分航向角，丢线要用丢线帧连续判断：
       1. 起点当 x_turn_cnt = 0 时，向右调整角度直至达到 TASK_3_TURN_ADJUST_ANGLE_A(-28°)，x_turn_cnt++
       2. 启动直线，与 run_task_1 相似，距离使用 STOP_DIST_NEAR/FAR_TASK_3，角度以 TASK_3_TURN_ADJUST_ANGLE_A 为基准
          结合里程环保持直线，直至距离达标且识别到黑线 get_gray_data()，到达 C
       3. 启动弧线循迹到 B 点，直至连续丢线且 fabsf(angle) > ANGLE_JUDGEMENT(145°)
       4. x_turn_cnt = 1 且 arc_finish = 1 时，向左调整角度直至达到 TASK_3_TURN_ADJUST_ANGLE_B(+211°)，x_turn_cnt++
       5. 启动第二段直线，距离使用 STOP_DIST_NEAR/FAR_TASK_3，角度以 TASK_3_TURN_ADJUST_ANGLE_B 为基准
          结合里程环保持直线，直至距离达标且识别到黑线 get_gray_data()，到达 D
       6. 启动弧线循迹到 A 点，直至连续丢线且 fabsf(angle) < ARC_END_ANGLE(45°)
       7. 第二次出弧后，原地调整航向回到 0° 死区内停车（方便 run_task_4 连续计圈） */
    gray = get_gray_data();
    angle_z = get_angle_z(); // 只读主循环积分好的航向角，不重复积分

    if (x_turn_cnt == 0) // A 点第一次转角，转向对角的 C，调至 turn_angle_a（默认 -28°）
    {
        if (angle_z > turn_angle_a)
        {
            // 原地右转：左轮前进(MOTOR_A 正)、右轮后退(MOTOR_B 负) → 顺时针 → angle_z 递减
            set_motor_pwm(MOTOR_A,  (int)TURN_ADJUST_PWM);
            set_motor_pwm(MOTOR_B, -(int)TURN_ADJUST_PWM);
            return;
        }
        else // 达到目标角就马上停车
        {
            stop_car();
            distance_init = 1;
            /* straight_flag = 1; 每圈已有 reset_task_lap 置位 */
            x_turn_cnt++;
            return;
        }
    }

    if (x_turn_cnt == 1 && arc_finish == 1) // 第一次出弧后在 B 点调整角，转向对角的 D，调至 turn_angle_b（默认 +211°）
    {
        if (angle_z < turn_angle_b)
        {
            // 原地左转：左轮后退(MOTOR_A 负)、右轮前进(MOTOR_B 正) → 逆时针 → angle_z 递增
            set_motor_pwm(MOTOR_A, -(int)TURN_ADJUST_PWM);
            set_motor_pwm(MOTOR_B,  (int)TURN_ADJUST_PWM);
            return;
        }
        else // 达到目标角就马上停车
        {
            stop_car();
            x_turn_cnt++;
            distance_init = 1;
            straight_flag = 1; // 切回直道段
            return;
        }
    }

    /* 一圈结束（第二次出弧后）：把航向转回 0° 附近再停车，回到 A 点姿态
       run_task_4 以“arc_finish == 2 且角度已在死区内”判断一圈完成 */
    if (arc_finish == 2 && !arc_flag)
    {
        if (angle_z > ANGLE_DEADZONE) // 航向偏正：原地右转使其减小
        {
            set_motor_pwm(MOTOR_A,  (int)TURN_ADJUST_PWM);
            set_motor_pwm(MOTOR_B, -(int)TURN_ADJUST_PWM);
            return;
        }
        if (angle_z < -ANGLE_DEADZONE) // 航向偏负：原地左转使其增大
        {
            set_motor_pwm(MOTOR_A, -(int)TURN_ADJUST_PWM);
            set_motor_pwm(MOTOR_B,  (int)TURN_ADJUST_PWM);
            return;
        }
        stop_car(); // 已在 0° 附近：停车，本圈结束
        if (task_x == 3) // 单独跑 run_task_3：一圈结束即退出任务
        {
            task_x = 0;
        }
        return;
    }

    if (straight_flag == 1 && x_turn_cnt == 1) // 第一段直线：直道标志且已完成 A 点第一次原地转向
    {
        float dist_l, dist_r, dist_diff;
        float speed_l, speed_r, corr, err;

        if (distance_init) // 先清一遍里程，起先不降速
        {
            clear_encoder_data();
            distance_init = 0;
            lower_speed_flag = 0;
        }

        /* 里程达到 stop_dist_near_task_3（默认 110cm）：减速更保险，检测到黑线 → 进弧；
           里程达到 stop_dist_far_task_3（默认 127cm）：还没检测到黑线判为全丢线 → 转向左调（逆时针）找线，直到发现黑线 */
        dist_l = get_encoder_distance(MOTOR_A);
        dist_r = get_encoder_distance(MOTOR_B);
        if (dist_l > stop_dist_near_task_3 && dist_r > stop_dist_near_task_3)
        {
            lower_speed_flag = 1;

            if (gray != 0) // 若见线
            {
                bee_flag = 1;
                arc_lost_cnt = 0; // 进入弯道前清丢线计数，避免残留计数导致刚进弧就误判出弧
                arc_flag = 1;
                straight_flag = 0;
                return;
            }
        }

        if (dist_l > stop_dist_far_task_3 && dist_r > stop_dist_far_task_3)
        {
            // 左转弧线找线（逆时针）
            set_motor_pwm(MOTOR_A, (int)(LINE_SEARCH_PWM - 10.0f));
            set_motor_pwm(MOTOR_B, (int)LINE_SEARCH_PWM);
            return;
        }

        // 1. 读取主循环已积分好的航向角（积分统一在 main.c 每 10ms 做，此处只读）
        angle_z = get_angle_z();

        // 2. 基础速度（支持串口 strspeed 在线调整）
        speed_l = straight_speed_l;
        speed_r = straight_speed_r;
        if (lower_speed_flag)
        {
            speed_l -= LOWER_SPEED;
            speed_r -= LOWER_SPEED;
        }

        /* 3. 航向角纠偏：以 turn_angle_a（默认 -28°）为基准
           err = angle_z - 基准：err > 0（航向偏逆时针）→ 左加速、右减速；err < 0（偏顺时针）→ 左减速、右加速 */
        err = angle_z - turn_angle_a;
        if (fabsf(err) > ANGLE_DEADZONE)
        {
            corr = ANGLE_KP * (err - ANGLE_DEADZONE * (err > 0.0f ? 1.0f : -1.0f)); // 减去死区后再乘比例系数，避免边界跳变
            speed_l += corr;
            speed_r -= corr;
        }

        /* 4. 里程差纠偏：两轮里程均为正值（编码器取绝对值累计）
           dist_diff > 0（左轮走得多）→ 左减速、右加速
           dist_diff < 0（右轮走得多）→ 左加速、右减速 */
        dist_l = get_encoder_distance(MOTOR_A);
        dist_r = get_encoder_distance(MOTOR_B);
        dist_diff = dist_l - dist_r;

        if (fabsf(dist_diff) >= DIST_DEADZONE)
        {
            corr = DIST_KP * dist_diff;
            speed_l -= corr;
            speed_r += corr;
        }

        // 5. 输出电机：目标速度 + 实测速度给 set_motor_speed 内部 PI 闭环
        set_motor_speed(MOTOR_A, speed_l, get_encoder_speed(MOTOR_A));
        set_motor_speed(MOTOR_B, speed_r, get_encoder_speed(MOTOR_B));

        // 6. 到点已在此块开头统一处理（有线进弧 / 无线转向找线）
    }

    if (straight_flag == 1 && x_turn_cnt == 2) // 第二段直线：直道标志且已完成 B 点第二次原地转向
    {
        float dist_l, dist_r, dist_diff;
        float speed_l, speed_r, corr, err;

        if (distance_init) // 先清一遍里程，不到 110cm 左右时不降速
        {
            clear_encoder_data();
            distance_init = 0;
            lower_speed_flag = 0;
        }

        /* 里程达到 stop_dist_near_task_3（默认 110cm）：减速更保险，检测到黑线 → 进弧；
           里程达到 stop_dist_far_task_3（默认 127cm）：还没检测到黑线判为全丢线 → 转向右调（顺时针）找线，直到发现黑线 */
        dist_l = get_encoder_distance(MOTOR_A);
        dist_r = get_encoder_distance(MOTOR_B);
        if (dist_l > stop_dist_near_task_3 && dist_r > stop_dist_near_task_3)
        {
            lower_speed_flag = 1;
            if (gray != 0) // 若见线
            {
                bee_flag = 1;
                arc_lost_cnt = 0; // 进入弯道前清丢线计数，避免残留计数导致刚进弧就误判出弧
                arc_flag = 1;
                straight_flag = 0;
                return;
            }
        }

        if (dist_l > stop_dist_far_task_3 && dist_r > stop_dist_far_task_3)
        {
            // 右转弧线找线（顺时针）
            set_motor_pwm(MOTOR_A, (int)LINE_SEARCH_PWM);
            set_motor_pwm(MOTOR_B, (int)(LINE_SEARCH_PWM - 10.0f));
            return;
        }

        // 1. 读取主循环已积分好的航向角（积分统一在 main.c 每 10ms 做，此处只读）
        angle_z = get_angle_z();

        // 2. 基础速度（支持串口 strspeed 在线调整）
        speed_l = straight_speed_l;
        speed_r = straight_speed_r;
        if (lower_speed_flag)
        {
            speed_l -= LOWER_SPEED;
            speed_r -= LOWER_SPEED;
        }

        /* 3. 航向角纠偏：以 turn_angle_b（默认 +211°）为基准
           err = angle_z - 基准：err > 0（航向偏逆时针）→ 左加速、右减速；err < 0（偏顺时针）→ 左减速、右加速 */
        err = angle_z - turn_angle_b;
        if (fabsf(err) > ANGLE_DEADZONE)
        {
            corr = ANGLE_KP * (err - ANGLE_DEADZONE * (err > 0.0f ? 1.0f : -1.0f)); // 减去死区后再乘比例系数，避免边界跳变
            speed_l += corr;
            speed_r -= corr;
        }

        /* 4. 里程差纠偏：两轮里程均为正值（编码器取绝对值累计）
           dist_diff > 0（左轮走得多）→ 左减速、右加速
           dist_diff < 0（右轮走得多）→ 左加速、右减速 */
        dist_l = get_encoder_distance(MOTOR_A);
        dist_r = get_encoder_distance(MOTOR_B);
        dist_diff = dist_l - dist_r;

        if (fabsf(dist_diff) >= DIST_DEADZONE)
        {
            corr = DIST_KP * dist_diff;
            speed_l -= corr;
            speed_r += corr;
        }

        // 5. 输出电机：目标速度 + 实测速度给 set_motor_speed 内部 PI 闭环
        set_motor_speed(MOTOR_A, speed_l, get_encoder_speed(MOTOR_A));
        set_motor_speed(MOTOR_B, speed_r, get_encoder_speed(MOTOR_B));

        // 6. 到点已在此块开头统一处理（有线进弧 / 无线转向找线）
    }

    if (arc_flag == 1) // 圆弧状态机：沿用 line_follow.c（按 x_turn_cnt 区分第一/第二段弧）
    {
        // x_turn_cnt == 1：C→B 第一段弧（丢线优先左调，fabsf(angle) > ANGLE_JUDGEMENT 出弧）
        // x_turn_cnt == 2：D→A 第二段弧（丢线优先右调，fabsf(angle) < ARC_END_ANGLE 出弧）
        follow_arc_line(gray, angle_z, (x_turn_cnt == 1) ? LINE_ARC_MODE_TASK3_ARC1 : LINE_ARC_MODE_TASK3_ARC2);
    }
}

/* 函数：任务四（连续跑 TASK_4_LAPS 圈 run_task_3 后停车）
   run_task_3 每完成一圈（第二次出弧并回正到 0° 附近）后计数 */
void run_task_4(void)
{
    angle_z = get_angle_z();

    // 一圈完成：第二次出弧且航向已回到 0° 死区内
    if (arc_finish == 2 && !arc_flag && fabsf(angle_z) <= ANGLE_DEADZONE)
    {
        task_4_cnt++;
        stop_car();
        if (task_4_cnt >= TASK_4_LAPS)
        {
            // 不再额外响：第 4 圈的 A 点已在第二弧出弧处响过，避免同一点连响两次
            task_x = 0;
            return;
        }
        reset_task_lap(); // 准备下一圈（不清 task_4_cnt）
        return;
    }

    run_task_3(); // 跑一圈（含出弧后的回 0° 调整）
}
