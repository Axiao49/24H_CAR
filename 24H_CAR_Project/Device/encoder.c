#include "main.h"
#include "stdio.h"
#include "string.h"
#include "math.h"
#include "tim.h"
#include "stdlib.h"
#include "encoder.h"
#include "params.h"
#include "motor.h"
#include "uart.h"

/* 左/右编码器目前的脉冲数 */
volatile uint16_t encoder_l_current = 0;
volatile uint16_t encoder_r_current = 0;

/* 左/右编码器上一次更新后的脉冲数 */
volatile uint16_t encoder_l_last = 0;
volatile uint16_t encoder_r_last = 0;

/* 左/右编码器脉冲数变化量：一个 10ms 周期内只有几个脉冲，int16_t 足够且明确带符号 */
volatile int16_t encoder_l_delta = 0;
volatile int16_t encoder_r_delta = 0;

/* 左/右编码器总脉冲数：持续累加，用 32 位避免长时间运行溢出 */
volatile int32_t encoder_l_total = 0;
volatile int32_t encoder_r_total = 0;

/* 左/右轮子速度 */
volatile float speed_l = 0.0f;
volatile float speed_r = 0.0f;

/* 左/右轮子行驶距离 */
volatile float distance_l = 0.0f;
volatile float distance_r = 0.0f;

/* 打印缓冲区 */
static char encoder_buffer[100] = {0};

/* 函数：更新编码器数据 */
void update_encoder_data(void)
{
    // 获取编码器当前脉冲数
    encoder_l_current = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    encoder_r_current = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);

    // 计算一个周期内的脉冲数差值（带符号）：
    // 两个 uint16_t 相减先按无符号回绕，再转 int16_t 还原成负数，从而正确处理定时器计数回绕
    encoder_l_delta = (int16_t)(uint16_t)(encoder_l_current - encoder_l_last);
    encoder_r_delta = (int16_t)(uint16_t)(encoder_r_current - encoder_r_last);

    // 更新脉冲数的记录
    encoder_l_last = encoder_l_current;
    encoder_r_last = encoder_r_current;

    // 总脉冲数取差值的绝对值（不带方向）
    encoder_l_total += abs(encoder_l_delta);
    encoder_r_total += abs(encoder_r_delta);

    // 速度 = (一个周期的脉冲数 / 车轮转一圈的脉冲数) * 车轮周长 / 一个周期
    speed_l = (float)encoder_l_delta / ENCODER_PER_ROUND_PULSE * WHEEL_C / ENCODER_PULSE_TIME;
    speed_r = (float)encoder_r_delta / ENCODER_PER_ROUND_PULSE * WHEEL_C / ENCODER_PULSE_TIME;

    // 里程 = (总脉冲数 / 车轮转一圈的脉冲数) * 车轮周长
    distance_l = (float)encoder_l_total / ENCODER_PER_ROUND_PULSE * WHEEL_C;
    distance_r = (float)encoder_r_total / ENCODER_PER_ROUND_PULSE * WHEEL_C;
}

/* 函数：清除编码器数据 */
void clear_encoder_data(void)
{
    // 清除硬件计数
    __HAL_TIM_SET_COUNTER(&htim3, 0);
    __HAL_TIM_SET_COUNTER(&htim4, 0);

    // 清除软件计数
    encoder_l_current = 0;
    encoder_r_current = 0;

    encoder_l_last = 0;
    encoder_r_last = 0;

    encoder_l_delta = 0;
    encoder_r_delta = 0;

    encoder_l_total = 0;
    encoder_r_total = 0;

    speed_l = 0.0f;
    speed_r = 0.0f;

    distance_l = 0.0f;
    distance_r = 0.0f;
}

/* 函数：获取电机速度
   输入：motor - MOTOR_A 电机A / MOTOR_B 电机B
   输出：speed_l - 左轮速度 / -speed_r - 右轮速度 */
float get_encoder_speed(int motor)
{
    if (motor == MOTOR_A)
    {
        return speed_l;
    }
    else if (motor == MOTOR_B)
    {
        return -speed_r;
    }

    // 输入值错误
    return 0.0f;
}

/* 函数：获取行走里程（不带方向）
   输入：motor - MOTOR_A 电机A / MOTOR_B 电机B
   输出：distance_l - 左轮里程 / distance_r - 右轮里程 */
float get_encoder_distance(int motor)
{
    if (motor == MOTOR_A)
    {
        return distance_l;
    }
    else if (motor == MOTOR_B)
    {
        return distance_r;
    }

    // 输入值错误
    return 0.0f;
}

/* 函数：把一个带符号浮点数拆成“整数部分”和“两位小数部分”，供 %d.%02d 打印
   说明：不能用 (int)(x*100)%100 —— 负数时会得到 -50 这种负的小数部分，出现 "-1.-50"
        先用 fabsf 取绝对值再拆分，符号只由整数部分保留 */
static void split_float(float value, int *integer, int *decimal)
{
    *integer = (int)value;                                        /* 向零取整，符号在这里 */
    *decimal = (int)(fabsf(value - (float)(*integer)) * 100.0f);  /* 小数部分取绝对值 */
}

/* 函数：编码器功能测试，包含测量减速比 */
void test_encoder(void)
{
    // 获取速度/里程数据
    float speed_a = get_encoder_speed(MOTOR_A);
    float speed_b = get_encoder_speed(MOTOR_B);
    float distance_a = get_encoder_distance(MOTOR_A);
    float distance_b = get_encoder_distance(MOTOR_B);

    int sa_i, sa_d, sb_i, sb_d, da_i, da_d, db_i, db_d;

    split_float(speed_a, &sa_i, &sa_d);
    split_float(speed_b, &sb_i, &sb_d);
    split_float(distance_a, &da_i, &da_d);
    split_float(distance_b, &db_i, &db_d);

    sprintf(encoder_buffer, "speedA:%d.%02d, speedB:%d.%02d\r\n, distanceA:%d.%02d, distanceB:%d.%02d\r\n",
            sa_i, sa_d, sb_i, sb_d, da_i, da_d, db_i, db_d);

    // 向串口传输
    HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)encoder_buffer, strlen(encoder_buffer));
}
