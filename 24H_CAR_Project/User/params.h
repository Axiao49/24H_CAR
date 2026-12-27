#ifndef USER_PARAMS_H
#define USER_PARAMS_H

#include "main.h"

/* 速度宏 */
#define LOWER_SPEED         20.0f  // 降速
#define LINE_SPEED_L        40.0f  // 左轮循迹基础速度
#define LINE_SPEED_R        40.0f  // 右轮循迹基础速度
#define LINE_DEV_KP         6.0f   // 左右轮速度偏差比例系数
#define SPEED_L_INIT        60.0f  // 左轮直线基础速度
#define SPEED_R_INIT        59.0f  // 右轮直线基础速度

/* 距离判据宏 */
#define STOP_DIST_NEAR_TASK_1      90.0f   // 任务1 短距离判据，结合黑线判断
#define STOP_DIST_FAR_TASK_1       113.0f  // 任务1 长距离判据，若找不到黑线，则停车
#define STOP_DIST_NEAR_TASK_3      110.0f  // 任务3 短距离判据(降速)，结合黑线判断
#define STOP_DIST_FAR_TASK_3       127.0f  // 任务3 直线距离判据，这个长度找不到黑线则转向找线

/* 角度宏 */
#define ANGLE_JUDGEMENT     145.0f // 圆弧上的积分航向角判据（第一段弧出弧：fabsf(angle) > 它）
#define ARC_END_ANGLE       45.0f  // 第二段弧出弧角度判据（run_task_3 D→A：积分角回到 < 它）
// 第一次出弧后的车身右转调整：原地缓慢右转，直到积分航向角达到这个度数，不用180°是防止车跑到外面去了
#define TASK_1_TURN_ADJUST_ANGLE   (-178.0f)
// X圈原地转角大小(A,B)
#define TASK_3_TURN_ADJUST_ANGLE_A (-28.0f)
#define TASK_3_TURN_ADJUST_ANGLE_B (211.0f)

/* 电机A驱动左轮 */
#define MOTOR_A             1
// AIN1，控制左轮正转，向前
#define MOTOR_L_IN1_PORT    GPIOB
#define MOTOR_L_IN1_PIN     GPIO_PIN_14
// AIN2，控制左轮反转，向后
#define MOTOR_L_IN2_PORT    GPIOB
#define MOTOR_L_IN2_PIN     GPIO_PIN_15

/* 电机B驱动右轮 */
#define MOTOR_B             2
// BIN1，控制右轮正转，实际向后
#define MOTOR_R_IN1_PORT    GPIOB
#define MOTOR_R_IN1_PIN     GPIO_PIN_13
// BIN2，控制右轮反转，实际向前
#define MOTOR_R_IN2_PORT    GPIOB
#define MOTOR_R_IN2_PIN     GPIO_PIN_12

/* PWM 自动重装载值 */
#define MOTOR_PWM_ARR       (7200 - 1) // 寄存器自动重装载值，一个PWM周期

/* Device - encoder */
/* 电机转一圈的脉冲数 */
#define ENCODER_LINES       11.0f
/* 电机减速比 */
#define ENCODER_RATIO       10.0f
/* 轮子转一圈的脉冲数 = 电机转一圈脉冲数 * 减速比 * 4（编码器四倍频） */
#define ENCODER_PER_ROUND_PULSE (ENCODER_LINES * ENCODER_RATIO * 4)
/* 轮子直径 6.5cm */
#define WHEEL_D             6.5f
/* 轮子周长 = 轮子直径 * π */
#define WHEEL_C             (WHEEL_D * 3.1415926f)
/* 编码器采样周期 10ms，后续根据实际情况调整 */
#define ENCODER_PULSE_TIME  0.01f
/* 主循环周期（ms） */
#define PERIOD_MS           10.0f

/* Control - angle */
/* MPU6050 陀螺仪量程 ±500°/s（GYRO_CONFIG=0x08），灵敏度 65.5 LSB/(°/s) */
#define GYRO_Z_SENSITIVITY  65.5f
/* Z 轴角度积分周期（ms）及积分步长（s） */
#define ANGLE_Z_PERIOD_MS   10
#define ANGLE_Z_DT_S        (ANGLE_Z_PERIOD_MS / 1000.0f) // 每次角度积分时间：10/1000 秒
/* 上电零偏校准采样次数 */
#define SAMPLE_COUNT        300
/* Z 轴角速度一阶低通滤波权重 α（0~1）：小则平滑，大则跟随快 */
#define MPU_FILTER_WEIGHT   0.5f

/* 直线纠偏 */
/* 航向角纠偏死区（度）与纠偏系数 */
#define ANGLE_DEADZONE      1.0f
#define ANGLE_KP            2.0f
/* 左右轮里程差纠偏死区（cm）与纠偏系数 */
#define DIST_DEADZONE       1.5f
#define DIST_KP             1.7f

/* Control - line follow（弯道灰度循迹） */
/* D1~D8 权重：左负右正；权重不一定要对称，后期调试可改
   黑线偏左 -> 偏差为负 -> 左轮减速右轮加速（左转）；黑线偏右 -> 偏差为正 -> 右转 */
#define LINE_DEV_D1         (-6.0f)
#define LINE_DEV_D2         (-4.0f)
#define LINE_DEV_D3         (-2.0f)
#define LINE_DEV_D4         (-0.5f)
#define LINE_DEV_D5         (0.5f)
#define LINE_DEV_D6         (2.0f)
#define LINE_DEV_D7         (4.0f)
#define LINE_DEV_D8         (6.0f)

/* 丢线判据 */
#define ARC_LOST_JUDGEMENT       7       // 丢线帧数
#define LINE_LOST_STOP_JUDGEMENT 15      // 连续这么多帧丢线就要停车，重新识别
#define LINE_SEARCH_RIGHT_FRAMES 200     // 严重丢线后先按优先方向原地调的帧数，仍找不到线再反向
#define LINE_SEARCH_PWM          20.0f   // 严重丢线原地找线的占空比
#define LINE_LOST_SPEED          20.0f   // 丢线时速度调整

#define TURN_ADJUST_PWM          20.0f   // 原地转向占空比

/* 任务四：连续跑 run_task_3（X 圈）的圈数，跑满后停车 */
#define TASK_4_LAPS         4

/* Control - speed PI */
#define SPEED_KP            1.7f
#define SPEED_KI_L          0.11f
#define SPEED_KI_R          0.11f
#define SPEED_FIL_WEIGHT    0.3f

/* Device - bee */
#define BEE_MS              500
#define BEE_PORT            BEE_GPIO_Port
#define BEE_PIN             BEE_Pin

/* Device - uart */
#define BUFFER_SIZE         50
#define BT_REPORT_MS        500u
#define HUART_BLUETOOTH     huart1

/* 任务调度：当前任务号（定义于 main.c），指令 T1~T4 用于切换 */
extern uint8_t task_x;

/* 串口可调运行期参数（定义于 params.c，重启自动恢复为上方宏默认值） */
extern float stop_dist_near_task_3; // t3n: 任务三直线近距离判据
extern float stop_dist_far_task_3;  // t3f: 任务三直线远距离判据
extern float straight_speed_l;      // strspeed: 直线左轮基础速度
extern float straight_speed_r;      // strspeed: 直线右轮基础速度（保留左右轮差值）
extern float arc_speed_l;           // arcspeed: 弯道左轮基础速度
extern float arc_speed_r;           // arcspeed: 弯道右轮基础速度
extern float turn_angle_a;          // anglea: A 点原地转角（自动转负）
extern float turn_angle_b;          // angleb: B 点原地转角
extern float turn_angle_c;          // anglec: C 点原地转角（自动转负）

void reset_tune_params(void);

/* Device - gray */
/* 灰度传感器 D1~D8 引脚 */
#define D1_PORT             GPIOB
#define D1_PIN              GPIO_PIN_5

#define D2_PORT             GPIOA
#define D2_PIN              GPIO_PIN_1

#define D3_PORT             GPIOA
#define D3_PIN              GPIO_PIN_2

#define D4_PORT             GPIOA
#define D4_PIN              GPIO_PIN_3

#define D5_PORT             GPIOA
#define D5_PIN              GPIO_PIN_4

#define D6_PORT             GPIOA
#define D6_PIN              GPIO_PIN_5

#define D7_PORT             GPIOB
#define D7_PIN              GPIO_PIN_0

#define D8_PORT             GPIOB
#define D8_PIN              GPIO_PIN_1

/* Device - mpu6050 */
/* MPU6050 I2C */
#define MPU6050_I2C         hi2c1
/* MPU6050 地址 */
#define MPU6050_ADDR        0xD0
/* 电源管理（休眠模式）寄存器地址 */
#define MPU6050_PWR_MGMT_1  0x6B
/* 采样频率寄存器地址 */
#define MPU6050_SMPLRT_DIV  0x19
/* 数字滤波寄存器地址 */
#define MPU6050_CONFIG      0x1A
/* 角速度量程寄存器地址 */
#define MPU6050_GYRO_CONFIG 0x1B
/* 重力加速度量程寄存器地址 */
#define MPU6050_ACCEL_CONFIG 0x1C
/* 加速度计、温度计和陀螺仪数据寄存器地址 */
#define MPU6050_ACCEL_XOUT_H 0x3B
#define MPU6050_ACCEL_XOUT_L 0x3C
#define MPU6050_ACCEL_YOUT_H 0x3D
#define MPU6050_ACCEL_YOUT_L 0x3E
#define MPU6050_ACCEL_ZOUT_H 0x3F
#define MPU6050_ACCEL_ZOUT_L 0x40
#define MPU6050_TEMP_OUT_H   0x41
#define MPU6050_TEMP_OUT_L   0x42
#define MPU6050_GYRO_XOUT_H  0x43
#define MPU6050_GYRO_XOUT_L  0x44
#define MPU6050_GYRO_YOUT_H  0x45
#define MPU6050_GYRO_YOUT_L  0x46
#define MPU6050_GYRO_ZOUT_H  0x47
#define MPU6050_GYRO_ZOUT_L  0x48

/* PWM 占空比限制范围 */
#define PWM_OUTPUT_UPLIMIT  100.0f
#define PWM_OUTPUT_LOWLIMIT (-100.0f)

/* I 积分项输出限幅 */
#define SPEED_I_UPLIMIT     100.0f
#define SPEED_I_LOWLIMIT    (-100.0f)

#endif
