#ifndef _USER_PARAMS_H_
#define _USER_PARAMS_H_

#include "main.h"



/*Device - motor*/
/*电机A驱动左轮*/
#define MOTORA 1
/*AIN1*/
#define MOTOR_L_IN1_PORT GPIOB
#define MOTOR_L_IN1_PIN GPIO_PIN_14
/*AIN2*/ 
#define MOTOR_L_IN2_PORT GPIOB
#define MOTOR_L_IN2_PIN GPIO_PIN_15
#define SPEED_L_INIT 24.0f

/*电机B驱动右轮*/
#define MOTORB 2
/*BIN1*/
#define MOTOR_R_IN1_PORT GPIOB
#define MOTOR_R_IN1_PIN GPIO_PIN_13
/*BIN2*/
#define MOTOR_R_IN2_PORT GPIOB
#define MOTOR_R_IN2_PIN GPIO_PIN_12

#define SPEED_R_INIT 20.0f

/*PWM arr*/
#define Motor_Pwm_Arr (7200-1)



/*Device - encoder*/
/*电机转一圈的脉冲数*/
#define ENCODER_Lines 11.0f
/*电机减速比*/
#define ENCODER_Ratio 10.0f
/*轮子转一圈的脉冲数=电机转一圈脉冲数*减速比*4(编码器四倍频)*/
#define ENCODER_PerRound_Pulse (ENCODER_Lines*ENCODER_Ratio*4)

/*轮子直径6.5cm*/
#define WHEEL_D 6.5f
/*轮子周长=轮子直径*π*/
#define WHEEL_C (WHEEL_D*3.1415926f)

/*编码器脉冲时间10ms,后续根据实际情况调整*/
#define ENCODER_PulseTime 0.01f

/* 主循环周期 */

#define Period 10.0f

/*Device - uart*/
#define Buffer_Size 50
#define huart_bluetooth huart1

/*任务调度：当前任务号（定义于 main.c），指令 T1~T4 用于切换 */
extern uint8_t Task_x;


/*Device - Gray*/
/*灰度传感器 D1-8 引脚*/
#define D1_Port GPIOB
#define D1_Pin GPIO_PIN_5

#define D2_Port GPIOA
#define D2_Pin GPIO_PIN_1

#define D3_Port GPIOA
#define D3_Pin GPIO_PIN_2

#define D4_Port GPIOA
#define D4_Pin GPIO_PIN_3

#define D5_Port GPIOA
#define D5_Pin GPIO_PIN_4

#define D6_Port GPIOA
#define D6_Pin GPIO_PIN_5

#define D7_Port GPIOB
#define D7_Pin GPIO_PIN_0

#define D8_Port GPIOB
#define D8_Pin GPIO_PIN_1


/*Device - mpu6050*/
/*MPU6050 I2C*/
#define MPU6050_I2C hi2c1
/*MPU6050地址*/
#define	MPU6050_ADDR 0XD0
/*有关 电源管理（休眠模式） 的地址*/
#define	MPU6050_PWR_MGMT_1		0x6B
/*设置 采样频率 地址*/
#define	MPU6050_SMPLRT_DIV		0x19
/*设置 数字滤波 地址*/
#define	MPU6050_CONFIG			0x1A
/*设置 角速度量程 地址*/
#define	MPU6050_GYRO_CONFIG		0x1B
/*设置 重力加速度量程 地址*/
#define	MPU6050_ACCEL_CONFIG	0x1C
/*读取 加速度计、 温度计 和 陀螺仪 数据的寄存器地址*/
#define	MPU6050_ACCEL_XOUT_H	0x3B
#define	MPU6050_ACCEL_XOUT_L	0x3C
#define	MPU6050_ACCEL_YOUT_H	0x3D
#define	MPU6050_ACCEL_YOUT_L	0x3E
#define	MPU6050_ACCEL_ZOUT_H	0x3F
#define	MPU6050_ACCEL_ZOUT_L	0x40
#define	MPU6050_TEMP_OUT_H		0x41
#define	MPU6050_TEMP_OUT_L		0x42
#define	MPU6050_GYRO_XOUT_H		0x43
#define	MPU6050_GYRO_XOUT_L		0x44
#define	MPU6050_GYRO_YOUT_H		0x45
#define	MPU6050_GYRO_YOUT_L		0x46
#define	MPU6050_GYRO_ZOUT_H		0x47
#define	MPU6050_GYRO_ZOUT_L		0x48

/*pwm占空比限制范围*/
#define PWM_OUTPUT_UPLIMIT 100.0f
#define PWM_OUTPUT_LOWLIMIT -100.0f

/*I积分项输出限幅*/
#define SPEED_I_UPLIMIT 60.0f
#define SPEED_I_LOWLIMIT -60.0f


#endif





