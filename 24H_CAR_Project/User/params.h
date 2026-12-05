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

/*电机B驱动右轮*/
#define MOTORB 2
/*BIN1*/
#define MOTOR_R_IN1_PORT GPIOB
#define MOTOR_R_IN1_PIN GPIO_PIN_13
/*BIN2*/
#define MOTOR_R_IN2_PORT GPIOB
#define MOTOR_R_IN2_PIN GPIO_PIN_12

/*PWM arr*/
#define Motor_Pwm_Arr 7200-1




/*Device - encoder*/
/*电机转一圈的脉冲数*/
#define ENCODER_Lines 11.0f
/*电机减速比*/
#define ENCODER_Ratio 30.0f
/*轮子转一圈的脉冲数=电机转一圈脉冲数*减速比*4(编码器四倍频)*/
#define ENCODER_PerRound_Pulse (ENCODER_Lines*ENCODER_Ratio*4)

/*轮子直径6.5cm*/
#define WHEEL_D 6.5f
/*轮子周长=轮子直径*π*/
#define WHEEL_C (WHEEL_D*3.1415926f)

/*编码器脉冲时间10ms,后续根据实际情况调整*/
#define ENCODER_PulseTime 0.01f



/*Device - uart*/
#define Buffer_Size 50
#define huart_bluetooth huart1


#endif





