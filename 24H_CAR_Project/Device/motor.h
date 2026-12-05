#ifndef _DEVICE_MOTOR_H_
#define _DEVICE_MOTOR_H_

#include "main.h"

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


void Motor_Set(int motor, int speed);
void Motor_Test(void);

#endif
