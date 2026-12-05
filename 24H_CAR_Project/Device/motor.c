#include "main.h"
#include "stdlib.h"
#include "tim.h"
#include "motor.h"
#include "params.h"

int Motor_L_Pwm_Ccr=0;
int Motor_R_Pwm_Ccr=0;


/*函数：设置电机A/B速度*/
/*输入：motor - 电机标识，speed - 速度（正负代表方向，正/负向最大为100/-100）*/
/*MORTORA - 电机A，MOTORB - 电机B*/
/*0<speed<100 - 电机正转，-100<speed<0 - 电机反转，speed=0 - 电机停止*/
void Motor_Set(int motor, int speed)
{

    //速度阈值限定
    if(speed>100)
    {
        speed=100;
    }
    else if(speed<-100)
    {
        speed=-100;
    }


    if(motor==MOTORA)
    {
        
        if(speed>0)
        {
            HAL_GPIO_WritePin(MOTOR_L_IN1_PORT,MOTOR_L_IN1_PIN,GPIO_PIN_SET);
            HAL_GPIO_WritePin(MOTOR_L_IN2_PORT,MOTOR_L_IN2_PIN,GPIO_PIN_RESET);

        }
        else if(speed<0)
        {
            HAL_GPIO_WritePin(MOTOR_L_IN1_PORT,MOTOR_L_IN1_PIN,GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_L_IN2_PORT,MOTOR_L_IN2_PIN,GPIO_PIN_SET);

        }
        else
        {
            HAL_GPIO_WritePin(MOTOR_L_IN1_PORT,MOTOR_L_IN1_PIN,GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_L_IN2_PORT,MOTOR_L_IN2_PIN,GPIO_PIN_RESET);

        }
        
        //CCR=(ARR+1)*（目标速度的绝对值/最大速度100）
        Motor_L_Pwm_Ccr=(Motor_Pwm_Arr+1)*abs(speed)/100;

        //CCR阈值限定
        if(Motor_L_Pwm_Ccr>Motor_Pwm_Arr)
        {
            Motor_L_Pwm_Ccr=Motor_Pwm_Arr;

        }

        __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,Motor_L_Pwm_Ccr);

    }
    else if(motor==MOTORB)
    {

        

        if(speed>0)
        {
            HAL_GPIO_WritePin(MOTOR_R_IN1_PORT,MOTOR_R_IN1_PIN,GPIO_PIN_SET);
            HAL_GPIO_WritePin(MOTOR_R_IN2_PORT,MOTOR_R_IN2_PIN,GPIO_PIN_RESET);

        }
        else if(speed<0)
        {
            HAL_GPIO_WritePin(MOTOR_R_IN1_PORT,MOTOR_R_IN1_PIN,GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_R_IN2_PORT,MOTOR_R_IN2_PIN,GPIO_PIN_SET);

        }
        else
        {
            HAL_GPIO_WritePin(MOTOR_R_IN1_PORT,MOTOR_R_IN1_PIN,GPIO_PIN_RESET);
            HAL_GPIO_WritePin(MOTOR_R_IN2_PORT,MOTOR_R_IN2_PIN,GPIO_PIN_RESET);

        }

        Motor_R_Pwm_Ccr=(Motor_Pwm_Arr+1)*abs(speed)/100;

        if(Motor_R_Pwm_Ccr>Motor_Pwm_Arr)
        {
            Motor_R_Pwm_Ccr=Motor_Pwm_Arr;
            
        }
        __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_4,Motor_R_Pwm_Ccr);

    }


}

/*函数：电机测试*/
void Motor_Test(void)
{
    Motor_Set(MOTORA,50);
    HAL_Delay(2000);

    Motor_Set(MOTORB,50); 
    HAL_Delay(2000);
    
    Motor_Set(MOTORA,0);
    HAL_Delay(2000);

    Motor_Set(MOTORB,0);
    HAL_Delay(2000);

    //Motor_Set(MOTORA,-50);
    //HAL_Delay(2000);

    //Motor_Set(MOTORB,-50);
    //HAL_Delay(2000);

   //Motor_Set(MOTORA,0);
    //HAL_Delay(2000);
    
   // Motor_Set(MOTORA,0);
   // HAL_Delay(2000);

}


