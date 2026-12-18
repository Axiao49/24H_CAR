#include "main.h"
#include "params.h"
#include "encoder.h"
#include "motor.h"
#include "pid.h"
#include "uart.h"



/*函数：控制小车速度*/
/*输入值：pi - 控制器，target_speed - 目标速度（100cm/s以内）*/
void Speed_Control(Speed_PI *pi,float target_speed)
{

    float actual_speed = Encoder_Speed_Get(pi->motor_id);

    int pwm=Speed_PI_Update(pi,target_speed,actual_speed);

    Motor_Set(pi->motor_id,pwm);
}


/*函数：给串口发TS命令用的。什么时候用不上就可以去掉*/
void Speed_Task (float TS)
{

    if(Enable_flag !=1)
    {
        return;
    }

    Speed_Control(&Speed_PI_L,TS);
    Speed_Control(&Speed_PI_R,TS);


}

