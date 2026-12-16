#include "params.h"
#include "encoder.h"
#include "motor.h"

typedef struct{

    float Kp;
    float Ki;

    /*上一次的误差*/
    float last_error;

    /*误差累计值*/
    float integral;

    /*滤波权重*/
    float fil_speed_weight;
    /*过滤后的速度*/
    float fil_speed;
    
    /*最后输出值，是pwm的占空比而非速度*/
    float output;
    float last_output;

    /*判断是否是第一次获取实际值*/
    uint8_t Speed_fil_flag;

}Speed_PI;

/*左轮速度PI控制器*/
Speed_PI Speed_PI_L;
/*右轮速度PI控制器*/
Speed_PI Speed_PI_R;

volatile float DP=0.0f;//

/*函数：速度PI控制器内部参数初始化和状态标志位置0*/
/*输入：pi -Speed_PI_L(左轮）/R （右轮）*/
/*     kp - 比例增益,ki - 积分增益，fil_weight - 滤波权重*/
void Speed_PI_Init(Speed_PI *pi,float kp,float ki,float fil_weight)
{

    pi->Kp=kp;
    pi->Ki=ki;

    pi->last_error=0.0f;
    pi->integral=0.0f;

    pi->fil_speed_weight=fil_weight;
    pi->fil_speed=0.0f;
    
    pi->last_output=0.0f;
    pi->output=0.0f;

    pi->Speed_fil_flag=0;
}



float Speed_PI_Update(Speed_PI *pi,float target_speed,float actual_speed)
{
    //1.一阶低通滤波
    if(pi->Speed_fil_flag==0)
    {
        pi->Speed_fil_flag=1;
        /*不过滤，使速度响应更快*/
        pi->fil_speed=actual_speed;

    }
    else
    {
        pi->fil_speed=(1.0f-pi->fil_speed_weight)*pi->fil_speed+pi->fil_speed_weight*actual_speed;
    }

    //2、计算误差
    float error=target_speed-pi->fil_speed;
    
    //3、计算P项增量：Kp*（本次误差-上次误差）
    float Delta_P=pi->Kp*(error-pi->last_error);
    DP=Delta_P;//

    //更新误差值
    pi->last_error=error;

    //4、计算I项积分量；上一次的积分量 +Ki*本次误差
    float last_integral= pi->integral;
    pi->integral= last_integral + pi->Ki*error;
    
    //5，积分限幅判断，防止一直累计
    if(pi->integral>SPEED_I_UPLIMIT)
    {
        pi->integral=SPEED_I_UPLIMIT;

    }
    else if(pi->integral<SPEED_I_LOWLIMIT)
    {
        pi->integral=SPEED_I_LOWLIMIT;

    }

    //6、计算I项增量：现在积分量-上一次积分量
    float Delta_I= pi->integral-last_integral;

    //7、输出PWM占空比：上一次的输出+P项增量+I项增量
    pi->last_output=pi->output;
    pi->output = pi->last_output+Delta_P+Delta_I;

    //8、判断输出是否到达最大并限制I项继续积分，防止后续速度变化后响应过慢
    if((pi->output >PWM_OUTPUT_UPLIMIT && Delta_I>0.0f) || (pi->output<PWM_OUTPUT_LOWLIMIT && Delta_I<0.0f))
    {
        pi->integral=last_integral;
        Delta_I=0.0f;
        /*超过后重新计算输出值：上一次的输出值+P项增量*/
        pi->output=pi->last_output+Delta_P;
    }

    //9、判断输出值是否超过限定范围
    if(pi->output>PWM_OUTPUT_UPLIMIT)
    {
        pi->output=PWM_OUTPUT_UPLIMIT;
    }
    else if(pi->output<PWM_OUTPUT_LOWLIMIT)
    {
        pi->output=PWM_OUTPUT_LOWLIMIT;
    }
 
   return pi->output;
    
}

/*函数：重置PI控制器里的相关参数和标志位（不包括Ki,Kp,fil_weight)*/
/*输入：pi -Speed_PI_L(左轮）/R （右轮）*/
void Speed_PI_Reset(Speed_PI *pi)
{

    pi->last_error=0.0f;;

    pi->integral=0.0f;

    pi->fil_speed=0.0f;
    
    pi->output=0.0f;
    pi->last_output=0.0f;

    pi->Speed_fil_flag=0;


}




