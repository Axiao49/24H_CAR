#ifndef _CONTROL_PID_H_
#define _CONTROL_PID_H_

#include "main.h"

typedef struct{

    float Kp;
    float Ki;

    //上一次的误差
    float last_error;

    //误差累计值
    float integral;

    //滤波权重
    float fil_weight;
    
    //过滤后的速度
    float fil_speed;
    
    //最后输出值，是pwm的占空比而非速度
    float output;
    float last_output;

    //判断是否是第一次获取实际值
    uint8_t Speed_fil_flag;

}Speed_PI;

extern Speed_PI Speed_PI_L;
extern Speed_PI Speed_PI_R;

void Speed_PI_Init(Speed_PI *pi,float kp,float ki,float fil_weight);
float Speed_PI_Update(Speed_PI *pi,float target_speed,float actual_speed);
void Speed_PI_Reset(Speed_PI *pi);

extern volatile float DP;//调参，调完删掉



#endif
