#ifndef _CONTROL_PID_H_
#define _CONTROL_PID_H_

#include "main.h"

typedef struct{

    float Kp;
    float Ki;

    float last_error;

    float integral;

    float fil_weight;
    float fil_speed;

    float output;


}Speed_PI;

extern Speed_PI Speed_PI_L;
extern Speed_PI Speed_PI_R;

void Speed_PI_Init(Speed_PI *pi,float kp,float ki,float fil_weight);
float Speed_PI_Update(Speed_PI *pi,float target_speed,float actual_speed);
void Speed_PI_Reset(Speed_PI *pi);

extern volatile float DP;//调参，调完删掉



#endif
