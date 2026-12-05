#ifndef _DEVICE_ENCODER_H_
#define _DEVICE_ENCODER_H_

#include "main.h"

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


void Encoder_Data_Update(void);
void Encoder_Data_Clear(void);
float Encoder_Speed_Get(int Motor);
float Encoder_Distance_Get(int Motor);
void Encoder_Test(void);

#endif
