#ifndef _DEVICE_ENCODER_H_
#define _DEVICE_ENCODER_H_

#include "main.h"



void Encoder_Data_Update(void);
void Encoder_Data_Clear(void);
float Encoder_Speed_Get(int Motor);
float Encoder_Distance_Get(int Motor);
// void Encoder_Test(void);

#endif
