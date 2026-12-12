#include "main.h"
#include <stdio.h>
#include <string.h>

#include "tim.h"
#include "stdlib.h"

#include "encoder.h"
#include "params.h"
#include "motor.h"
#include "uart.h"//

/*左/右编码器目前的脉冲数*/
volatile uint16_t Encoder_L_Current=0;
volatile uint16_t Encoder_R_Current=0;

/*左/右编码器上一次更新后的脉冲数*/
volatile uint16_t Encoder_L_Last=0;
volatile uint16_t Encoder_R_Last=0;

/*左/右编码器脉冲数变化量*/
volatile int Encoder_L_Delta=0;
volatile int Encoder_R_Delta=0;

/*左/右编码器总脉冲数*/
volatile int Encoder_L_Total=0;
volatile int Encoder_R_Total=0;

/*左/右轮子速度*/
volatile float Speed_L=0;
volatile float Speed_R=0;

/*左/右轮子行驶距离*/
volatile float Distance_L=0;
volatile float Distance_R=0;

//设立数组，接收所有要打印的数据
static char buffer[100]={0};

/*函数：更新编码器数据*/
void Encoder_Data_Update(void)
{
    //获取编码器当前脉冲数
    Encoder_L_Current=(uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    Encoder_R_Current=(uint16_t)__HAL_TIM_GET_COUNTER(&htim4);

    //计算得出一个周期（ENCODER_PulseTime 0.01f）内的脉冲数
    Encoder_L_Delta=(int16_t)(uint16_t)(Encoder_L_Current-Encoder_L_Last);
    Encoder_R_Delta=(int16_t)(uint16_t)(Encoder_R_Current-Encoder_R_Last);

    //更新脉冲数的记录
    Encoder_L_Last=Encoder_L_Current;
    Encoder_R_Last=Encoder_R_Current;

    //总脉冲数取差值的绝对值(不带方向)
    Encoder_L_Total+=abs(Encoder_L_Delta);
    Encoder_R_Total+=abs(Encoder_R_Delta);
    

    //速度=(一个周期的脉冲数/车轮转一圈的脉冲数)*车轮周长/一个周期
    Speed_L=(float)Encoder_L_Delta/ENCODER_PerRound_Pulse*WHEEL_C/ENCODER_PulseTime;
    Speed_R=(float)Encoder_R_Delta/ENCODER_PerRound_Pulse*WHEEL_C/ENCODER_PulseTime;

    //里程=（总脉冲数/车轮转一圈的脉冲数）*车轮周长
    Distance_L=(float)Encoder_L_Total/ENCODER_PerRound_Pulse*WHEEL_C;
    Distance_R=(float)Encoder_R_Total/ENCODER_PerRound_Pulse*WHEEL_C;



}

/*函数：清除编码器数据*/
void Encoder_Data_Clear(void)
{
    //清除硬件计时
    __HAL_TIM_SetCounter(&htim3,0);
    __HAL_TIM_SetCounter(&htim4,0);

    //清除软件计时
    Encoder_L_Current=0;
    Encoder_R_Current=0;

    Encoder_L_Last=0;
    Encoder_R_Last=0;

    Encoder_L_Delta=0;
    Encoder_R_Delta=0;

    Encoder_L_Total=0;
    Encoder_R_Total=0;

    Speed_L=0;
    Speed_R=0;

    Distance_L=0;
    Distance_R=0;
}


/*函数：获取电机速度*/
/*输入：Motor - MOTORA 电机A/ MOTORB 电机B*/
/*输出：Speed_L - 左轮的速度/ Speed_R 右轮的速度*/
float Encoder_Speed_Get(int Motor)
{
    if(Motor==MOTORA)
    {
        return Speed_L;
    }
    else if(Motor==MOTORB)
    {
        return Speed_R;
    }

    //输入值错误
    return 0;
}

/*函数：获取行走里程（还未能识别方向）*/
/*输入：Motor - MOTORA 电机A/ MOTORB 电机B*/
/*输出：Distance_L - 左轮的里程/ Distance_R 右轮的里程*/
float Encoder_Distance_Get(int Motor)
{
    if(Motor==MOTORA)
    {
        return Distance_L;
    }
    else if(Motor==MOTORB)
    {
        return Distance_R;
    }

    //输入值错误
    return 0;
}

/*函数：编码器功能测试，包含测量减速比*/
void Encoder_Test(void)
{

        

        // //获取左右轮子总脉冲数（测量轮子转一圈的脉冲数，需搭配 函数 Encoder_Data_Clear使用）
        // int total_encoderL=(int16_t)__HAL_TIM_GET_COUNTER(&htim3);
        // int total_encoderR=(int16_t)__HAL_TIM_GET_COUNTER(&htim4);

        //获取速度/里程数据
        float speedA=Encoder_Speed_Get(MOTORA);
        float speedB=Encoder_Speed_Get(MOTORB);
        float distanceA=Encoder_Distance_Get(MOTORA);
        float distanceB=Encoder_Distance_Get(MOTORB);

       
        
        // //将数据传入数组（测量车轮转一圈的脉冲数）
        // sprintf(buffer,"total_encoderL:%d,  total_encoderR:%d\r\n",total_encoderL,total_encoderR);
        
        // //向串口传输
        // HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t*)buffer,strlen(buffer));


        //将数据传入数组（测试编码器运行）
        // sprintf(buffer,"speedA:%.2f,speedB:%.2f,distanceA:%.2f,distanceB:%.2f",speedA,speedB,distanceA,distanceB);
        sprintf(buffer,"speedA:%d.%02d, speedB:%d.%02d\r\n, distanceA:%d.%02d, distanceB:%d.%02d\r\n",(int)speedA,(int)(speedA*100)%100,(int)speedB,(int)(speedB*100)%100,(int)distanceA,(int)(distanceA*100)%100,(int)distanceB,(int)(distanceB*100)%100);
        //向串口传输
        HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t*)buffer,strlen(buffer));

}


