#include "main.h"
#include "stdio.h"
#include "string.h"
#include "math.h"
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

/*左/右编码器脉冲数变化量：一个 10ms 周期内只有几个脉冲，int16_t 足够且明确带符号*/
volatile int16_t Encoder_L_Delta=0;
volatile int16_t Encoder_R_Delta=0;

/*左/右编码器总脉冲数：持续累加，用 32 位避免长时间运行溢出*/
volatile int32_t Encoder_L_Total=0;
volatile int32_t Encoder_R_Total=0;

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

    //计算一个周期内的脉冲数差值（带符号）：
    //两个 uint16_t 相减先按无符号回绕，再转 int16_t 还原成负数，从而正确处理定时器计数回绕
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
        return -Speed_R;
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

/*函数：把一个带符号浮点数拆成"整数部分"和"两位小数部分"，供 %d.%02d 打印*/
/*说明：不能用 (int)(x*100)%100 —— 负数时会得到 -50 这种负的小数部分，出现 "-1.-50" */
/*     先用 fabsf 取绝对值再拆分，符号只由整数部分保留 */
static void Float_Split(float value, int *integer, int *decimal)
{
    *integer = (int)value;                              /* 向零取整，符号在这里 */
    *decimal = (int)(fabsf(value - (float)(*integer)) * 100.0f);  /* 小数部分取绝对值 */
}

/*函数：编码器功能测试，包含测量减速比*/
void Encoder_Test(void)
{
        //获取速度/里程数据
        float speedA=Encoder_Speed_Get(MOTORA);
        float speedB=Encoder_Speed_Get(MOTORB);
        float distanceA=Encoder_Distance_Get(MOTORA);
        float distanceB=Encoder_Distance_Get(MOTORB);

        int sa_i, sa_d, sb_i, sb_d, da_i, da_d, db_i, db_d;

        Float_Split(speedA,   &sa_i, &sa_d);
        Float_Split(speedB,   &sb_i, &sb_d);
        Float_Split(distanceA,&da_i, &da_d);
        Float_Split(distanceB,&db_i, &db_d);

        sprintf(buffer,"speedA:%d.%02d, speedB:%d.%02d\r\n, distanceA:%d.%02d, distanceB:%d.%02d\r\n",
                sa_i,sa_d, sb_i,sb_d, da_i,da_d, db_i,db_d);

        //向串口传输
        HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t*)buffer,strlen(buffer));
}


