#include "main.h"

#include "params.h"
#include "motor.h"//测试串口
#include "encoder.h"//测
#include "uart.h"
#include <string.h>
#include <stdio.h>
#include<gray.h>
#include "mpu6050.h"
#include "bee.h"
#include "angle.h"


volatile int rx_data=0;//接收单个字节
char rx_buffer[Buffer_Size]={0};//接收整个命令
uint8_t rxdata_length=0;//已接收数据的长度
volatile uint8_t rxfin_flag=0;//判断接收完成标志位（1-接收完成；0-未完成）


/*函数：开启UART接收数据中断模式*/
void BlueTooth_Init(void)
{

    HAL_UART_Receive_IT(&huart_bluetooth,(uint8_t*)&rx_data,1);

}


/*函数：UART接收完成回调函数*/
/*规定帧尾为\r\n，即接收到\r\n时认为接收完成*/
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    //判断是否可读取数据
    if(huart->Instance==USART1)
    {
        //判断是否命令解析完成
        //如果解析完成
        if(rxfin_flag==0)
        {
            //判断接收的字符是否为"\r" "\n"
            //如果不是
            if(rx_data!='\n'&&rx_data!='\r')
            {
                if(rxdata_length<Buffer_Size-1)
                {
                    rx_buffer[rxdata_length]=rx_data;
                    rxdata_length++;
                }
                else
                {
                    rx_buffer[rxdata_length]='\0';
                    rxdata_length=0;
                    rxfin_flag=1;
                }
            }
            else
            {
                //判断是否为空指令
                //如果不是
                if(rxdata_length>0)
                {
                    rx_buffer[rxdata_length]='\0';
                    rxdata_length=0;
                    rxfin_flag=1;
                }
                //如果是，则忽略空指令，不置标志位为1
            }
    
        }

        HAL_UART_Receive_IT(&huart_bluetooth,(uint8_t*)&rx_data,1);//再次开启接收中断


    }
    

}



/*函数：解析UART接收到命令的内容*/
void Data_Analyse(void)
{
    //判断数据是否接收完成
    //如果是
    if(rxfin_flag==1)
    {
        //这里很多是测试代码，核心是T1~4,STOP避险
        if(strcmp(rx_buffer,"GO")==0)
        {
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"GO,OK\n",6);
            Motor_Set(MOTORA,25);
            Motor_Set(MOTORB,25);
        }
        else if(strcmp(rx_buffer,"T1")==0)
        {
            Task_x=1;
            Encoder_Data_Clear();
            Angle_Z_Clear();
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"T1,OK\n",6);
            Motor_Set(MOTORA,SPEED_L_INIT);
            Motor_Set(MOTORB,SPEED_R_INIT);
        }
        else if(strcmp(rx_buffer,"T2")==0)
        {
            Task_x=2;
            Encoder_Data_Clear();
            Angle_Z_Clear();
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"T2,OK\n",6);
        }
        else if(strcmp(rx_buffer,"T3")==0)
        {
            Task_x=3;
            Encoder_Data_Clear();
            Angle_Z_Clear();
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"T3,OK\n",6);
        }
        else if(strcmp(rx_buffer,"T4")==0)
        {
            Task_x=4;
            Encoder_Data_Clear();
            Angle_Z_Clear();
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"T4,OK\n",6);
        }
        else if(strcmp(rx_buffer,"HALF")==0)
        {
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"HALF,OK\n",8);
            Motor_Set(MOTORA,50);
            Motor_Set(MOTORB,50);
        }
        else if(strcmp(rx_buffer,"MAX")==0)
        {
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"MAX,OK\n",7);
            Motor_Set(MOTORA,100);
            Motor_Set(MOTORB,100);
        }
        else if(strcmp(rx_buffer,"STOP")==0)
        {
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"STOP,OK\n",8);
            Motor_Set(MOTORA,0);
            Motor_Set(MOTORB,0);
        }
        else if(strcmp(rx_buffer,"BEE")==0)
        {
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"BEEEEE\n",7);
            bee_flag=1;
        }
         else if(strcmp(rx_buffer,"CLEAR")==0)
        {
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"CLEAR,OK\n",9);
            Encoder_Data_Clear();
        }
        else if(strcmp(rx_buffer,"GOOO")==0)
        {
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"GOOO,OK\n",8);
            Motor_Set(MOTORA,50);
            Motor_Set(MOTORB,50);
        }
        else
        {
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"ERROR\n",6);
        }

        //标志位置0也代表命令解析完成
        rxfin_flag=0;

    }
    
    }

void BT_SendString(void){
        int speed_l = (int)(Encoder_Speed_Get(MOTORA));
        int speed_r = -(int)(Encoder_Speed_Get(MOTORB));//注意正负号
        int distance_l = (int)(Encoder_Distance_Get(MOTORA));
        int distance_r = (int)(Encoder_Distance_Get(MOTORB));
        static char buffer[200]={0};
        uint8_t Gray= Gray_Data_Get();
        /* Z 轴角速度去零偏：原始值 - 零偏（零偏带符号，直接相减保留正负） */
        const int gyro_z_debias = (int)((float)Mpu_Data.Gyro_Z - GyroZ_Bias_Get());
        //sprintf(buffer,"L:%d, R:%d\r\n Accel_X:%d, Accel_Y:%d, Accel_Z:%d\r\n Gyro_X:%d, Gyro_Y:%d, Gyro_Z:%d\r\n Gray:%d\r\n",l,r,Mpu_Data.Accel_X,Mpu_Data.Accel_Y,Mpu_Data.Accel_Z,Mpu_Data.Gyro_X,Mpu_Data.Gyro_Y,Mpu_Data.Gyro_Z,Gray);
        sprintf(buffer,"Speed   L:%d, R:%d\r\nDistance L:%d, R:%d\r\n Gyro_Z:%d  Gray:%d\r\n",speed_l,speed_r,distance_l,distance_r,gyro_z_debias,Gray);
        HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t*)buffer,strlen(buffer));
}







