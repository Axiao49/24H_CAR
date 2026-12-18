#include "main.h"
#include "pid.h"
#include "params.h"
#include "motor.h"
#include "encoder.h"
#include "uart.h"
#include "string.h"
#include "stdio.h"
#include "stdlib.h"
#include "gray.h"
#include "mpu6050.h"
#include "bee.h"
#include "angle.h"
#include "task.h"


volatile uint8_t rx_data=0;//接收单个字节（串口一次只收 1 字节，用 uint8_t 即可）
char rx_buffer[Buffer_Size]={0};//接收整个命令
uint8_t rxdata_length=0;//已接收数据的长度
volatile uint8_t rxfin_flag=0;//判断接收完成标志位（1-接收完成；0-未完成）

/*调参*/
volatile uint8_t Enable_flag=1;//电机重新启动标志位
volatile float Target_Speed=0.0f;//目标速度

/*函数：开启UART接收数据中断模式*/
void BlueTooth_Init(void)
{

    HAL_UART_Receive_IT(&huart_bluetooth,(uint8_t*)&rx_data,1);  /* 强转去掉 volatile 以匹配 HAL 参数 */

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

        HAL_UART_Receive_IT(&huart_bluetooth,(uint8_t*)&rx_data,1);  /* 强转去掉 volatile 以匹配 HAL 参数 *///再次开启接收中断


    }
    

}



/*函数：解析UART接收到命令的内容*/
void Data_Analyse(void)
{
    //判断数据是否接收完成
    //如果是
    if(rxfin_flag==1)
    {

        //T1~4,STOP,RESTART,HELP,BEE,CLEAR,LKP,RKP,LKI,RKI,TS,LRESET,RRESET
        if(strcmp(rx_buffer,"T1")==0)
        {
            Task_x=1;
            Task_Reset();
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"T1,OK\n",6);
        }
        else if(strcmp(rx_buffer,"T2")==0)
        {
            Task_x=2;
            Task_Reset();
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"T2,OK\n",6);
        }
        else if(strcmp(rx_buffer,"T3")==0)
        {
            Task_x=3;
            Task_Reset();
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"T3,OK\n",6);
        }
        else if(strcmp(rx_buffer,"T4")==0)
        {
            Task_x=4;
            Task_Reset();
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"T4,OK\n",6);
        }
        else if(strcmp(rx_buffer,"STOP")==0)
        {
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"STOP,OK\n",8);
            Car_Stop();
            Task_x=0;

            Target_Speed=0;

            Speed_PI_Reset(&Speed_PI_L);
            Speed_PI_Reset(&Speed_PI_R);
            
            Enable_flag=0;
        }
        else if(strcmp(rx_buffer,"RESTART")==0)
        {
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"RESTART,OK\n",11);
            Enable_flag=1;
        }
        else if(strcmp(rx_buffer,"BEE")==0)
        {
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"BEEEEE\n",7);
            bee_flag=1;
        }
         else if(strcmp(rx_buffer,"CLEAR")==0)
        {
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"ENCODER_CLEAR,OK\n",17);
            Encoder_Data_Clear();
        }
        // else if(strncmp(rx_buffer,"LKP",3)==0)//调参
        // {
        //     int kp=0;
        //     if(sscanf(rx_buffer,"LKP=%d",&kp)==1)
        //     {
        //         Speed_PI_L.Kp=(float)kp/1000.0f;
        //         HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"LKP,OK\n",7);
        //     }
            
        // }
        // else if(strncmp(rx_buffer,"RKP",3)==0)
        // {
        //     int kp=0;
        //     if(sscanf(rx_buffer,"RKP=%d",&kp)==1)
        //     {
        //         Speed_PI_R.Kp=(float)kp/1000.0f;
        //         HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"RKP,OK\n",7);

        //     }
            
        // }
        // else if(strncmp(rx_buffer,"LKI",3)==0)
        // {
        //     int ki=0;
        //     if(sscanf(rx_buffer,"LKI=%d",&ki)==1)
        //     {
        //         Speed_PI_L.Ki=(float)ki/1000.0f;
        //         HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"LKI,OK\n",7);      
        //     }
            
        // }
        // else if(strncmp(rx_buffer,"RKI",3)==0)
        // {
        //     int ki=0;
        //     if(sscanf(rx_buffer,"RKI=%d",&ki)==1)
        //     {
        //         Speed_PI_R.Ki=(float)ki/1000.0f;
        //         HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"RKI,OK\n",7);    
        //     }
               
        // }
        //  else if(strncmp(rx_buffer,"LA",2)==0)
        // {
        //     int la=0;
        //     if(sscanf(rx_buffer,"LA=%d",&la)==1)
        //     {
        //         Speed_PI_L.fil_weight=(float)la/10.0f;
        //         HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"LA,OK\n",6);
        //     }
            
        // }
        // else if(strncmp(rx_buffer,"RA",2)==0)
        // {
        //     int ra=0;
        //     if(sscanf(rx_buffer,"RA=%d",&ra)==1)
        //     {
        //         Speed_PI_R.fil_weight=(float)ra/10.0f;
        //         HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"RA,OK\n",6);
        //     }
            
        // }
        else if(strncmp(rx_buffer,"TS",2)==0)
        {
            int speed=0;
            if(sscanf(rx_buffer,"TS=%d",&speed)==1)
            {
                Target_Speed=(float)speed;
                Speed_Task(Target_Speed);
                HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"TS,OK\n",6);    
            }
               
        }
        else if(strcmp(rx_buffer,"LRESET")==0)
        {
            Speed_PI_Reset(&Speed_PI_L);
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"SPEED_PI_L,RESET,OK\n",20);
        }
        else if(strcmp(rx_buffer,"RRESET")==0)
        {
            Speed_PI_Reset(&Speed_PI_R);
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"SPEED_PI_R,RESET,OK\n",20);
        }
        else if(strcmp(rx_buffer,"HELP")==0)
        {
            HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t *)"RESTART,CLEAR,TS=,LRESET,RRESET\n",32);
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
        int speed_r = (int)(Encoder_Speed_Get(MOTORB));
        int distance_l = (int)(Encoder_Distance_Get(MOTORA));
        int distance_r = (int)(Encoder_Distance_Get(MOTORB));
        int gyro_z_debias;
        static char buffer[200]={0};
        static char gray_str[9]={0};                  /* 8 位二进制字符 + '\0' */
        uint8_t Gray = Gray_Data_Get();
        Gray_Data_Trans_Str(Gray, gray_str);     /* 0xDD -> "11011101" */
        /* Z 轴角速度去零偏：原始值 - 零偏（零偏带符号，直接相减保留正负） */
        gyro_z_debias = (int)((float)Mpu_Data.Gyro_Z - GyroZ_Bias_Get());
        //sprintf(buffer,"L:%d, R:%d\r\n Accel_X:%d, Accel_Y:%d, Accel_Z:%d\r\n Gyro_X:%d, Gyro_Y:%d, Gyro_Z:%d\r\n Gray:%d\r\n",l,r,Mpu_Data.Accel_X,Mpu_Data.Accel_Y,Mpu_Data.Accel_Z,Mpu_Data.Gyro_X,Mpu_Data.Gyro_Y,Mpu_Data.Gyro_Z,Gray);
        sprintf(buffer,"Speed   L:%d, R:%d\r\nDistance L:%d, R:%d\r\n Gyro_Z:%d  Gray:%s\r\n",speed_l,speed_r,distance_l,distance_r,gyro_z_debias,gray_str);
        /*用于调左轮参数，DP为Delta_P，TS为目标速度*/
        // sprintf(buffer,"Speed   L:%d.%02d,,output L:%d.%02d\r\n, TS=%d,fil_speed=%d.%02d\r\n,Kp=%d.%02d,Ki=%d.%02d,La=0.%01d\r\n",(int)speed_l,(int)(speed_l*100)%100,(int)Speed_PI_L.output,(int)(Speed_PI_L.output*100)%100,(int)target_speed,(int)Speed_PI_L.fil_speed,(int)(Speed_PI_L.fil_speed*100)%100,(int)Speed_PI_L.Kp,(int)(Speed_PI_L.Kp*100)%100,(int)Speed_PI_L.Ki,(int)(Speed_PI_L.Ki*100)%100,(int)(Speed_PI_L.fil_weight*10)%10);
        /*调右轮*/
        //  sprintf(buffer,"Speed   R:%d.%02d,,output R:%d.%02d\r\n, TS=%d,fil_speed=%d.%02d\r\n,Kp=%d.%02d,Ki=%d.%02d,Ra=0.%01d\r\n",(int)speed_r,(int)(speed_r*100)%100,(int)Speed_PI_R.output,(int)(Speed_PI_R.output*100)%100,(int)target_speed,(int)Speed_PI_R.fil_speed,(int)(Speed_PI_R.fil_speed*100)%100,(int)Speed_PI_R.Kp,(int)(Speed_PI_R.Kp*100)%100,(int)Speed_PI_R.Ki,(int)(Speed_PI_R.Ki*100)%100,(int)(Speed_PI_R.fil_weight*10)%10);

        HAL_UART_Transmit_IT(&huart_bluetooth,(uint8_t*)buffer,strlen(buffer));
}

