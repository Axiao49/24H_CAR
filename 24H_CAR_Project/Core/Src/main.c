/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp_encoder.h"
#include "bsp_font.h"
#include "bsp_oled.h"
#include "bsp_pwm.h"

#include "encoder.h"
#include "motor.h"
#include "mpu6050.h"
#include "bee.h"
#include "oled.h"
#include "uart.h"
#include "gray.h"
#include "angle.h"
#include "pid.h"

#include "params.h"
#include <stdio.h>
#include <string.h>



/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint32_t Uart_BT_Tick=0,Encoder_Tick=0;
uint32_t now=0;
uint32_t Mpu_Tick=0;
uint8_t Task_x = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  Bee_Init();
  bsp_encoder_start();
  OLED_Init();
  bsp_motor_pwm_Init();
  BlueTooth_Init();
  MPU_Init();
  HAL_TIM_Base_Start_IT(&htim2); 
  GyroZ_Bias_Calibrate(SAMPLE_COUNT);
  //开机要水平静置，等待采样去偏，蜂鸣器响后才能下一步
  bee_flag=1;//零偏采样提示
  Speed_PI_Init(&Speed_PI_L,0.3f,0.01f,0.3f);
  Speed_PI_Init(&Speed_PI_R,0.3f,0.02f,0.3f);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  
  while (1)
  {
     Data_Analyse();//不管怎样，要保证蓝牙最先执行，接受最新指令
     
     now=HAL_GetTick();

     /* 每 10ms 更新一次编码器速度，与 ENCODER_PulseTime=0.01f  对应 */
     if(now-Encoder_Tick>=10)
     {
        Encoder_Tick=now;
        Encoder_Data_Update();
        if(Enable_flag==1)
        {
          float actual_speed = -Encoder_Speed_Get(MOTORB);//如果调左轮，这一块的函数的输入值要记得换成MOTORA,Speed_PI_L
          float pwm=Speed_PI_Update(&Speed_PI_R,target_speed,actual_speed);

          Motor_Set(MOTORB,(int)pwm);
        }
        else
        {
          Motor_Set(MOTORB,0);
          Speed_PI_Reset(&Speed_PI_R);
        }
        
     }

     /*每5ms更新一次MPU数据*/
     if(now-Mpu_Tick>=5)
     {
      Mpu_Tick=now;
      MPU_RawData();
     }
     //只要令bee_flag=1或发送BEE，蜂鸣器响500ms,不阻塞，Stop标志位闲着没事写出来的
     if(bee_flag==1) bee_start();
     if(now-bee_tick>=BEE_MS&&bee_WaitToStop==1)  bee_stop();

     /* 每 1 秒回传一次灰度 + 左右轮速度 */
      if(now-Uart_BT_Tick>=1000)//if(now-Uart_BT_Tick>=500)调参时用这个也可以，数据更新显示更快
     {
         Uart_BT_Tick=now;
         BT_SendString();
     }
    
     switch(Task_x)
     {
       case 1:Task_1();break;
       case 2:break;
       case 3:break;
       case 4:break;
       default:break;
     }

 
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
