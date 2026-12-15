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
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "control.h"
#include "menu.h"
#include "serial.h"
#include "imu.h"
#include "task.h"
#include "vofa.h"
#include "mode.h"
#include "key.h"
#include "oled.h"
#include <stdio.h>


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MAIN_KEY_TEST	1	//1=按键测试模式(只刷OLED,不跑菜单/电机),0=正常

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#if !MAIN_KEY_TEST
static uint8_t s_uart_show[2][17] = {"waiting...","\0"};
static uint32_t s_vofa_ms = 0;		//VOFA发送节拍
static void Main_UartShow(void)
{
	uint8_t buf[SERIAL_ROW_LENGTH];
	uint8_t i,n;

	if(!Serial_GetPacket((char *)buf)) return;
	Control_ParseParam((char *)buf);	//参数命令先解析,普通文本会被忽略
	for(i=0;i<17;i++) s_uart_show[1][i]=s_uart_show[0][i];
	for(n=0;n<16 && buf[n]!='\0';n++) s_uart_show[0][n]=buf[n];
	for(;n<16;n++) s_uart_show[0][n]=' ';
	s_uart_show[0][16]='\0';
	Menu_SetUartLine(s_uart_show[0],s_uart_show[1]);
}
//VOFA调试输出:50ms一帧,组装数据后交vofa发送
static void Main_VofaShow(void)
{
	if(HAL_GetTick()-s_vofa_ms < 50) return;
	s_vofa_ms = HAL_GetTick();
	VOFA_Send(IMU_GetYaw(),Control_GetAngleTarget(),
	          Control_GetTargetLeft(),Control_GetTargetRight(),
	          Control_GetActualLeft(),Control_GetActualRight(),
	          Mode_GetFlag(),Mode_Get());
}
#endif


#if MAIN_KEY_TEST
//按键测试:每200ms在OLED刷新PB11/PC13原始电平与Key_Scan按下计数
static void Main_KeyTest(void)
{
	static uint32_t cnt_pb11 = 0, cnt_pc13 = 0;
	static uint32_t tick = 0;
	static uint8_t  last_key = 0;
	uint8_t key = Key_Scan();
	uint8_t pb  = (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11) == GPIO_PIN_SET) ? 1 : 0;
	uint8_t pc  = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_13) == GPIO_PIN_SET) ? 1 : 0;
	char line[20];

	if(key & KEY_PB11) cnt_pb11++;
	if(key & KEY_PC13) cnt_pc13++;
	if(key) last_key = key;

	if(HAL_GetTick() - tick < 200) return;
	tick = HAL_GetTick();

	OLED_ClearRAM();
	OLED_ShowStr(0, 0,  (uint8_t *)"KEY TEST", 2);
	snprintf(line, sizeof(line), "PB11:%d C:%04lu", pb, (unsigned long)cnt_pb11);
	OLED_ShowStr(0, 16, (uint8_t *)line, 2);
	snprintf(line, sizeof(line), "PC13:%d C:%04lu", pc, (unsigned long)cnt_pc13);
	OLED_ShowStr(0, 32, (uint8_t *)line, 2);
	snprintf(line, sizeof(line), "KEY:0x%02X", last_key);
	OLED_ShowStr(0, 48, (uint8_t *)line, 2);
	OLED_RefreshRAM();
}
#endif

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
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  Control_Init();
  Serial_Init();
  IMU_Init();
  Task_Init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    //10ms调度标志由SysTick置位,闭环任务在此执行
   if(g_control_flag)
	{
#if MAIN_KEY_TEST
		g_control_flag = 0;
		Main_KeyTest();		//按键测试:只刷OLED,不跑菜单与电机控制
#else
		IMU_Accel acc;
		g_control_flag = 0;
		Main_UartShow();
		IMU_GetAccel(&acc);
		Menu_SetAccel(acc.z);
		Menu_SetYaw(IMU_GetYaw());
		Menu_Task();
		Main_VofaShow();

		//菜单实测阶段:只在主菜单页跑闭环,进子页后电机不动
		if(Menu_GetPage() == MENU_PAGE_MAIN)
		{
			Task_Task();
			Control_Task();
		}
#endif
	}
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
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
