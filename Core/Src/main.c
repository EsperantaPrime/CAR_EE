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
#include "sys.h"	//任务调度入口:状态机+任务表
#include "oled.h"	//OLED显示(电机测试)
#include "encoder.h"	//编码器
#include "motor.h"	//电机
#include "pid.h"	//速度环PID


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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
//原串口/VOFA等函数迁移到 Core/Ctrl/sys.c 的任务里,由 SysRun() 调度
//---- 电机闭环测试临时代码:10ms速度环+OLED实时显示,标定完恢复SysInit/SysRun ----
#define TEST_TGT_L		20		//左轮目标速度,脉冲/10ms
#define TEST_TGT_R		20		//右轮目标速度,脉冲/10ms
#define TEST_KP			5.0f	//速度环Kp
#define TEST_KI			2.0f	//速度环Ki
#define TEST_KD			0.0f	//速度环Kd(编码器计数噪声大,先用0)
#define TEST_PWM_MAX	300		//输出限幅,防满速
#define TEST_PERIOD		0.01f	//控制周期,与10ms一致
#define TEST_SHOW_MS	300		//OLED刷新周期ms

static PID g_test_pid_l;			//左轮PID
static PID g_test_pid_r;			//右轮PID
static int16_t g_test_act_l = 0;	//左轮实测,脉冲/10ms
static int16_t g_test_act_r = 0;	//右轮实测,脉冲/10ms
static int16_t g_test_pwm_l = 0;	//左轮PID输出
static int16_t g_test_pwm_r = 0;	//右轮PID输出

//有符号整数转字符(不用printf,省flash)
static char *Dbg_PutInt(char *p,int32_t v)
{
	char tmp[11];
	uint8_t n = 0;
	uint32_t u;

	if(v < 0){ *p++='-'; u = (uint32_t)(-v); }
	else u = (uint32_t)v;
	do
	{
		tmp[n++] = (char)('0' + u%10);
		u /= 10;
	}while(u);
	while(n > 0) *p++ = tmp[--n];
	return p;
}

static char *Dbg_PutStr(char *p,const char *s)
{
	while(*s) *p++ = *s++;
	return p;
}

//10ms一次:读编码器->PID->写PWM
static void MotorTest_Step(void)
{
	float pwmL,pwmR;
	int16_t cntL,cntR;

	cntL = Encoder_ReadClear(left);		//左轮本拍脉冲(已取反,前进为正)
	cntR = Encoder_ReadClear(right);	//右轮本拍脉冲
	g_test_act_l = cntL;
	g_test_act_r = cntR;

	pwmL = PID_Calc(&g_test_pid_l,(float)TEST_TGT_L,(float)cntL,TEST_PERIOD);
	pwmR = PID_Calc(&g_test_pid_r,(float)TEST_TGT_R,(float)cntR,TEST_PERIOD);
	g_test_pwm_l = (int16_t)pwmL;
	g_test_pwm_r = (int16_t)pwmR;

	Motor_SetPWM(g_test_pwm_l,g_test_pwm_r);
}

//OLED显示:目标/实测/输出/误差,8x16四行
static void MotorTest_Show(void)
{
	char buf[24];
	char *p;

	OLED_ClearRAM();

	p=buf; p=Dbg_PutStr(p,"Tg ");
	p=Dbg_PutInt(p,TEST_TGT_L); *p++=',';
	p=Dbg_PutInt(p,TEST_TGT_R); *p='\0';
	OLED_ShowStr(0,0,(uint8_t *)buf,2);

	p=buf; p=Dbg_PutStr(p,"Act ");
	p=Dbg_PutInt(p,g_test_act_l); *p++=',';
	p=Dbg_PutInt(p,g_test_act_r); *p='\0';
	OLED_ShowStr(0,16,(uint8_t *)buf,2);

	p=buf; p=Dbg_PutStr(p,"Pwm ");
	p=Dbg_PutInt(p,g_test_pwm_l); *p++=',';
	p=Dbg_PutInt(p,g_test_pwm_r); *p='\0';
	OLED_ShowStr(0,32,(uint8_t *)buf,2);

	p=buf; p=Dbg_PutStr(p,"Er ");
	p=Dbg_PutInt(p,(int32_t)TEST_TGT_L - g_test_act_l); *p++=',';
	p=Dbg_PutInt(p,(int32_t)TEST_TGT_R - g_test_act_r); *p='\0';
	OLED_ShowStr(0,48,(uint8_t *)buf,2);

	OLED_RefreshRAM();
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  uint32_t last_ctrl = 0;	//上次速度环时刻
  uint32_t last_show = 0;	//上次刷屏时刻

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
  //SysInit();	//原完整功能入口暂时注释,电机闭环测试完恢复
  OLED_Init();							//OLED初始化
  HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_3);	//左轮PWM
  HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_4);	//右轮PWM
  Encoder_Init();						//启动两路编码器计数
  PID_Init(&g_test_pid_l,TEST_KP,TEST_KI,TEST_KD,0.0f,0.0f,TEST_PWM_MAX);
  PID_Init(&g_test_pid_r,TEST_KP,TEST_KI,TEST_KD,0.0f,0.0f,TEST_PWM_MAX);
  Motor_SetPWM(0,0);					//上电先刹车
  HAL_Delay(1000);						//刹车1s,给放稳小车的时间
  last_ctrl = HAL_GetTick();
  last_show = last_ctrl;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    //SysRun();	//原调度入口暂时注释,电机闭环测试完恢复
    if(HAL_GetTick()-last_ctrl >= 10)	//10ms速度环节拍
    {
      last_ctrl = HAL_GetTick();
      MotorTest_Step();
    }
    if(HAL_GetTick()-last_show >= TEST_SHOW_MS)	//300ms刷屏
    {
      last_show = HAL_GetTick();
      MotorTest_Show();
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
