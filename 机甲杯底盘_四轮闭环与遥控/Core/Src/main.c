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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include <stdlib.h>
#include <string.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
    float Errorintegral;
    float LastError;
    uint8_t hasLastError;
    float OUT;
} WheelPidState;

typedef struct
{
    float Kp;
    float Ki;
    float Kd;
} PIDConfig;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */

static volatile uint16_t nowm1EncoderCount = 0U;
static volatile int32_t m1DeltaCount = 0;
static volatile float m1Rpm = 0.0f;
static volatile float m1TargetRpm = 0.0f;
static volatile float m1Error = 0.0f;
static volatile float m1Out = 0.0f;

static volatile uint16_t nowm2EncoderCount = 0U;
static volatile int32_t m2DeltaCount = 0;
static volatile float m2Rpm = 0.0f;
static volatile float m2TargetRpm = 0.0f;
static volatile float m2Out = 0.0f;

static volatile uint16_t nowm3EncoderCount = 0U;
static volatile int32_t m3DeltaCount = 0;
static volatile float m3Rpm = 0.0f;
static volatile float m3TargetRpm = 0.0f;
static volatile float m3Out = 0.0f;

static volatile uint16_t nowm4EncoderCount = 0U;
static volatile int32_t m4DeltaCount = 0;
static volatile float m4Rpm = 0.0f;
static volatile float m4TargetRpm = 0.0f;
static volatile float m4Out = 0.0f;


static volatile PIDConfig pidConfig[4] =
{
    {1.0f, 0.7f, 0.0f},
    {1.0f, 0.7f, 0.0f},
    {1.0f, 0.7f, 0.0f},
    {1.0f, 0.7f, 0.0f}
};

//Rpm限制
static volatile float LimitRpm = 300.0f;
static volatile float LimitOUT = 1800.0f;


static WheelPidState wheel1PIDState = {0};
static WheelPidState wheel2PIDState = {0};
static WheelPidState wheel3PIDState = {0};
static WheelPidState wheel4PIDState = {0};
WheelPidState zeroState = {0};


static volatile uint16_t ibusChannels[6] = {0};
static volatile uint32_t ibusValidFrames = 0;
static volatile uint8_t StopImmediatestate = 0U;  // 0：停用，1：使能

static uint8_t ibusRxBuffer[64];
static volatile uint32_t ibusLastValidFrameMs = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static float WheelPidUpdate(WheelPidState *wheelxPIDState, const volatile PIDConfig *wheelxPIDConfig, float TargetRpm, float Error, uint32_t deltaMs)//第一个轮子状态结构体名称，x对应的是驱动板的motor几
{
    if (TargetRpm == 0.0f)
    {
        *wheelxPIDState = (WheelPidState){0};
        return 0.0f;
    }

    if (wheelxPIDConfig->Ki <= 0.0f)
    {
        wheelxPIDState->Errorintegral = 0.0f;
    }
	
    else if ((wheelxPIDState->OUT < LimitOUT || Error < 0.0f) &&(wheelxPIDState->OUT > -LimitOUT || Error > 0.0f))//条件积分，限值由 LimitOUT 决定
    {
        wheelxPIDState->Errorintegral += Error * (deltaMs * 0.001f);
    }

    float Errorchangerate = 0.0f;
	
    if (wheelxPIDState->hasLastError != 0U)
    {
        Errorchangerate =(Error - wheelxPIDState->LastError) / (deltaMs * 0.001f);
    }

    wheelxPIDState->LastError = Error;
    wheelxPIDState->hasLastError = 1U;

    wheelxPIDState->OUT = wheelxPIDConfig->Kp * Error +
                          wheelxPIDConfig->Ki * wheelxPIDState->Errorintegral +
                          wheelxPIDConfig->Kd * Errorchangerate;

    if (wheelxPIDState->OUT > LimitOUT)
    {
        wheelxPIDState->OUT = LimitOUT;
    }
    else if (wheelxPIDState->OUT < -LimitOUT)
    {
        wheelxPIDState->OUT = -LimitOUT;
    }

    return wheelxPIDState->OUT;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration----------------------------
	----------------------------*/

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
  MX_USART2_UART_Init();
  MX_TIM4_Init();
  MX_TIM3_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */

  HAL_UARTEx_ReceiveToIdle_IT(&huart3, ibusRxBuffer, sizeof(ibusRxBuffer));


  const uint8_t motorStopCommand[] = "$pwm:0,0,0,0#";
  HAL_UART_Transmit(&huart2, motorStopCommand, sizeof(motorStopCommand) - 1U, 20U);
  
 

  HAL_TIM_Encoder_Start(&htim4,TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
  uint16_t previousM1Count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
  uint32_t previousSampleMs = HAL_GetTick();
  
  uint16_t previousM2Count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
  uint16_t previousM3Count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
  uint16_t previousM4Count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);
  
  
  const float mCountsPerWheel = 2464.0f;//轮子每圈转动产生cnt
  
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
	  
	  //1.拨档关停  
	const uint32_t lastFrameMs = ibusLastValidFrameMs;

	  
	if (ibusValidFrames != 0U &&(HAL_GetTick() - lastFrameMs) < 200U && abs((int)ibusChannels[5] - 1000) <= 100)//未拨档时一直执行第一个if、
	{
		StopImmediatestate = 1;
	}
	else if (StopImmediatestate != 0U)//拨档后第一个if不满足（最后条件大于100），直接进入elseif，停车
	{
		StopImmediatestate = 0U;

		m1TargetRpm = 0.0f;
		m2TargetRpm = 0.0f;
		m3TargetRpm = 0.0f;
		m4TargetRpm = 0.0f;

		wheel1PIDState = zeroState;
		wheel2PIDState = zeroState;
		wheel3PIDState = zeroState;
		wheel4PIDState = zeroState;

		HAL_UART_Transmit(&huart2, motorStopCommand,sizeof(motorStopCommand) - 1U, 20U);
	}
	
	//2.读cnt以及求转速，误差
	nowm1EncoderCount = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
	nowm2EncoderCount = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);  
	nowm3EncoderCount = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
	nowm4EncoderCount = (uint16_t)__HAL_TIM_GET_COUNTER(&htim1);  	  
	  
	uint32_t currentSampleMs = HAL_GetTick();

	uint32_t deltaMs = currentSampleMs - previousSampleMs;

	if (deltaMs >= 100U)
	{
		int32_t deltaCountM1 = (uint16_t)(nowm1EncoderCount - previousM1Count);//直接换无符号了，下面-65536，常见处理cnt的突变

		if (deltaCountM1 >= 32768)
		{
			deltaCountM1 -= 65536;
		}
		m1DeltaCount = deltaCountM1;
		m1Rpm = deltaCountM1 * 60000.0f / (mCountsPerWheel * deltaMs);
		
		
		
		int32_t deltaCountM2 = (uint16_t)(nowm2EncoderCount - previousM2Count);
		if (deltaCountM2 >= 32768)
		{
			deltaCountM2 -= 65536;
		}
		m2DeltaCount = deltaCountM2;
		m2Rpm = deltaCountM2 * 60000.0f / (mCountsPerWheel * deltaMs);
		
		
		
		int32_t deltaCountM3 = (uint16_t)(previousM3Count - nowm3EncoderCount);
		if (deltaCountM3 >= 32768)
		{
			deltaCountM3 -= 65536;
		}
		m3DeltaCount = deltaCountM3;
		m3Rpm = deltaCountM3 * 60000.0f / (mCountsPerWheel * deltaMs);
		
		
		int32_t deltaCountM4 = (uint16_t)(previousM4Count - nowm4EncoderCount);
		if (deltaCountM4 >= 32768)
		{
			deltaCountM4 -= 65536;
		}
		m4DeltaCount = deltaCountM4;
		m4Rpm = deltaCountM4 * 60000.0f / (mCountsPerWheel * deltaMs);
		
		
		
		
		//3.超时断联及摇杆配速
		if (StopImmediatestate == 0U)
		{
			m1TargetRpm = 0.0f;
			m2TargetRpm = 0.0f;
			m3TargetRpm = 0.0f;
			m4TargetRpm = 0.0f;
		}

		else
		{
			float forwardWheelRpm   = ((float)ibusChannels[2] - 1500.0f) / 500.0f * LimitRpm;
			float leftrightWheelRpm = ((float)ibusChannels[3] - 1500.0f) / 500.0f * LimitRpm;
			float TurnRoundWheelRpm = ((float)ibusChannels[0] - 1500.0f) / 500.0f * LimitRpm;

			const float peakWheelRpm = fabsf(forwardWheelRpm)+ fabsf(leftrightWheelRpm)+ fabsf(TurnRoundWheelRpm);

			if (peakWheelRpm > LimitRpm)
			{
				const float wheelSpeedScale = LimitRpm / peakWheelRpm;
				forwardWheelRpm   *= wheelSpeedScale;
				leftrightWheelRpm *= wheelSpeedScale;
				TurnRoundWheelRpm *= wheelSpeedScale;
			}

			/* Joystick neutral dead zone */
			if (abs((int)ibusChannels[2] - 1500) <= 20) forwardWheelRpm = 0.0f;
			if (abs((int)ibusChannels[3] - 1500) <= 20) leftrightWheelRpm = 0.0f;
			if (abs((int)ibusChannels[0] - 1500) <= 20) TurnRoundWheelRpm = 0.0f;
			
			m1TargetRpm = forwardWheelRpm + leftrightWheelRpm - TurnRoundWheelRpm;
			m2TargetRpm = forwardWheelRpm - leftrightWheelRpm - TurnRoundWheelRpm;
			m3TargetRpm = forwardWheelRpm - leftrightWheelRpm + TurnRoundWheelRpm;
			m4TargetRpm = forwardWheelRpm + leftrightWheelRpm + TurnRoundWheelRpm;
		}


		m1Error = m1TargetRpm - m1Rpm;
		m1Out = WheelPidUpdate(&wheel1PIDState, &pidConfig[0], m1TargetRpm, m1Error, deltaMs);
		
		float m2Error = m2TargetRpm - m2Rpm;
		m2Out = WheelPidUpdate(&wheel2PIDState, &pidConfig[1], m2TargetRpm, m2Error, deltaMs);
		
		float m3Error = m3TargetRpm - m3Rpm;
		m3Out = WheelPidUpdate(&wheel3PIDState, &pidConfig[2], m3TargetRpm, m3Error, deltaMs);	

		float m4Error = m4TargetRpm - m4Rpm;
		m4Out = WheelPidUpdate(&wheel4PIDState, &pidConfig[3], m4TargetRpm, m4Error, deltaMs);		
		
		
		
		//4.发送
		char Outorder[32];
		int Outorderbyte = snprintf(Outorder, sizeof(Outorder),"$pwm:%d,%d,%d,%d#",(int)m1Out, (int)m2Out, (int)m3Out, (int)m4Out);

		if (Outorderbyte > 0 && Outorderbyte < (int)sizeof(Outorder))
		{
			HAL_UART_Transmit(&huart2, (const uint8_t *)Outorder,(uint16_t)Outorderbyte, 20U);
		}
		previousM1Count = nowm1EncoderCount;
		previousM2Count = nowm2EncoderCount;
		previousM3Count = nowm3EncoderCount;
		previousM4Count = nowm4EncoderCount;
		previousSampleMs = currentSampleMs;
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 0;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart == &huart3)
    {
		const uint8_t *frame = ibusRxBuffer;

		if (Size == 32U && frame[0] == 0x20U && frame[1] == 0x40U)
		{
			uint16_t checksum = 0xFFFFU;

			for (uint16_t i = 0U; i < 30U; i++)
			{
				checksum -= frame[i];
			}

			if (checksum == (frame[30] | ((uint16_t)frame[31] << 8)))
			{
				for (uint16_t i = 0U; i < 6U; i++)
				{
					uint16_t offset = 2U + 2U * i;
					ibusChannels[i] = frame[offset] |
									  ((uint16_t)(frame[offset + 1U] & 0x0FU) << 8);
				}
				ibusLastValidFrameMs = HAL_GetTick();
				ibusValidFrames++;
			}
		}
		
		
        HAL_UARTEx_ReceiveToIdle_IT(&huart3, ibusRxBuffer,
                                   sizeof(ibusRxBuffer));
    }
}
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
