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
#include "encoder.h"
#include "line_trace.h"
#include "motor.h"
#include "speed_pi.h"
#include "uart_vofa.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define SPEED_TELEMETRY_PERIOD_MS    10U
#define SPEED_CONTROL_ENABLE         1U
#define LINE_TRACE_BASE_SPEED        5
#define LINE_TRACE_CORRECTION_LIMIT  5
#define SPEED_FF_A_GAIN              9.7421f
#define SPEED_FF_A_OFFSET            13.30f
#define SPEED_FF_B_GAIN              10.2210f
#define SPEED_FF_B_OFFSET            14.90f
#define SPEED_PI_CORRECTION_LIMIT    80.0f
#define SPEED_PI_A_KP                3.5f
#define SPEED_PI_A_KI                0.08f
#define SPEED_PI_B_KP                5.0f
#define SPEED_PI_B_KI                0.18f

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart1;
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart1_tx;

/* USER CODE BEGIN PV */
volatile uint32_t speed_control_pending_ticks = 0U;
static uint16_t speed_telemetry_elapsed_ms = 0U;
static int16_t encoder_a_value = 0;
static int16_t encoder_b_value = 0;
static int16_t target_speed_a = 0;
static int16_t target_speed_b = 0;
static int16_t last_line_correction = 0;
static SpeedPIController_t speed_pi_a;
static SpeedPIController_t speed_pi_b;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */
static uint8_t SpeedControl_ConsumePendingTick(void);
static uint16_t SpeedControl_ClampPwm(int32_t pwm);
static uint16_t SpeedControl_FeedForwardPwm(float gain, float offset, int16_t target_speed);
static int16_t SpeedControl_AbsSpeed(int16_t speed);
static int16_t SpeedControl_ClampSpeed(int32_t speed);
static int16_t LineTrace_ClampCorrection(int32_t correction);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint8_t SpeedControl_ConsumePendingTick(void)
{
  uint8_t has_pending_tick = 0U;

  __disable_irq();
  if (speed_control_pending_ticks > 0U)
  {
    speed_control_pending_ticks--;
    has_pending_tick = 1U;
  }
  __enable_irq();

  return has_pending_tick;
}

static uint16_t SpeedControl_ClampPwm(int32_t pwm)
{
  if (pwm <= 0L)
  {
    return 0U;
  }

  if (pwm >= (int32_t)MOTOR_DUTY_MAX)
  {
    return MOTOR_DUTY_MAX;
  }

  return (uint16_t)pwm;
}

static uint16_t SpeedControl_FeedForwardPwm(float gain, float offset, int16_t target_speed)
{
  float pwm;

  if (target_speed <= 0)
  {
    return 0U;
  }

  pwm = gain * (float)target_speed + offset;
  if (pwm <= 0.0f)
  {
    return 0U;
  }

  return SpeedControl_ClampPwm((int32_t)(pwm + 0.5f));
}

static int16_t SpeedControl_AbsSpeed(int16_t speed)
{
  if (speed < 0)
  {
    return (int16_t)-speed;
  }

  return speed;
}

static int16_t SpeedControl_ClampSpeed(int32_t speed)
{
  if (speed <= 0L)
  {
    return 0;
  }

  if (speed > 100)
  {
    return 100;
  }

  return (int16_t)speed;
}

static int16_t LineTrace_ClampCorrection(int32_t correction)
{
  if (correction > LINE_TRACE_CORRECTION_LIMIT)
  {
    return LINE_TRACE_CORRECTION_LIMIT;
  }

  if (correction < -LINE_TRACE_CORRECTION_LIMIT)
  {
    return -LINE_TRACE_CORRECTION_LIMIT;
  }

  return (int16_t)correction;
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
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
  UART_VOFA_Init();
  LineTrace_Init();
  Encoder_InitAll();
  Motor_InitAll();
  SpeedPI_Init(&speed_pi_a, SPEED_PI_A_KP, SPEED_PI_A_KI, SPEED_PI_CORRECTION_LIMIT);
  SpeedPI_Init(&speed_pi_b, SPEED_PI_B_KP, SPEED_PI_B_KI, SPEED_PI_CORRECTION_LIMIT);
  Motor_SetDirection(&motor_a, MOTOR_DIR_STOP);
  Motor_SetDirection(&motor_b, MOTOR_DIR_STOP);
  Motor_SetDuty(&motor_a, 0U);
  Motor_SetDuty(&motor_b, 0U);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    while (SpeedControl_ConsumePendingTick() != 0U)
    {
      encoder_a_value = Encoder_GetDeltaAndReset(&encoder_a);
      encoder_b_value = Encoder_GetDeltaAndReset(&encoder_b);

      {
        LineTraceResult_t line_trace_result;
        int16_t line_correction;
        uint16_t feedforward_pwm_a;
        uint16_t feedforward_pwm_b;
        int16_t pi_pwm_a;
        int16_t pi_pwm_b;

        if (SPEED_CONTROL_ENABLE == 0U)
        {
          target_speed_a = 0;
          target_speed_b = 0;
        }
        else
        {
          line_trace_result = LineTrace_Read();

          if (line_trace_result.active_count == 0U)
          {
            target_speed_a = 0;
            target_speed_b = 0;
          }
          else
          {
            if (line_trace_result.active_count >= 6U)
            {
              if (last_line_correction > 0)
              {
                line_correction = LINE_TRACE_CORRECTION_LIMIT;
              }
              else if (last_line_correction < 0)
              {
                line_correction = -LINE_TRACE_CORRECTION_LIMIT;
              }
              else
              {
                line_correction = 0;
              }
            }
            else
            {
              line_correction = LineTrace_ClampCorrection(line_trace_result.error);
              if (line_correction != 0)
              {
                last_line_correction = line_correction;
              }
            }
            target_speed_a = SpeedControl_ClampSpeed((int32_t)LINE_TRACE_BASE_SPEED - line_correction);
            target_speed_b = SpeedControl_ClampSpeed((int32_t)LINE_TRACE_BASE_SPEED + line_correction);
          }
        }

        if ((target_speed_a == 0) && (target_speed_b == 0))
        {
          SpeedPI_Reset(&speed_pi_a);
          SpeedPI_Reset(&speed_pi_b);
          Motor_SetDirection(&motor_a, MOTOR_DIR_STOP);
          Motor_SetDirection(&motor_b, MOTOR_DIR_STOP);
          Motor_SetDuty(&motor_a, 0U);
          Motor_SetDuty(&motor_b, 0U);
        }
        else
        {
          feedforward_pwm_a = SpeedControl_FeedForwardPwm(SPEED_FF_A_GAIN, SPEED_FF_A_OFFSET, target_speed_a);
          feedforward_pwm_b = SpeedControl_FeedForwardPwm(SPEED_FF_B_GAIN, SPEED_FF_B_OFFSET, target_speed_b);
          pi_pwm_a = SpeedPI_Update(&speed_pi_a, target_speed_a, SpeedControl_AbsSpeed(encoder_a_value));
          pi_pwm_b = SpeedPI_Update(&speed_pi_b, target_speed_b, SpeedControl_AbsSpeed(encoder_b_value));

          Motor_SetDirection(&motor_a, MOTOR_DIR_FORWARD);
          Motor_SetDirection(&motor_b, MOTOR_DIR_FORWARD);
          Motor_SetDuty(&motor_a, SpeedControl_ClampPwm((int32_t)feedforward_pwm_a + pi_pwm_a));
          Motor_SetDuty(&motor_b, SpeedControl_ClampPwm((int32_t)feedforward_pwm_b + pi_pwm_b));
        }
      }

      speed_telemetry_elapsed_ms = (uint16_t)(speed_telemetry_elapsed_ms + SPEED_CONTROL_PERIOD_MS);
      if (speed_telemetry_elapsed_ms >= SPEED_TELEMETRY_PERIOD_MS)
      {
        speed_telemetry_elapsed_ms = 0U;
        VOFA_SendDualMotorSpeedFrame(target_speed_a, SpeedControl_AbsSpeed(encoder_a_value), Motor_GetDuty(&motor_a),
                                     target_speed_b, SpeedControl_AbsSpeed(encoder_b_value), Motor_GetDuty(&motor_b));
      }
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 144;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  sConfig.IC1Filter = 5;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 5;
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 1;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 1799;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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
  sConfig.IC1Filter = 5;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 5;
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
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA2_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA2_Stream2_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream2_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream2_IRQn);
  /* DMA2_Stream7_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_10|GPIO_PIN_11, GPIO_PIN_RESET);

  /*Configure GPIO pins : PE2 PE3 PE4 PE5
                           PE6 PE7 PE0 PE1 */
  GPIO_InitStruct.Pin = GPIO_PIN_2|GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5
                          |GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_0|GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 PB10 PB11 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_10|GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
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

#ifdef  USE_FULL_ASSERT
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
