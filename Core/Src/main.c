/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Over-Voltage Guard Firmware (STM32F103RB / Proteus F103C8)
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
/**
 * TermProject_OverVoltageGuard  -  [HAL] Over-Voltage Auto-Detection & Shutdown
 *
 * Operation Summary:
 *   1. Normal Mode:
 *      - TIM3 TRGO (1 kHz) triggers ADC1 IN0 (PA0) with DMA1_Channel1 Circular.
 *      - On each conversion complete (HAL_ADC_ConvCpltCallback), PB0 toggles
 *        for 1 kHz sampling verification and TIM1_CH1 (PA8, 20 kHz PWM) duty
 *        updates proportionally to the ADC value.
 *      - PA5 LED stays ON; USART2 prints status every 200 ms.
 *   2. Over-Voltage Shutdown Mode:
 *      - ADC1 Analog Watchdog (High = 3723, ~3.0 V) triggers ADC1_2_IRQn.
 *      - HAL_ADC_LevelOutOfWindowCallback immediately sets TIM1->CCR1 = 0,
 *        latches fault state, and disables AWD IT to prevent ISR flooding.
 *      - USART2 outputs warning once; PA5 LED blinks every 100 ms.
 *   3. Manual Recovery:
 *      - Latched shutdown does NOT auto-recover when voltage drops.
 *      - Recovery button falling-edge EXTI (PC13 on Nucleo-F103RB, PB12 when
 *        USE_PROTEUS_C8 is defined) restores Normal Mode once voltage is safe.
 *
 * Clock & Hardware Specs:
 *   - SYSCLK = 72 MHz (HSE 8 MHz x PLL 9), APB2 = 72 MHz, APB1 = 36 MHz
 *   - ADC1 Clock = PCLK2 / 6 = 12 MHz (<= 14 MHz limit)
 *   - TIM3: PSC = 71, ARR = 999, TRGO = Update Event (72 MHz / 72 / 1000 = 1 kHz)
 *   - TIM1_CH1 (PA8): PSC = 0, ARR = 3599, BDTR.MOE = 1 (72 MHz / 3600 = 20 kHz)
 *   - USART2 (PA2/PA3): 115200 bps, 8N1
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_MAX_VALUE          4095U
#define ADC_VREF_VOLT          3.3f
#define AWD_HIGH_THRESHOLD     3723U   /* ~3.00 V at 3.3 V reference */
#define AWD_LOW_THRESHOLD      0U

#define TIM1_PWM_ARR           3599U   /* 72 MHz / (3599 + 1) = 20 kHz */
#define TIM1_PWM_FULL_SCALE    (TIM1_PWM_ARR + 1U)

#define REPORT_PERIOD_MS       200U
#define FAULT_BLINK_PERIOD_MS  100U
#define BTN_DEBOUNCE_MS        200U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
DMA_HandleTypeDef hdma_adc1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static volatile uint16_t adc_dma_val = 0U;        /* Latest PA0 sample updated by DMA1_Ch1 */
static volatile uint32_t pwm_ccr_val = 0U;        /* Active TIM1->CCR1 value */
static volatile uint8_t  ovp_fault = 0U;          /* 0: Normal, 1: Over-voltage latched */
static volatile uint8_t  ovp_warn_pending = 0U;   /* 1: Print warning message in main loop */
static volatile uint8_t  recovery_request = 0U;   /* 1: Manual recovery requested via EXTI */
static volatile uint32_t last_btn_tick = 0U;      /* Software debounce timestamp */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_ADC1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif

/**
  * @brief  Retargets C library printf() output to USART2.
  */
PUTCHAR_PROTOTYPE
{
  uint8_t c = (uint8_t)ch;
  HAL_UART_Transmit(&huart2, &c, 1U, HAL_MAX_DELAY);
  return ch;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  uint32_t last_report_tick = 0U;
  uint32_t last_blink_tick = 0U;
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
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  /* Disable stdout buffering so printf outputs immediately */
  setvbuf(stdout, NULL, _IONBF, 0);

  /* Normal mode indicator: PA5 LED ON */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);

  /* Start 20 kHz PWM on TIM1_CH1 (PA8) and explicitly ensure BDTR.MOE = 1 */
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  __HAL_TIM_MOE_ENABLE(&htim1);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);

  /* Calibrate ADC1, clear any pending AWD flag, and start circular DMA (1 sample) */
  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }
  __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_AWD);
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)&adc_dma_val, 1U) != HAL_OK)
  {
    Error_Handler();
  }

  /* Start TIM3 to generate 1 kHz TRGO update triggers for ADC1 */
  if (HAL_TIM_Base_Start(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

  last_report_tick = HAL_GetTick();
  last_blink_tick = last_report_tick;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();

    /* 1. Handle immediate over-voltage warning message */
    if (ovp_warn_pending != 0U)
    {
      ovp_warn_pending = 0U;
      printf("[WARNING] OVER-VOLTAGE DETECTED! PWM HALTED.\r\n");
      last_blink_tick = now;
    }

    /* 2. Handle manual recovery request from EXTI falling edge */
    if (recovery_request != 0U)
    {
      recovery_request = 0U;
      if (ovp_fault != 0U)
      {
        if (adc_dma_val <= AWD_HIGH_THRESHOLD)
        {
          __disable_irq();
          __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_AWD);
          ovp_fault = 0U;
          __HAL_ADC_ENABLE_IT(&hadc1, ADC_IT_AWD);
          __enable_irq();

          HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);
          last_report_tick = now;
        }
        else
        {
          /* Input voltage is still above 3.0 V threshold; keep PWM halted */
          printf("[WARNING] OVER-VOLTAGE DETECTED! PWM HALTED.\r\n");
        }
      }
    }

    /* 3. Mode-dependent LED control and periodic status reporting */
    if (ovp_fault != 0U)
    {
      /* Over-voltage shutdown mode: blink PA5 LED every 100 ms */
      if ((now - last_blink_tick) >= FAULT_BLINK_PERIOD_MS)
      {
        last_blink_tick = now;
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
      }
    }
    else
    {
      /* Normal mode: PA5 LED ON, report status every 200 ms */
      if ((now - last_report_tick) >= REPORT_PERIOD_MS)
      {
        uint16_t sample = adc_dma_val;
        uint32_t ccr = pwm_ccr_val;
        float volt = ((float)sample * ADC_VREF_VOLT) / (float)ADC_MAX_VALUE;
        float duty = ((float)ccr * 100.0f) / (float)TIM1_PWM_FULL_SCALE;

        last_report_tick = now;
        printf("[NORMAL] ADC:%u, Volt:%.2fV, Duty:%.1f%%\r\n",
               (unsigned int)sample, volt, duty);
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  /* USER CODE BEGIN RCC_OscInitStruct */
#ifdef USE_PROTEUS_C8
  /* Proteus STM32F103C8 uses an external crystal oscillator model (HSE_ON) */
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
#endif
  /* USER CODE END RCC_OscInitStruct */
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

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{
  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_AnalogWDGConfTypeDef AnalogWDGConfig = {0};
  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIGCONV_T3_TRGO;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the analog watchdog
  */
  AnalogWDGConfig.WatchdogMode = ADC_ANALOGWATCHDOG_SINGLE_REG;
  AnalogWDGConfig.HighThreshold = AWD_HIGH_THRESHOLD;
  AnalogWDGConfig.LowThreshold = AWD_LOW_THRESHOLD;
  AnalogWDGConfig.Channel = ADC_CHANNEL_0;
  AnalogWDGConfig.ITMode = ENABLE;
  if (HAL_ADC_AnalogWDGConfig(&hadc1, &AnalogWDGConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_55CYCLES_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */
  /* ADC1 clock = PCLK2(72 MHz) / 6 = 12 MHz; 1 conversion per TIM3 TRGO (1 kHz).
   * AWD monitors CH0 (PA0) with HTR = 3723 (~3.0 V) and LTR = 0. */
  /* USER CODE END ADC1_Init 2 */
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

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = TIM1_PWM_ARR;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */
  /* TIM1 clock = APB2(72 MHz) * 1 = 72 MHz.
   * PSC = 0, ARR = 3599 -> 72 MHz / 3600 = 20 kHz PWM on CH1 (PA8).
   * BDTR.MOE is enabled via HAL_TIM_PWM_Start() and __HAL_TIM_MOE_ENABLE(). */
  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);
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

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 71;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 999;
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
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_UPDATE;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */
  /* TIM3 clock = APB1(36 MHz) * 2 = 72 MHz.
   * PSC = 71 -> 1 MHz tick; ARR = 999 -> 1 kHz Update Event -> TRGO to ADC1. */
  /* USER CODE END TIM3_Init 2 */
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
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{
  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init */
  /* DMA1_Channel1_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(SAMPLE_MON_GPIO_Port, SAMPLE_MON_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : B1_Pin */
  GPIO_InitStruct.Pin = B1_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(B1_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD2_Pin */
  GPIO_InitStruct.Pin = LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD2_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : SAMPLE_MON_Pin */
  GPIO_InitStruct.Pin = SAMPLE_MON_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(SAMPLE_MON_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
#ifdef USE_PROTEUS_C8
  /* Switch recovery button EXTI from PC13 to PB12 for Proteus F103C8 */
  HAL_GPIO_DeInit(B1_GPIO_Port, B1_Pin);
  GPIO_InitStruct.Pin = RECOVERY_BTN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = RECOVERY_BTN_PULL;
  HAL_GPIO_Init(RECOVERY_BTN_GPIO_Port, &GPIO_InitStruct);
#endif
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/**
  * @brief  ADC DMA conversion complete callback (runs at 1 kHz via TIM3 TRGO).
  *         Toggles PB0 for sampling-rate measurement and updates TIM1_CH1 PWM
  *         duty proportionally during Normal Mode.
  */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance != ADC1)
  {
    return;
  }

  /* Toggle PB0 on every 1 kHz sample (produces 500 Hz square wave on AD2) */
  HAL_GPIO_TogglePin(SAMPLE_MON_GPIO_Port, SAMPLE_MON_Pin);

  if (ovp_fault == 0U)
  {
    uint16_t sample = adc_dma_val;
    if (sample <= AWD_HIGH_THRESHOLD)
    {
      uint32_t ccr = ((uint32_t)sample * TIM1_PWM_FULL_SCALE) / ADC_MAX_VALUE;
      if (ccr > TIM1_PWM_FULL_SCALE)
      {
        ccr = TIM1_PWM_FULL_SCALE;
      }
      __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr);
      pwm_ccr_val = ccr;
    }
  }
}

/**
  * @brief  ADC Analog Watchdog callback (runs immediately when PA0 > 3723).
  *         Forces PWM output to 0% (CCR1 = 0), latches shutdown mode, and
  *         disables AWD interrupt until manual recovery.
  */
void HAL_ADC_LevelOutOfWindowCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance != ADC1)
  {
    return;
  }

  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);
  pwm_ccr_val = 0U;
  ovp_fault = 1U;
  ovp_warn_pending = 1U;

  /* Prevent continuous 1 kHz AWD interrupts while over-voltage persists */
  __HAL_ADC_DISABLE_IT(hadc, ADC_IT_AWD);
}

/**
  * @brief  EXTI callback for manual recovery button (Falling Edge).
  */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == RECOVERY_BTN_Pin)
  {
    uint32_t now = HAL_GetTick();
    if ((now - last_btn_tick) >= BTN_DEBOUNCE_MS)
    {
      last_btn_tick = now;
      if (ovp_fault != 0U)
      {
        recovery_request = 1U;
      }
    }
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
  (void)file;
  (void)line;
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
