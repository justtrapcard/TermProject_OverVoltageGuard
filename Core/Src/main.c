/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 과전압 자동 감지 및 셧다운 펌웨어 (STM32F103RB / Proteus F103C8)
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
 * TermProject_OverVoltageGuard  —  [계층: HAL]  과전압 자동 감지(AWD) 및 셧다운 보호 시스템
 *
 * [동작 시나리오]
 *   1. 정상 모드 (ovp_fault == 0):
 *      - TIM3 TRGO(1 kHz)가 ADC1_IN0(PA0)을 주기적으로 트리거하고 DMA1_Channel1(Circular)이 최신값을 저장.
 *      - 매 변환 완료 콜백(HAL_ADC_ConvCpltCallback)마다 PB0 토글(AD2 1 kHz 실측용) 및
 *        TIM1_CH1(PA8, 20 kHz PWM) 듀티를 ADC 입력에 비례하여 갱신.
 *      - PA5 LED 상시 점등, 200 ms마다 USART2로 "[NORMAL] ADC:%u, Volt:%.2fV, Duty:%.1f%%\r\n" 출력.
 *   2. 과전압 셧다운 모드 (ovp_fault == 1):
 *      - ADC1 Analog Watchdog(HTR = 3723, 약 3.00 V) 초과 시 ADC1_2_IRQn 즉시 발생.
 *      - HAL_ADC_LevelOutOfWindowCallback에서 TIM1->CCR1 = 0 즉시 차단, 셧다운 상태 래치,
 *        인터럽트 폭주 방지를 위해 ADC_IT_AWD 비활성화.
 *      - main 루프에서 "[WARNING] OVER-VOLTAGE DETECTED! PWM HALTED.\r\n" 출력, PA5 LED 100 ms 점멸.
 *   3. 수동 복구 (래치 해제):
 *      - 입력 전압이 정상으로 돌아와도 자동 복구되지 않으며, 복구 버튼(EXTI Falling Edge:
 *        실보드 PC13 / USE_PROTEUS_C8 시 PB12)을 눌러야 정상 모드로 복귀.
 *      - 복귀 전 현재 전압이 임계값(3723) 이하인지 재확인 후 AWD 플래그 클리어 및 AWD IT 재무장.
 *
 * [하드웨어 설정 및 RM0008 계산 근거 요약]
 *   - 클럭 트리 (RM0008 §7.2):
 *       SYSCLK = HSE × PLLMUL = 8 MHz × 9 = 72 MHz (RCC_CFGR.PLLSRC=1, PLLMUL=0111, FLASH_ACR.LATENCY=2)
 *       APB2(PCLK2) = 72 MHz / 1 = 72 MHz (RCC_CFGR.PPRE2=000), APB1(PCLK1) = 72 MHz / 2 = 36 MHz (PPRE1=100)
 *   - TIM3 1 kHz 트리거 (RM0008 §15.4):
 *       f_TIM3 = PCLK1 × 2 = 72 MHz -> f_TRGO = 72 MHz / ((71+1) × (999+1)) = 1 kHz (TIM3_PSC=71, ARR=999, CR2.MMS=010)
 *   - ADC1 + AWD (RM0008 §11.3, §11.12):
 *       f_ADC = 72 MHz / 6 = 12 MHz (<=14 MHz, RCC_CFGR.ADCPRE=10), T_conv = (55.5+12.5)/12 MHz ≈ 5.67 us (SMPR2.SMP0=101)
 *       HTR = round(3.00 / 3.30 × 4095) = 3723 (≈3.0002 V, ADC1_HTR=3723, LTR=0, CR1.AWDEN/AWDSGL/AWDIE=1)
 *   - TIM1 20 kHz PWM (RM0008 §14.3, §14.4):
 *       f_PWM = 72 MHz / ((0+1) × (3599+1)) = 20 kHz, 분해능 1/3600 ≈ 0.0278% (TIM1_PSC=0, ARR=3599, BDTR.MOE=1)
 *   - USART2 115200 bps 8N1 (RM0008 §27.3.4):
 *       USARTDIV = 36 MHz / (16 × 115200) = 19.53125 -> Mantissa=19(0x13), Fraction=round(0.53125×16)=9 -> BRR=0x0139
 *   - IWDG 1.0 s (실보드 전용 #ifndef USE_PROTEUS_C8, RM0008 §19.3):
 *       T_IWDG = (64 × (624 + 1)) / 40 kHz = 1.00 s (IWDG_PR=0x04(/64), IWDG_RLR=624, DBGMCU_CR.DBG_IWDG_STOP=1)
 *
 * [ISR/콜백 vs main 루프 역할 분리 및 NVIC 우선순위]
 *   - NVIC 우선순위 (낮을수록 높은 선점 우선순위):
 *       SysTick_IRQn(0) > ADC1_2_IRQn(1) > DMA1_Channel1_IRQn(2) > EXTI15_10_IRQn(3)
 *   - ISR/콜백: 블로킹 연산(printf, HAL_Delay) 금지. 최소 지연 하드웨어 제어(CCR1=0, PB0 토글) 및 volatile 플래그만 처리.
 *   - main 루프: HAL_GetTick() 비블로킹 스케줄링으로 UART 출력(10 ms 타임아웃), 수동 복구, LED 제어, IWDG 리프레시 수행.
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
#define AWD_HIGH_THRESHOLD     3723U   /* 3.00 V / 3.30 V * 4095 ≈ 3723 */
#define AWD_LOW_THRESHOLD      0U

#define TIM1_PWM_ARR           3599U   /* 72 MHz / (3599 + 1) = 20 kHz */
#define TIM1_PWM_FULL_SCALE    (TIM1_PWM_ARR + 1U)

#define UART_TX_TIMEOUT_MS     10U     /* printf 송신 블로킹 상한 (10 ms) */
#define REPORT_PERIOD_MS       200U    /* 정상 모드 UART 리포트 주기 (200 ms) */
#define FAULT_BLINK_PERIOD_MS  100U    /* 셧다운 모드 LED 점멸 주기 (100 ms) */
#define BTN_DEBOUNCE_MS        200U    /* 복구 버튼 소프트웨어 디바운스 (200 ms) */

#ifndef USE_PROTEUS_C8
#define IWDG_RELOAD_VALUE      624U    /* 64 * (624 + 1) / 40 kHz = 1.00 s */
#endif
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
#ifndef USE_PROTEUS_C8
static IWDG_HandleTypeDef hiwdg;                 /* 실보드 전용 독립 워치독 핸들 */
#endif

static volatile uint16_t adc_dma_val = 0U;        /* DMA1_Ch1이 갱신하는 최신 PA0 ADC 샘플 */
static volatile uint32_t pwm_ccr_val = 0U;        /* 현재 적용된 TIM1->CCR1 값 */
static volatile uint8_t  ovp_fault = 0U;          /* 0: 정상 모드, 1: 과전압 셧다운 래치 */
static volatile uint8_t  ovp_warn_pending = 0U;   /* 1: main 루프에서 경고 메시지 출력 대기 */
static volatile uint8_t  recovery_request = 0U;   /* 1: EXTI 버튼으로 수동 복구 요청됨 */
static volatile uint32_t last_btn_tick = 0U;      /* 버튼 디바운스 기준 시각 (ms) */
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
static const char *Get_Reset_Reason(void);
#ifndef USE_PROTEUS_C8
static void MX_IWDG_Init(void);
#endif
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
#else
#define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
#endif

/**
  * @brief  C 표준 라이브러리 printf() 출력을 USART2로 리타겟팅한다.
  *         UART 장애 시 시스템 정지를 막기 위해 1바이트 송신 타임아웃을 10 ms로 제한한다.
  */
PUTCHAR_PROTOTYPE
{
  uint8_t c = (uint8_t)ch;
  (void)HAL_UART_Transmit(&huart2, &c, 1U, UART_TX_TIMEOUT_MS);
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
  const char *rst_reason = "OTHER";
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */
  /* 클럭 설정 근거 (RM0008 §7.2~7.3):
   *   SYSCLK = HSE(8 MHz) × PLLMUL(9) = 72 MHz (RCC_CFGR.PLLSRC=1, PLLMUL=0111, SW=10, FLASH_ACR.LATENCY=2)
   *   HCLK(AHB) = 72 MHz / 1 = 72 MHz (RCC_CFGR.HPRE=0000)
   *   PCLK2(APB2) = 72 MHz / 1 = 72 MHz (RCC_CFGR.PPRE2=000) -> TIM1 클럭 = 72 MHz
   *   PCLK1(APB1) = 72 MHz / 2 = 36 MHz (RCC_CFGR.PPRE1=100) -> 분주≠1 이므로 TIM3 클럭 = 36 MHz × 2 = 72 MHz
   *   ADC1 클럭 = PCLK2 / 6 = 72 MHz / 6 = 12 MHz (<= 14 MHz 제한 준수, RCC_CFGR.ADCPRE=10) */
  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  /* printf 출력 지연 방지를 위해 stdout 버퍼링 해제 */
  setvbuf(stdout, NULL, _IONBF, 0);

  /* 부팅 시 RCC_CSR 리셋 원인 판별 -> 부트 배너 출력 -> 리셋 플래그 일괄 클리어 (RCC_CSR.RMVF=1) */
  rst_reason = Get_Reset_Reason();
  printf("[BOOT] OverVoltageGuard SYSCLK:%luHz RST:%s\r\n",
         (unsigned long)HAL_RCC_GetSysClockFreq(), rst_reason);
  __HAL_RCC_CLEAR_RESET_FLAGS();

  /* 정상 모드 초기 표시: PA5 LED 점등 */
  HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);

  /* TIM1_CH1(PA8) 20 kHz PWM 시작 및 고급 타이머 주 출력(TIM1_BDTR.MOE=1) 활성화 보장 */
  if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  __HAL_TIM_MOE_ENABLE(&htim1);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0U);

  /* ADC1 자체 캘리브레이션 -> 잔여 AWD 플래그 클리어 -> 1샘플 Circular DMA 시작 */
  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }
  __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_AWD);
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)&adc_dma_val, 1U) != HAL_OK)
  {
    Error_Handler();
  }

  /* TIM3 시작: 1 kHz 업데이트 이벤트(TRGO)로 ADC1 변환 자동 트리거 */
  if (HAL_TIM_Base_Start(&htim3) != HAL_OK)
  {
    Error_Handler();
  }

#ifndef USE_PROTEUS_C8
  /* 실보드 전용 IWDG 활성화 (1.0 s): 디버거 정지 시 카운터 동결(DBGMCU_CR.DBG_IWDG_STOP=1) 후 시작 */
  __HAL_DBGMCU_FREEZE_IWDG();
  MX_IWDG_Init();
#endif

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

#ifndef USE_PROTEUS_C8
    /* 실보드 전용 IWDG 주기 리프레시 (IWDG_KR = 0xAAAA, 메인 루프 정상 동작 확인) */
    (void)HAL_IWDG_Refresh(&hiwdg);
#endif

    /* 1. 과전압 발생 시 경고 메시지 즉시 출력 (ISR에서는 플래그만 설정, UART 송신은 main 수행) */
    if (ovp_warn_pending != 0U)
    {
      ovp_warn_pending = 0U;
      printf("[WARNING] OVER-VOLTAGE DETECTED! PWM HALTED.\r\n");
      last_blink_tick = now;
    }

    /* 2. 복구 버튼(EXTI Falling Edge)에 의한 수동 복구 요청 처리 */
    if (recovery_request != 0U)
    {
      recovery_request = 0U;
      if (ovp_fault != 0U)
      {
        if (adc_dma_val <= AWD_HIGH_THRESHOLD)
        {
          /* 크리티컬 섹션: AWD 플래그 클리어 -> 정상 모드 전환 -> AWD 인터럽트 재무장 */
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
          /* 입력 전압이 여전히 3.0 V 임계값 초과 상태이므로 셧다운 유지 */
          printf("[WARNING] OVER-VOLTAGE DETECTED! PWM HALTED.\r\n");
        }
      }
    }

    /* 3. 동작 모드별 상태 LED 제어 및 주기적 UART 모니터링 출력 */
    if (ovp_fault != 0U)
    {
      /* 과전압 셧다운 모드: PA5 LED를 100 ms 간격으로 고속 점멸 */
      if ((now - last_blink_tick) >= FAULT_BLINK_PERIOD_MS)
      {
        last_blink_tick = now;
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
      }
    }
    else
    {
      /* 정상 모드: PA5 LED 점등 유지, 200 ms마다 현재 ADC/전압/PWM 듀티 출력 */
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
  /* Proteus STM32F103C8 시뮬레이션은 외부 크리스털 발진기(HSE_ON) 사용 */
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
  /* [ADC1 클럭 및 변환 시간]
   *   f_ADC  = PCLK2 / ADCPRE = 72 MHz / 6 = 12 MHz (<= 14 MHz 제한 준수, RM0008 §7.3.2 RCC_CFGR.ADCPRE=10)
   *   T_conv = (SampleTime + 12.5) / f_ADC = (55.5 + 12.5) / 12 MHz ≈ 5.67 us (RM0008 §11.6 ADC1_SMPR2.SMP0=101)
   *   트리거 = TIM3_TRGO(1 kHz = 1000 us >> 5.67 us), 단일 정규 변환 (ADC1_CR2.CONT=0, EXTSEL=100, EXTTRIG=1)
   * [아날로그 워치독(AWD) 임계값]
   *   HTR = round(V_th / V_ref × 4095) = round(3.00 / 3.30 × 4095) = 3723 (≈ 3.0002 V)
   *   RM0008 §11.3.7: ADC1_HTR=3723, ADC1_LTR=0, ADC1_CR1.AWDEN=1, AWDSGL=1, AWDCH=0(PA0), AWDIE=1 */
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
  /* [TIM1_CH1(PA8) 20 kHz PWM 계산 근거]
   *   f_TIM1 = PCLK2 × 1 = 72 MHz (APB2 분주비 /1)
   *   f_PWM  = f_TIM1 / ((PSC + 1) × (ARR + 1)) = 72 MHz / (1 × 3600) = 20 kHz (주기 50 us)
   *   분해능 = 1 / (ARR + 1) = 1 / 3600 ≈ 0.0278% (CCR1 = 0..3600 -> 듀티 0.0..100.0%)
   *   RM0008 §14.4: TIM1_PSC=0, TIM1_ARR=3599, TIM1_CR1.ARPE=1, TIM1_CCMR1.OC1M=110(PWM1), OC1PE=1,
   *                 고급 타이머 출력은 TIM1_BDTR.MOE=1 필수 (HAL_TIM_PWM_Start 및 __HAL_TIM_MOE_ENABLE로 활성화) */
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
  /* [TIM3 1 kHz TRGO 트리거 계산 근거]
   *   f_TIM3 = PCLK1 × 2 = 36 MHz × 2 = 72 MHz (APB1 분주비 /2 ≠ 1 이므로 타이머 클럭 2배)
   *   f_CNT  = f_TIM3 / (PSC + 1) = 72 MHz / (71 + 1) = 1 MHz (1 us/틱)
   *   f_TRGO = f_CNT / (ARR + 1) = 1 MHz / (999 + 1) = 1 kHz (1.0 ms 주기)
   *   RM0008 §15.4: TIM3_PSC=71, TIM3_ARR=999, TIM3_CR2.MMS=010 (Update Event -> TRGO -> ADC1 트리거) */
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
  /* [USART2 115200 bps 8N1 보레이트 계산 근거]
   *   USARTDIV = f_PCLK1 / (16 × BaudRate) = 36,000,000 / (16 × 115,200) = 19.53125
   *   DIV_Mantissa = 19 (0x13), DIV_Fraction = round(0.53125 × 16) = 9 (0x9)
   *   BRR = (0x13 << 4) | 0x9 = 0x0139 (실제 보레이트 115,016 bps, 오차 -0.16%)
   *   RM0008 §27.3.4: USART2_BRR=0x0139, USART2_CR1.UE/TE/RE=1 (PA2=TX, PA3=RX) */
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
  /* Proteus STM32F103C8 환경: 복구 버튼 EXTI를 PC13에서 PB12(내부 풀업, 하강 에지)로 전환 */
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
  * @brief  부팅 시 RCC_CSR 리셋 원인 플래그를 우선순위 순(IWDG/SW/POR/NRST/OTHER)으로 판별한다.
  *         RM0008 §7.3.10: RCC_CSR(IWDGRSTF, SFTRSTF, PORRSTF, PINRSTF) 참조.
  */
static const char *Get_Reset_Reason(void)
{
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET)
  {
    return "IWDG";
  }
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST) != RESET)
  {
    return "SW";
  }
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST) != RESET)
  {
    return "POR";
  }
  else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST) != RESET)
  {
    return "NRST";
  }
  return "OTHER";
}

#ifndef USE_PROTEUS_C8
/**
  * @brief  실보드 전용 독립 워치독(IWDG) 초기화 (타임아웃 1.0 s).
  *         [IWDG 계산 근거]
  *           T_IWDG = (Prescaler × (Reload + 1)) / f_LSI = (64 × (624 + 1)) / 40,000 Hz = 1.00 s
  *           RM0008 §19.3~19.4: IWDG_PR=0x04(분주 /64), IWDG_RLR=624(0x0270), IWDG_KR=0xCCCC(시작)
  */
static void MX_IWDG_Init(void)
{
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_64;
  hiwdg.Init.Reload = IWDG_RELOAD_VALUE;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
}
#endif

/**
  * @brief  ADC1 DMA 변환 완료 콜백 (NVIC 우선순위 2, TIM3 TRGO 기준 1 kHz 주기 실행).
  *         - PB0 토글: AD2 오실로스코프/로직 분석기로 1 kHz 샘플링 주기(500 Hz 구형파) 실측.
  *         - 정상 모드(ovp_fault == 0)이며 임계값 이하일 때만 TIM1->CCR1을 ADC 입력에 비례 갱신.
  */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance != ADC1)
  {
    return;
  }

  /* 1 kHz 변환 완료마다 PB0 반전 (엣지 간격 = 1.0 ms -> 500 Hz 구형파) */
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
  * @brief  ADC1 아날로그 워치독(AWD) 콜백 (NVIC 우선순위 1, PA0 > 3723 즉시 실행).
  *         - DMA 콜백보다 높은 우선순위로 TIM1->CCR1 = 0 즉시 차단 및 셧다운 래치.
  *         - 과전압 유지 중 1 kHz 인터럽트 폭주를 막기 위해 ADC_IT_AWD 비활성화(ADC1_CR1.AWDIE=0).
  *         - UART 경고 출력은 main 루프로 위임(ovp_warn_pending = 1).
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

  /* 과전압 지속 중 AWD 인터럽트 반복 발생 방지 (수동 복구 시 재활성화) */
  __HAL_ADC_DISABLE_IT(hadc, ADC_IT_AWD);
}

/**
  * @brief  복구 버튼 외부 인터럽트(EXTI Falling Edge) 콜백 (NVIC 우선순위 3).
  *         - 200 ms 소프트웨어 디바운스 후 셧다운 상태일 때만 복구 요청 플래그 설정.
  *         - 실제 AWD 재무장 및 LED/UART 처리는 main 루프에서 안전하게 수행.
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
