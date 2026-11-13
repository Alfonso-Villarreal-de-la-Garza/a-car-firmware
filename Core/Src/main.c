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
#include "encoder_math.h"
#include "encoder_format.h"
#include <math.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  uint32_t time_ms;
  uint16_t count;
  int16_t delta;
  int64_t position;
  float rpm;
  float omega;
  uint32_t sample_us;
  uint32_t sequence;
  uint32_t dropped;
  uint32_t timing_faults;
  uint8_t valid;
  uint8_t a;
  uint8_t b;
} EncoderRecord;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ENCODER_SAMPLE_PERIOD_MS 10U
#define ENCODER_QUEUE_SIZE 64U
#define ENCODER_TWO_PI 6.2831853071795864769f
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

TIM_HandleTypeDef htim3;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */

volatile uint16_t encoder_count = 0;
volatile int16_t encoder_delta = 0;
volatile int32_t encoder_total = 0;
volatile float motor_rpm = 0.0f;
volatile float motor_rpm_signed = 0.0f;
volatile float encoder_counts_per_second = 0.0f;
volatile uint8_t rpm_valid = 0;
volatile int8_t encoder_direction = 0;
volatile uint8_t encoder_a = 0;
volatile uint8_t encoder_b = 0;
volatile uint32_t encoder_sample_ms = 0;
volatile uint32_t encoder_sample_us = 0;
volatile uint32_t encoder_time_ms = 0;
volatile int64_t encoder_position_counts = 0;
volatile float motor_omega_rad_s = 0.0f;
volatile uint32_t encoder_sequence = 0;
volatile uint32_t telemetry_dropped_samples = 0;
volatile uint32_t encoder_timing_faults = 0;
volatile uint32_t telemetry_uart_errors = 0;
volatile uint32_t encoder_isr_max_cycles = 0;

/* Output shaft calibration: 11321 TIM3 TI12 counts over 10 manual turns.
 * This includes quadrature x4 and the gearbox; do not multiply again.
 * Zero disables RPM conversion. */
volatile float counts_per_rev = 11321.0f / 10.0f;
/* Debugger commands: 1 = begin, 2 = finish after calibration_turns turns. */
volatile uint8_t calibration_command = 0;
volatile uint32_t calibration_turns = 10;
/* Status: 0 = uncalibrated, 1 = measuring,
 *         2 = manually calibrated, 3 = invalid. */
volatile uint8_t calibration_status = 2;
volatile int32_t calibration_start_total = 0;
volatile uint32_t calibration_counts = 11321;

uint16_t encoder_previous = 0;
uint32_t previous_time = 0;

static volatile EncoderRecord encoder_queue[ENCODER_QUEUE_SIZE];
static volatile uint32_t queue_head = 0;
static volatile uint32_t queue_tail = 0;
static volatile uint8_t acquisition_ready = 0;
static uint32_t acquisition_start_ms = 0;
static uint32_t previous_cycles = 0;
static uint32_t sample_tick_count = 0;
static int64_t calibration_start_position = 0;
static char telemetry_line[192];
static uint8_t telemetry_pending = 0;
static uint16_t telemetry_length = 0;
static const char telemetry_header[] =
    "time_ms,encoder_count,rpm,omega_rad_s,encoder_total,delta_counts,"
    "sample_us,rpm_valid,sequence,dropped_samples,timing_faults,encoder_a,encoder_b\r\n";
static uint8_t telemetry_header_sent = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART3_UART_Init(void);
/* USER CODE BEGIN PFP */
static void Encoder_Sample(uint32_t now, uint32_t cycles);
static void Telemetry_Process(void);
static void Telemetry_Fixed3(char *output, size_t size, float value);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* Called from the existing 1 ms SysTick, never from an encoder edge IRQ.
 * SysTick priority 0 preempts the lower-priority UART interrupt.
 * No formatting, serial wait, or heap allocation is performed here. */
void Encoder_AcquisitionTick(void)
{
  if (!acquisition_ready)
  {
    return;
  }
  if (acquisition_ready == 1U)
  {
    /* Establish the baseline on a tick boundary, then wait a full 10 ms. */
    encoder_previous = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
    previous_time = HAL_GetTick();
    acquisition_start_ms = previous_time;
    previous_cycles = DWT->CYCCNT;
    acquisition_ready = 2;
    return;
  }
  if (++sample_tick_count >= ENCODER_SAMPLE_PERIOD_MS)
  {
    uint32_t begin = DWT->CYCCNT;
    sample_tick_count = 0;
    Encoder_Sample(HAL_GetTick(), begin);
    uint32_t duration = DWT->CYCCNT - begin;
    if (duration > encoder_isr_max_cycles)
    {
      encoder_isr_max_cycles = duration;
    }
  }
}

static void Encoder_Sample(uint32_t now, uint32_t cycles)
{
  uint32_t elapsed_ms = now - previous_time;
  uint32_t elapsed_cycles = cycles - previous_cycles;
  encoder_count = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
  encoder_delta = Encoder_Delta16(encoder_count, encoder_previous);
  encoder_position_counts += encoder_delta;
  encoder_total = Encoder_WrappedTotal32(encoder_position_counts);
  encoder_sample_ms = elapsed_ms;
  encoder_sample_us = elapsed_cycles / (SystemCoreClock / 1000000U);
  encoder_time_ms = now - acquisition_start_ms;
  if ((elapsed_ms != ENCODER_SAMPLE_PERIOD_MS) ||
      (encoder_sample_us < 9000U) || (encoder_sample_us > 11000U))
  {
    ++encoder_timing_faults;
  }
  encoder_a = (uint8_t)HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_6);
  encoder_b = (uint8_t)HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_5);
  encoder_direction = (encoder_delta > 0) ? 1 : ((encoder_delta < 0) ? -1 : 0);
  encoder_counts_per_second = elapsed_cycles ?
      ((float)encoder_delta * (float)SystemCoreClock) / (float)elapsed_cycles : 0.0f;

  if (calibration_command == 1U)
  {
    calibration_start_total = encoder_total;
    calibration_start_position = encoder_position_counts;
    calibration_counts = 0;
    counts_per_rev = 0.0f;
    calibration_status = 1;
    calibration_command = 0;
  }
  else if (calibration_command == 2U)
  {
    if ((calibration_status == 1U) && (calibration_turns > 0U))
    {
      int64_t measured = encoder_position_counts - calibration_start_position;
      if (measured < 0) { measured = -measured; }
      if ((measured > 0) && (measured <= UINT32_MAX))
      {
        calibration_counts = (uint32_t)measured;
        counts_per_rev = (float)calibration_counts / (float)calibration_turns;
        calibration_status = 2;
      }
      else { calibration_status = 3; }
    }
    else { calibration_status = 3; }
    calibration_command = 0;
  }

  float cpr = counts_per_rev;
  rpm_valid = isfinite(cpr) && (cpr > 0.0f) && (elapsed_cycles != 0U);
  motor_rpm_signed = rpm_valid ?
      Encoder_Rpm(encoder_delta, cpr, elapsed_cycles, SystemCoreClock) : 0.0f;
  motor_rpm = fabsf(motor_rpm_signed); /* Existing SWV magnitude preserved. */
  motor_omega_rad_s = motor_rpm_signed * (ENCODER_TWO_PI / 60.0f);
  encoder_previous = encoder_count;
  previous_time = now;
  previous_cycles = cycles;
  ++encoder_sequence;

  uint32_t next = (queue_head + 1U) % ENCODER_QUEUE_SIZE;
  if (next != queue_tail)
  {
    EncoderRecord record = {
      .time_ms = encoder_time_ms, .count = encoder_count, .delta = encoder_delta,
      .position = encoder_position_counts, .rpm = motor_rpm_signed,
      .omega = motor_omega_rad_s, .sample_us = encoder_sample_us,
      .sequence = encoder_sequence, .dropped = telemetry_dropped_samples,
      .timing_faults = encoder_timing_faults, .valid = rpm_valid,
      .a = encoder_a, .b = encoder_b
    };
    encoder_queue[queue_head] = record;
    __DMB();
    queue_head = next;
  }
  else
  {
    ++telemetry_dropped_samples; /* Never delay sampling to wait for the PC. */
  }
}

/* Integer formatting avoids enabling newlib's large printf float support. */
static void Telemetry_Fixed3(char *output, size_t size, float value)
{
  if (!isfinite(value) || (fabsf(value) > 2000000.0f))
  {
    (void)snprintf(output, size, "nan");
    return;
  }
  int32_t milli = (int32_t)(value * 1000.0f + ((value < 0.0f) ? -0.5f : 0.5f));
  uint32_t magnitude = (milli < 0) ? (uint32_t)(-milli) : (uint32_t)milli;
  (void)snprintf(output, size, "%s%lu.%03lu", (milli < 0) ? "-" : "",
                 (unsigned long)(magnitude / 1000U),
                 (unsigned long)(magnitude % 1000U));
}

static void Telemetry_Process(void)
{
  if (huart3.gState != HAL_UART_STATE_READY) { return; }
  if (!telemetry_header_sent)
  {
    if (HAL_UART_Transmit_IT(&huart3, (const uint8_t *)telemetry_header,
                            sizeof(telemetry_header) - 1U) == HAL_OK)
    {
      telemetry_header_sent = 1;
    }
    return;
  }
  if (!telemetry_pending)
  {
    if (queue_tail == queue_head) { return; }
    __DMB();
    EncoderRecord record = encoder_queue[queue_tail];
    __DMB();
    queue_tail = (queue_tail + 1U) % ENCODER_QUEUE_SIZE;
    char rpm_text[20], omega_text[20], position_text[21];
    Telemetry_Fixed3(rpm_text, sizeof(rpm_text), record.rpm);
    Telemetry_Fixed3(omega_text, sizeof(omega_text), record.omega);
    Encoder_FormatPosition(position_text, record.position);
    int length = snprintf(telemetry_line, sizeof(telemetry_line),
        "%lu,%u,%s,%s,%s,%d,%lu,%u,%lu,%lu,%lu,%u,%u\r\n",
        (unsigned long)record.time_ms, (unsigned int)record.count,
        rpm_text, omega_text, position_text, (int)record.delta,
        (unsigned long)record.sample_us, (unsigned int)record.valid,
        (unsigned long)record.sequence, (unsigned long)record.dropped,
        (unsigned long)record.timing_faults,
        (unsigned int)record.a, (unsigned int)record.b);
    if ((length <= 0) || ((size_t)length >= sizeof(telemetry_line)))
    {
      ++telemetry_uart_errors;
      return;
    }
    telemetry_length = (uint16_t)length;
    telemetry_pending = 1;
  }
  /* Static buffer remains unchanged until HAL reports TX complete. */
  HAL_StatusTypeDef status = HAL_UART_Transmit_IT(&huart3,
      (const uint8_t *)telemetry_line, telemetry_length);
  if (status == HAL_OK) { telemetry_pending = 0; }
  else if (status != HAL_BUSY) { ++telemetry_uart_errors; }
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

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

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
  MX_TIM3_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */

  if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL)
      != HAL_OK)
  {
      Error_Handler();
  }

  encoder_previous =
      (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);

  previous_time = HAL_GetTick();
  acquisition_start_ms = previous_time;
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55U;
  /* Do not reset CYCCNT: SWV may already be using it. */
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  previous_cycles = DWT->CYCCNT;
  acquisition_ready = 1;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    Telemetry_Process();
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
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
  sConfig.IC1Filter = 8;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 8;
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

/** USART3 connects PD8/PD9 to the existing ST-LINK virtual COM port. */
static void MX_USART3_UART_Init(void)
{
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 230400;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK) { Error_Handler(); }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  { Error_Handler(); }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  { Error_Handler(); }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK) { Error_Handler(); }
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
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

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
