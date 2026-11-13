#include "main.h"
#include "encoder_format.h"
#include "encoder_math.h"
#include <stdbool.h>
#include <stdio.h>

#define SAMPLE_MS 10U
#define REPORT_MS 200U
#define BENCH_COUNTS_PER_REV 1132.1f

enum { LF, RF, LB, RB, ENCODER_COUNT };

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t pin;
} Pin;

typedef struct
{
  const char *label;
  TIM_TypeDef *timer;
  Pin a;
  Pin b;
  uint32_t alternate;
} EncoderInput;

typedef struct
{
  int64_t position;
  uint32_t read_errors;
  float rpm;
  uint16_t count;
  int16_t delta;
  uint8_t a;
  uint8_t b;
} EncoderReading;

static const EncoderInput inputs[ENCODER_COUNT] = {
  [LF] = {"LF", TIM8, {GPIOC, GPIO_PIN_6}, {GPIOC, GPIO_PIN_7}, GPIO_AF3_TIM8},
  [RF] = {"RF", TIM3, {GPIOB, GPIO_PIN_4}, {GPIOB, GPIO_PIN_5}, GPIO_AF2_TIM3},
  [LB] = {"LB", TIM4, {GPIOD, GPIO_PIN_12}, {GPIOD, GPIO_PIN_13}, GPIO_AF2_TIM4},
  [RB] = {"RB", NULL, {GPIOB, GPIO_PIN_10}, {GPIOD, GPIO_PIN_11}, GPIO_AF3_LPTIM2},
};

volatile EncoderReading encoder[ENCODER_COUNT];
volatile uint32_t bench_ready;
static bool have_baseline[ENCODER_COUNT];
static uint32_t last_read_ms[ENCODER_COUNT];
static UART_HandleTypeDef uart = {.Instance = USART3};

static void ConfigurePin(Pin pin, uint32_t mode, uint32_t pull, uint32_t alternate)
{
  GPIO_InitTypeDef config = {
    .Pin = pin.pin, .Mode = mode, .Pull = pull,
    .Speed = GPIO_SPEED_FREQ_LOW, .Alternate = alternate
  };
  HAL_GPIO_Init(pin.port, &config);
}

static void DisableDrivers(void)
{
  __HAL_RCC_GPIOE_CLK_ENABLE();
  uint16_t pins = GPIO_PIN_0 | GPIO_PIN_9 | GPIO_PIN_11 | GPIO_PIN_13 | GPIO_PIN_14;
  HAL_GPIO_WritePin(GPIOE, pins, GPIO_PIN_RESET);
  ConfigurePin((Pin){GPIOE, pins}, GPIO_MODE_OUTPUT_PP, GPIO_NOPULL, 0);
}

static void StartTimerEncoder(TIM_TypeDef *timer)
{
  TIM_HandleTypeDef handle = {
    .Instance = timer,
    .Init = {
      .CounterMode = TIM_COUNTERMODE_UP,
      .Period = UINT16_MAX,
      .ClockDivision = TIM_CLOCKDIVISION_DIV1,
      .AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE
    }
  };
  TIM_Encoder_InitTypeDef config = {
    .EncoderMode = TIM_ENCODERMODE_TI12,
    .IC1Polarity = TIM_ICPOLARITY_RISING,
    .IC1Selection = TIM_ICSELECTION_DIRECTTI,
    .IC1Prescaler = TIM_ICPSC_DIV1,
    .IC1Filter = 8,
    .IC2Polarity = TIM_ICPOLARITY_RISING,
    .IC2Selection = TIM_ICSELECTION_DIRECTTI,
    .IC2Prescaler = TIM_ICPSC_DIV1,
    .IC2Filter = 8
  };
  if (HAL_TIM_Encoder_Init(&handle, &config) != HAL_OK ||
      HAL_TIM_Encoder_Start(&handle, TIM_CHANNEL_ALL) != HAL_OK)
  {
    Error_Handler();
  }
}

static void StartLowPowerEncoder(void)
{
  __HAL_RCC_LPTIM2_CONFIG(RCC_LPTIM2CLKSOURCE_PCLK4);
  __HAL_RCC_LPTIM2_CLK_ENABLE();
  LPTIM2->CFGR2 = 0; /* Route both inputs from GPIO. */
  LPTIM2->CFGR = LPTIM_CFGR_ENC | LPTIM_CFGR_CKPOL_1;
  LPTIM2->CR = LPTIM_CR_ENABLE;
  LPTIM2->ICR = LPTIM_ICR_ARROKCF;
  LPTIM2->ARR = UINT16_MAX;
  uint32_t start = HAL_GetTick();
  while ((LPTIM2->ISR & LPTIM_ISR_ARROK) == 0U)
  {
    if (HAL_GetTick() - start >= SAMPLE_MS)
    {
      Error_Handler();
    }
  }
  LPTIM2->CR |= LPTIM_CR_CNTSTRT;
}

static bool ReadCount(unsigned index, uint16_t *count)
{
  if (index != RB)
  {
    *count = (uint16_t)inputs[index].timer->CNT;
    return true;
  }
  uint32_t previous = LPTIM2->CNT;
  for (unsigned attempt = 0; attempt < 8; ++attempt)
  {
    uint32_t current = LPTIM2->CNT;
    if (current == previous)
    {
      *count = (uint16_t)current;
      return true;
    }
    previous = current;
  }
  return false;
}

static void SampleEncoders(uint32_t now)
{
  for (unsigned index = 0; index < ENCODER_COUNT; ++index)
  {
    const EncoderInput *input = &inputs[index];
    volatile EncoderReading *reading = &encoder[index];
    reading->a = (uint8_t)HAL_GPIO_ReadPin(input->a.port, input->a.pin);
    reading->b = (uint8_t)HAL_GPIO_ReadPin(input->b.port, input->b.pin);
    uint16_t count;
    if (!ReadCount(index, &count))
    {
      ++reading->read_errors;
      reading->delta = 0;
      reading->rpm = 0.0f;
      continue;
    }
    if (have_baseline[index])
    {
      reading->delta = Encoder_Delta16(count, reading->count);
      reading->position += reading->delta;
      reading->rpm = Encoder_Rpm(reading->delta, BENCH_COUNTS_PER_REV,
                                 now - last_read_ms[index], 1000U);
    }
    have_baseline[index] = true;
    reading->count = count;
    last_read_ms[index] = now;
  }
}

static void ReportEncoders(uint32_t sample_ms)
{
  char line[256];
  size_t used = (size_t)snprintf(line, sizeof(line), "t=%lu ",
                                 (unsigned long)sample_ms);
  for (unsigned index = 0; index < ENCODER_COUNT; ++index)
  {
    const volatile EncoderReading *reading = &encoder[index];
    char position[21];
    Encoder_FormatPosition(position, reading->position);
    int length = snprintf(line + used, sizeof(line) - used,
                          "%s=%s A/B=%u/%u err=%lu%s",
                          inputs[index].label, position, (unsigned)reading->a,
                          (unsigned)reading->b, (unsigned long)reading->read_errors,
                          index == RB ? "\r\n" : " | ");
    if (length < 0 || (size_t)length >= sizeof(line) - used)
    {
      return;
    }
    used += (size_t)length;
  }
  HAL_UART_Transmit(&uart, (const uint8_t *)line, (uint16_t)used, 10U);
}

int main(void)
{
  DisableDrivers();
  SystemCoreClockUpdate();
  HAL_Init();

  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_TIM8_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();
  __HAL_RCC_TIM4_CLK_ENABLE();
  for (unsigned index = 0; index < ENCODER_COUNT; ++index)
  {
    const EncoderInput *input = &inputs[index];
    ConfigurePin(input->a, GPIO_MODE_AF_PP, GPIO_PULLUP, input->alternate);
    ConfigurePin(input->b, GPIO_MODE_AF_PP, GPIO_PULLUP, input->alternate);
    if (input->timer != NULL)
    {
      StartTimerEncoder(input->timer);
    }
  }
  StartLowPowerEncoder();

  __HAL_RCC_USART3_CLK_ENABLE();
  ConfigurePin((Pin){GPIOD, GPIO_PIN_8}, GPIO_MODE_AF_PP, GPIO_NOPULL, GPIO_AF7_USART3);
  uart.Init = (UART_InitTypeDef){
    .BaudRate = 230400, .WordLength = UART_WORDLENGTH_8B,
    .StopBits = UART_STOPBITS_1, .Parity = UART_PARITY_NONE,
    .Mode = UART_MODE_TX, .HwFlowCtl = UART_HWCONTROL_NONE,
    .OverSampling = UART_OVERSAMPLING_16, .ClockPrescaler = UART_PRESCALER_DIV1
  };
  if (HAL_UART_Init(&uart) != HAL_OK)
  {
    Error_Handler();
  }

  uint32_t last_sample = HAL_GetTick();
  SampleEncoders(last_sample);
  uint32_t last_report = last_sample;
  bench_ready = 1;
  while (1)
  {
    uint32_t now = HAL_GetTick();
    if (now - last_sample >= SAMPLE_MS)
    {
      SampleEncoders(now);
      last_sample = now;
    }
    if (now - last_report >= REPORT_MS)
    {
      ReportEncoders(last_sample);
      last_report = now;
    }
  }
}

void SysTick_Handler(void)
{
  HAL_IncTick();
}

void Error_Handler(void)
{
  bench_ready = 0;
  __disable_irq();
  while (1) {}
}
