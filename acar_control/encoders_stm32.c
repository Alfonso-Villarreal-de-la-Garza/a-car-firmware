#include "encoders_stm32.h"

#include "encoder_math.h"
#include "encoder_peripheral_health.h"
#include "stm32h7xx_hal.h"
#include <math.h>
#include <stddef.h>

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t pin;
} EncoderPin;

typedef struct
{
  TIM_TypeDef *timer;
  EncoderPin a;
  EncoderPin b;
  uint32_t alternate;
} EncoderInput;

static const EncoderInput inputs[ENCODER_BANK_SIZE] = {
  {TIM8, {GPIOC, GPIO_PIN_6}, {GPIOC, GPIO_PIN_7}, GPIO_AF3_TIM8},
  {TIM3, {GPIOB, GPIO_PIN_4}, {GPIOB, GPIO_PIN_5}, GPIO_AF2_TIM3},
  {TIM4, {GPIOD, GPIO_PIN_12}, {GPIOD, GPIO_PIN_13}, GPIO_AF2_TIM4},
  {NULL, {GPIOB, GPIO_PIN_10}, {GPIOD, GPIO_PIN_11}, GPIO_AF3_LPTIM2}
};

EncoderBankReading encoder_readings[ENCODER_BANK_SIZE];
static bool have_baseline[ENCODER_BANK_SIZE];

static void ConfigurePin(EncoderPin pin, uint32_t alternate)
{
  GPIO_InitTypeDef config = {
    .Pin = pin.pin,
    .Mode = GPIO_MODE_AF_PP,
    .Pull = GPIO_PULLUP,
    .Speed = GPIO_SPEED_FREQ_LOW,
    .Alternate = alternate
  };
  HAL_GPIO_Init(pin.port, &config);
}

static bool StartTimerEncoder(TIM_TypeDef *timer)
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
  return HAL_TIM_Encoder_Init(&handle, &config) == HAL_OK &&
         HAL_TIM_Encoder_Start(&handle, TIM_CHANNEL_ALL) == HAL_OK;
}

static bool StartLowPowerEncoder(void)
{
  __HAL_RCC_LPTIM2_CONFIG(RCC_LPTIM2CLKSOURCE_PCLK4);
  __HAL_RCC_LPTIM2_CLK_ENABLE();
  __HAL_RCC_LPTIM2_FORCE_RESET();
  __HAL_RCC_LPTIM2_RELEASE_RESET();
  LPTIM2->CFGR2 = 0;
  LPTIM2->CFGR = LPTIM_CFGR_ENC | LPTIM_CFGR_CKPOL_1;
  LPTIM2->CR = LPTIM_CR_ENABLE;
  LPTIM2->ICR = LPTIM_ICR_ARROKCF;
  LPTIM2->ARR = UINT16_MAX;
  uint32_t start = HAL_GetTick();
  while ((LPTIM2->ISR & LPTIM_ISR_ARROK) == 0U)
  {
    if (HAL_GetTick() - start >= 10U)
    {
      return false;
    }
  }
  LPTIM2->CR |= LPTIM_CR_CNTSTRT;
  return true;
}

static bool TimerClockEnabled(const TIM_TypeDef *timer)
{
  if (timer == TIM8) { return (RCC->APB2ENR & RCC_APB2ENR_TIM8EN) != 0U; }
  if (timer == TIM3) { return (RCC->APB1LENR & RCC_APB1LENR_TIM3EN) != 0U; }
  if (timer == TIM4) { return (RCC->APB1LENR & RCC_APB1LENR_TIM4EN) != 0U; }
  return false;
}

static bool LowPowerClockEnabled(void)
{
  return (RCC->APB4ENR & RCC_APB4ENR_LPTIM2EN) != 0U;
}

static bool ReadCount(unsigned index, uint16_t *count)
{
  TIM_TypeDef *timer = inputs[index].timer;
  if (timer != NULL)
  {
    // Do not interpret a gated peripheral's zero bus reads as zero speed.
    if (!TimerClockEnabled(timer)) { return false; }
    const EncoderTimerSnapshot registers = {
      .clock_enabled = true, .cr1 = timer->CR1, .smcr = timer->SMCR,
      .ccmr1 = timer->CCMR1, .ccer = timer->CCER, .arr = timer->ARR,
      .psc = timer->PSC, .cnt = timer->CNT
    };
    uint16_t candidate;
    if (!EncoderTimer_ReadHealthy(&registers, &candidate) ||
        !TimerClockEnabled(timer) || (timer->CR1 & TIM_CR1_CEN) == 0U) { return false; }
    *count = candidate;
    return true;
  }
  if (!LowPowerClockEnabled() || (LPTIM2->CR & LPTIM_CR_ENABLE) == 0U) { return false; }
  uint32_t previous = LPTIM2->CNT;
  for (unsigned attempt = 0; attempt < 8U; ++attempt)
  {
    uint32_t current = LPTIM2->CNT;
    if (current == previous)
    {
      const EncoderLowPowerSnapshot registers = {
        .clock_enabled = LowPowerClockEnabled(), .cr = LPTIM2->CR,
        .cfgr = LPTIM2->CFGR, .cfgr2 = LPTIM2->CFGR2,
        .arr = LPTIM2->ARR, .cnt = current
      };
      uint16_t candidate;
      if (!EncoderLowPower_ReadHealthy(&registers, &candidate) ||
          !LowPowerClockEnabled() || (LPTIM2->CR & LPTIM_CR_ENABLE) == 0U) { return false; }
      *count = candidate;
      return true;
    }
    previous = current;
  }
  return false;
}

bool EncoderBank_Init(void)
{
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_TIM8_CLK_ENABLE();
  __HAL_RCC_TIM3_CLK_ENABLE();
  __HAL_RCC_TIM4_CLK_ENABLE();
  for (unsigned index = 0; index < ENCODER_BANK_SIZE; ++index)
  {
    encoder_readings[index] = (EncoderBankReading){0};
    have_baseline[index] = false;
    ConfigurePin(inputs[index].a, inputs[index].alternate);
    ConfigurePin(inputs[index].b, inputs[index].alternate);
    if (inputs[index].timer != NULL && !StartTimerEncoder(inputs[index].timer))
    {
      return false;
    }
  }
  if (!StartLowPowerEncoder())
  {
    return false;
  }
  for (unsigned index = 0; index < ENCODER_BANK_SIZE; ++index)
  {
    if (!ReadCount(index, &encoder_readings[index].count))
    {
      return false;
    }
    have_baseline[index] = true;
  }
  return true;
}

void EncoderBank_Sample(uint32_t now_ms, float elapsed_seconds,
                        const float counts_per_rev[ENCODER_BANK_SIZE],
                        const int8_t signs[ENCODER_BANK_SIZE])
{
  bool timing_valid = isfinite(elapsed_seconds) && elapsed_seconds > 0.0f;
  for (unsigned index = 0; index < ENCODER_BANK_SIZE; ++index)
  {
    EncoderBankReading *reading = &encoder_readings[index];
    reading->valid = false;
    reading->rpm = 0.0f;
    reading->delta = 0;
    reading->sample_ms = now_ms;
    reading->a = (uint8_t)HAL_GPIO_ReadPin(inputs[index].a.port, inputs[index].a.pin);
    reading->b = (uint8_t)HAL_GPIO_ReadPin(inputs[index].b.port, inputs[index].b.pin);
    uint16_t count;
    if (!ReadCount(index, &count))
    {
      ++reading->read_errors;
      have_baseline[index] = false;
      continue;
    }
    if (!have_baseline[index])
    {
      reading->count = count;
      have_baseline[index] = true;
      continue;
    }

    int16_t delta = Encoder_Delta16(count, reading->count);
    reading->count = count;
    /* Exactly half a turn of the 16-bit modulus has ambiguous sign. */
    if (delta == INT16_MIN)
    {
      ++reading->read_errors;
      continue;
    }
    reading->delta = delta;
    reading->position += delta;
    if (!timing_valid || counts_per_rev == NULL || signs == NULL ||
        !isfinite(counts_per_rev[index]) || counts_per_rev[index] <= 0.0f ||
        (signs[index] != 1 && signs[index] != -1))
    {
      continue;
    }
    float rpm = (float)signs[index] * (float)delta * 60.0f /
                (counts_per_rev[index] * elapsed_seconds);
    if (isfinite(rpm))
    {
      reading->rpm = rpm;
      reading->valid = true;
    }
  }
}
