#include "../motor_output_stm32.h"
#include "fake_hal/stm32h7xx_hal.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#ifdef TEST_SINGLE_DRIVER
#define TEST_ACTIVE_MOTOR_COUNT 1U
#define TEST_CHANNEL_MASK 1U
#define TEST_FAIL_CHANNEL TIM_CHANNEL_1
#else
#define TEST_ACTIVE_MOTOR_COUNT 3U
#define TEST_CHANNEL_MASK 7U
#define TEST_FAIL_CHANNEL TIM_CHANNEL_2
#endif

GPIO_TypeDef fake_gpio_d, fake_gpio_e, fake_gpio_f, fake_gpio_g;
TIM_TypeDef fake_tim1;
static uint32_t hclk = 64000000U;
static uint32_t pclk2 = 64000000U;
static uint32_t configured, started, preloaded, period;
static int fail_channel = -1;
static bool fail_start;
static bool fail_init;

static uint32_t *Compare(TIM_TypeDef *timer, uint32_t channel)
{
  switch (channel)
  {
    case TIM_CHANNEL_1: return &timer->CCR1;
    case TIM_CHANNEL_2: return &timer->CCR2;
    case TIM_CHANNEL_3: return &timer->CCR3;
    case TIM_CHANNEL_4: return &timer->CCR4;
    default: assert(false); return NULL;
  }
}

void HAL_GPIO_Init(GPIO_TypeDef *port, const GPIO_InitTypeDef *config)
{
  assert(config->Alternate == GPIO_AF1_TIM1);
  for (unsigned pin = 0; pin < 16; ++pin)
  {
    if ((config->Pin & (1U << pin)) != 0U) { port->mode[pin] = config->Mode; }
  }
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, uint32_t level)
{
  if (level == GPIO_PIN_RESET) { port->output &= (uint16_t)~pins; }
  else { port->output |= pins; }
}

uint32_t HAL_RCC_GetHCLKFreq(void) { return hclk; }
uint32_t HAL_RCC_GetPCLK2Freq(void) { return pclk2; }

uint32_t HAL_TIM_PWM_Init(TIM_HandleTypeDef *handle)
{
  assert(handle->Instance == TIM1);
  assert(handle->Init.Prescaler == 0U);
  period = handle->Init.Period;
  return fail_init ? HAL_ERROR : HAL_OK;
}

uint32_t HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *handle,
                                  const TIM_OC_InitTypeDef *config,
                                  uint32_t channel)
{
  assert(handle->Instance == TIM1);
  assert(config->Pulse == 0U && config->OCMode == TIM_OCMODE_PWM1);
  if ((int)channel == fail_channel && !fail_start) { return HAL_ERROR; }
  configured |= 1U << (channel / 4U);
  *Compare(handle->Instance, channel) = config->Pulse;
  return HAL_OK;
}

uint32_t HAL_TIM_PWM_Start(TIM_HandleTypeDef *handle, uint32_t channel)
{
  assert(handle->Instance == TIM1);
  if ((int)channel == fail_channel && fail_start) { return HAL_ERROR; }
  started |= 1U << (channel / 4U);
  return HAL_OK;
}

void FakeTimPreload(TIM_HandleTypeDef *handle, uint32_t channel)
{
  assert(handle->Instance == TIM1);
  preloaded |= 1U << (channel / 4U);
}

uint32_t FakeTimGetCompare(const TIM_HandleTypeDef *handle, uint32_t channel)
{
  return *Compare(handle->Instance, channel);
}

void FakeTimSetCompare(TIM_HandleTypeDef *handle, uint32_t channel, uint32_t value)
{
  *Compare(handle->Instance, channel) = value;
}

static void AssertStopped(void)
{
  const unsigned pwm_pins[] = {0, 9, 11, 13, 14};
  for (unsigned index = 0; index < sizeof(pwm_pins) / sizeof(pwm_pins[0]); ++index)
  {
    unsigned pin = pwm_pins[index];
    assert(fake_gpio_e.mode[pin] == GPIO_MODE_OUTPUT_PP);
    assert((fake_gpio_e.output & (1U << pin)) == 0U);
  }
  assert(fake_gpio_g.mode[12] == GPIO_MODE_OUTPUT_PP);
  assert(fake_gpio_g.mode[14] == GPIO_MODE_OUTPUT_PP);
  assert(fake_gpio_f.mode[3] == GPIO_MODE_OUTPUT_PP);
  assert(fake_gpio_d.mode[14] == GPIO_MODE_OUTPUT_PP);
  assert((fake_gpio_g.output & (GPIO_PIN_12 | GPIO_PIN_14)) == 0U);
  assert((fake_gpio_f.output & GPIO_PIN_3) == 0U);
  assert((fake_gpio_d.output & GPIO_PIN_14) == 0U);
  assert(fake_tim1.CCR1 == 0 && fake_tim1.CCR2 == 0 &&
         fake_tim1.CCR3 == 0 && fake_tim1.CCR4 == 0);
}

static void TestIndependentOutputs(void)
{
  assert(MotorOutput_Init());
  AssertStopped();
  assert(period == 3199U && configured == TEST_CHANNEL_MASK &&
         started == TEST_CHANNEL_MASK && preloaded == TEST_CHANNEL_MASK);
  assert(MotorOutput_Wake());
  assert(fake_gpio_e.mode[9] == GPIO_MODE_AF_PP);
  assert(fake_gpio_e.mode[11] ==
         (TEST_ACTIVE_MOTOR_COUNT > 1U ? GPIO_MODE_AF_PP : GPIO_MODE_OUTPUT_PP));
  assert(fake_gpio_e.mode[13] ==
         (TEST_ACTIVE_MOTOR_COUNT > 2U ? GPIO_MODE_AF_PP : GPIO_MODE_OUTPUT_PP));
  assert(fake_gpio_e.mode[14] == GPIO_MODE_OUTPUT_PP);
  const float duties[] = {0.1f, 0.25f, 0.5f};
  for (unsigned wheel = 0; wheel < TEST_ACTIVE_MOTOR_COUNT; ++wheel)
  {
    assert(MotorOutput_SetDuty(wheel, duties[wheel]));
  }
  assert(fake_tim1.CCR1 == 320U);
  assert(fake_tim1.CCR2 == (TEST_ACTIVE_MOTOR_COUNT > 1U ? 800U : 0U));
  assert(fake_tim1.CCR3 == (TEST_ACTIVE_MOTOR_COUNT > 2U ? 1600U : 0U));
  assert(fake_tim1.CCR4 == 0U);
  assert(!MotorOutput_SetDirection(0, false));
  assert(!MotorOutput_SetDirection(0, true));
  assert(MotorOutput_SetDuty(3, 0.0f));
  fake_tim1.CCR2 = 17U;
  fake_tim1.CCR3 = 23U;
  fake_tim1.CCR4 = 31U;
  MotorOutput_Sleep();
  AssertStopped();
  assert(MotorOutput_Wake());
  assert(MotorOutput_SetDirection(0, false));
  assert(MotorOutput_SetDirection(1, false));
  assert(MotorOutput_SetDirection(2, false));
  assert(MotorOutput_SetDirection(3, false));
  fake_tim1.CCR1 = 1U;
  assert(!MotorOutput_SetDirection(0, false));
  MotorOutput_Sleep();
  AssertStopped();
  assert(MotorOutput_Wake());
  assert(MotorOutput_FaultMask() == 0U);
}

static void TestInvalidCommandsStopAll(void)
{
  const float bad_duties[] = {-0.1f, 1.1f, NAN, INFINITY};
  for (unsigned index = 0; index < sizeof(bad_duties) / sizeof(bad_duties[0]); ++index)
  {
    assert(MotorOutput_Wake());
    for (unsigned wheel = 0; wheel < TEST_ACTIVE_MOTOR_COUNT; ++wheel)
    {
      assert(MotorOutput_SetDuty(wheel, 0.4f - 0.1f * wheel));
    }
    assert(!MotorOutput_SetDuty(0, bad_duties[index]));
    AssertStopped();
  }
  for (unsigned wheel = TEST_ACTIVE_MOTOR_COUNT; wheel < 4U; ++wheel)
  {
    assert(MotorOutput_Wake());
    assert(MotorOutput_SetDuty(0, 0.4f));
    assert(!MotorOutput_SetDuty(wheel, 0.1f));
    AssertStopped();
  }
  assert(!MotorOutput_SetDuty(0, 0.1f));
  AssertStopped();
  assert(MotorOutput_Wake());
  assert(!MotorOutput_SetDuty(4, 0.0f));
  AssertStopped();
}

static void TestInitializationFailures(void)
{
  hclk = 32000000U;
  assert(!MotorOutput_Init());
  assert(!MotorOutput_Wake());
  AssertStopped();
  hclk = 64000000U;
  pclk2 = 32000000U;
  assert(!MotorOutput_Init());
  assert(!MotorOutput_Wake());
  AssertStopped();
  pclk2 = 64000000U;
  fail_init = true;
  assert(!MotorOutput_Init());
  assert(!MotorOutput_Wake());
  AssertStopped();
  fail_init = false;
  for (unsigned stage = 0; stage < 2; ++stage)
  {
    fail_channel = (int)TEST_FAIL_CHANNEL;
    fail_start = stage != 0U;
    assert(!MotorOutput_Init());
    assert(!MotorOutput_Wake());
    AssertStopped();
  }
  fail_channel = -1;
  assert(MotorOutput_Init());
  AssertStopped();
}

int main(void)
{
  memset(&fake_gpio_d, 0xff, sizeof(fake_gpio_d));
  memset(&fake_gpio_e, 0xff, sizeof(fake_gpio_e));
  memset(&fake_gpio_f, 0xff, sizeof(fake_gpio_f));
  memset(&fake_gpio_g, 0xff, sizeof(fake_gpio_g));
  TestIndependentOutputs();
  TestInvalidCommandsStopAll();
  TestInitializationFailures();
#ifdef TEST_SINGLE_DRIVER
  puts("Single-motor DRV8871 output tests passed");
#else
  puts("Three-motor DRV8871 output tests passed");
#endif
  return 0;
}
