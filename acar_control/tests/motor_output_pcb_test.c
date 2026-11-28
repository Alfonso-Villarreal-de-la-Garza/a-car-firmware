#include "../motor_output_stm32.h"
#include "fake_hal/stm32h7xx_hal.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

GPIO_TypeDef fake_gpio_d, fake_gpio_e, fake_gpio_f, fake_gpio_g;
TIM_TypeDef fake_tim1;
static unsigned configured, started, preloaded;
static uint32_t fake_tick;
static uint8_t wake_fault_mask;
static unsigned wake_calls;
uint32_t HAL_GetTick(void) { return fake_tick; }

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

static void AssertZeroCompares(void)
{
  assert(fake_tim1.CCR1 == 0U && fake_tim1.CCR2 == 0U);
  assert(fake_tim1.CCR3 == 0U && fake_tim1.CCR4 == 0U);
}

static void AssertSleeping(void)
{
  assert((fake_gpio_e.output & GPIO_PIN_0) == 0U);
  AssertZeroCompares();
}

void HAL_GPIO_Init(GPIO_TypeDef *port, const GPIO_InitTypeDef *config)
{
  assert(config->Pull == GPIO_NOPULL);
  for (unsigned pin = 0; pin < 16U; ++pin)
  {
    if (config->Pin & (1U << pin)) { port->mode[pin] = config->Mode; }
  }
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, uint32_t level)
{
  if (port == GPIOE && (pins & GPIO_PIN_0) && level == GPIO_PIN_SET)
  {
    /* Every wake must discard all stale PWM compares before nSLEEP rises. */
    AssertZeroCompares();
    assert(fake_tim1.EGR == TIM_EGR_UG);
    ++wake_calls;
    if (wake_fault_mask & 1U) { fake_gpio_d.input &= (uint16_t)~GPIO_PIN_7; }
    if (wake_fault_mask & 2U) { fake_gpio_d.input &= (uint16_t)~GPIO_PIN_3; }
    if (wake_fault_mask & 4U) { fake_gpio_e.input &= (uint16_t)~GPIO_PIN_4; }
    if (wake_fault_mask & 8U) { fake_gpio_e.input &= (uint16_t)~GPIO_PIN_5; }
  }
  if (level == GPIO_PIN_RESET) { port->output &= (uint16_t)~pins; }
  else { port->output |= pins; }
}

uint32_t HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pins)
{
  return (port->input & pins) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

uint32_t HAL_RCC_GetHCLKFreq(void) { return 64000000U; }
uint32_t HAL_RCC_GetPCLK2Freq(void) { return 64000000U; }

uint32_t HAL_TIM_PWM_Init(TIM_HandleTypeDef *handle)
{
  assert(handle->Instance == TIM1);
  assert(handle->Init.Prescaler == 0U && handle->Init.Period == 3199U);
  assert(handle->Init.CounterMode == TIM_COUNTERMODE_UP);
  AssertSleeping();
  return HAL_OK;
}

uint32_t HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *handle,
                                  const TIM_OC_InitTypeDef *config,
                                  uint32_t channel)
{
  assert(config->OCMode == TIM_OCMODE_PWM1 && config->Pulse == 0U);
  assert(config->OCPolarity == TIM_OCPOLARITY_HIGH);
  configured |= 1U << (channel / 4U);
  *Compare(handle->Instance, channel) = config->Pulse;
  return HAL_OK;
}

uint32_t HAL_TIM_PWM_Start(TIM_HandleTypeDef *handle, uint32_t channel)
{
  assert(handle->Instance == TIM1);
  AssertSleeping();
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
  assert((fake_gpio_e.output & GPIO_PIN_0) || value == 0U);
  *Compare(handle->Instance, channel) = value;
}

static void ClearFaultPins(void)
{
  fake_gpio_d.input |= GPIO_PIN_7 | GPIO_PIN_3;
  fake_gpio_e.input |= GPIO_PIN_4 | GPIO_PIN_5;
}

static void WakeReady(void)
{
  assert(MotorOutput_Wake());
  AssertZeroCompares();
  fake_tick += 2U;
  assert(MotorOutput_FaultMask() == 0U);
}

static void TestStartupFaultWindow(void)
{
  MotorOutput_Sleep();
  ClearFaultPins();
  wake_fault_mask = 3;
  fake_tick = 100;
  assert(MotorOutput_Wake());
  assert(MotorOutput_RawFaultMask() == 3U);
  assert(MotorOutput_FaultMask() == 0U);
  assert(MotorOutput_SetDuty(0, 0.8f));
  AssertZeroCompares();
  fake_tick = 101;
  for (unsigned repeat = 0; repeat < 20; ++repeat) {
    assert(MotorOutput_FaultMask() == 0U);
    assert(MotorOutput_SetDuty(0, 0.8f));
    AssertZeroCompares();
  }
  ClearFaultPins();
  fake_tick = 102;
  assert(MotorOutput_SetDuty(0, 0.8f));
  AssertZeroCompares();  // Elapsed time alone cannot grant output permission.
  assert(MotorOutput_FaultMask() == 0U);
  assert(MotorOutput_SetDuty(0, 0.8f));
  assert(fake_tim1.CCR1 == 2560U);
  fake_gpio_d.input &= (uint16_t)~GPIO_PIN_7;
  assert(MotorOutput_FaultMask() == 1U);  // Active fault has no debounce.
  ClearFaultPins();
  assert(MotorOutput_FaultMask() == 1U);
  MotorOutput_Sleep();
  assert(MotorOutput_FaultMask() == 0U);

  fake_tick = 200;
  assert(MotorOutput_Wake());
  fake_tick = 202;
  assert(MotorOutput_FaultMask() == 3U);  // Persistent wake fault not ignored.
  assert(!MotorOutput_SetDuty(0, 0.8f));
  AssertSleeping();
  ClearFaultPins();
  wake_fault_mask = 0;
  fake_tick = UINT32_MAX - 1U;
  assert(MotorOutput_Wake());
  fake_tick = 0;
  assert(MotorOutput_FaultMask() == 0U);
  assert(MotorOutput_SetDuty(0, 0.25f));
  assert(fake_tim1.CCR1 == 800U);
  MotorOutput_Sleep();
}

static void TestFaultMappingAndWake(void)
{
  GPIO_TypeDef *ports[] = {GPIOD, GPIOD, GPIOE, GPIOE};
  const uint16_t fault_pins[] = {GPIO_PIN_7, GPIO_PIN_3, GPIO_PIN_4, GPIO_PIN_5};
  assert(MotorOutput_FaultMask() == 0U);
  for (unsigned wheel = 0; wheel < 4U; ++wheel)
  {
    ports[wheel]->input &= (uint16_t)~fault_pins[wheel];
    assert(MotorOutput_FaultMask() == (1U << wheel));
    assert(!MotorOutput_Wake());
    AssertSleeping();
    ports[wheel]->input |= fault_pins[wheel];
  }
  assert(MotorOutput_Wake());
  assert(fake_gpio_e.output & GPIO_PIN_0);
}

static void TestIndependentDutyAndDirection(void)
{
  GPIO_TypeDef *ports[] = {GPIOG, GPIOG, GPIOF, GPIOD};
  const uint16_t phase_pins[] = {GPIO_PIN_14, GPIO_PIN_12, GPIO_PIN_3, GPIO_PIN_14};
  const uint32_t channels[] = {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4};
  for (unsigned wheel = 0; wheel < 4U; ++wheel)
  {
    WakeReady();
    assert(MotorOutput_SetDirection(wheel, true));
    assert(ports[wheel]->output & phase_pins[wheel]);
    assert(MotorOutput_SetDuty(wheel, 0.25f));
    for (unsigned other = 0; other < 4U; ++other)
    {
      assert(*Compare(TIM1, channels[other]) == (other == wheel ? 800U : 0U));
    }
    assert(!MotorOutput_SetDirection(wheel, false));
    assert(ports[wheel]->output & phase_pins[wheel]);
    assert(MotorOutput_SetDuty(wheel, 0.0f));
    assert(MotorOutput_SetDirection(wheel, false));
    assert((ports[wheel]->output & phase_pins[wheel]) == 0U);
  }
  WakeReady();
  for (unsigned wheel = 0; wheel < 4U; ++wheel)
  {
    assert(MotorOutput_SetDuty(wheel, 0.4f));
  }
  MotorOutput_Sleep();
  AssertSleeping();
  assert(fake_tim1.EGR == TIM_EGR_UG);
  /* Even directly stale compares are erased before waking all four bridges. */
  fake_tim1.CCR1 = 17U;
  fake_tim1.CCR2 = 23U;
  fake_tim1.CCR3 = 29U;
  fake_tim1.CCR4 = 31U;
  WakeReady();
  AssertZeroCompares();
}

static void TestInvalidDutySleeps(void)
{
  const float invalid[] = {-0.1f, 1.1f, NAN, INFINITY};
  for (unsigned test = 0; test < sizeof(invalid) / sizeof(invalid[0]); ++test)
  {
    WakeReady();
    for (unsigned wheel = 0; wheel < 4U; ++wheel)
    {
      assert(MotorOutput_SetDuty(wheel, 0.3f));
    }
    assert(!MotorOutput_SetDuty(0U, invalid[test]));
    AssertSleeping();
  }
  assert(!MotorOutput_SetDuty(0U, 0.1f));
  AssertSleeping();
  WakeReady();
  assert(!MotorOutput_SetDuty(4U, 0.0f));
  AssertSleeping();
}

static void TestFullDutyBoundary(void)
{
  WakeReady();
  for (unsigned wheel = 0; wheel < 4U; ++wheel) {
    assert(MotorOutput_SetDuty(wheel, 1.0f));
  }
  assert(fake_tim1.CCR1 == 3200U && fake_tim1.CCR2 == 3200U);
  assert(fake_tim1.CCR3 == 3200U && fake_tim1.CCR4 == 3200U);
  assert(!MotorOutput_SetDuty(0, nextafterf(1.0f, INFINITY)));
  AssertSleeping();
}

int main(void)
{
  memset(&fake_gpio_e, 0xff, sizeof(fake_gpio_e));
  fake_gpio_d.input = UINT16_MAX;
  assert(MotorOutput_Init());
  AssertSleeping();
  assert(configured == 15U && started == 15U && preloaded == 15U);
  assert(fake_gpio_e.mode[0] == GPIO_MODE_OUTPUT_PP);
  const unsigned pwm_pins[] = {9U, 11U, 13U, 14U};
  for (unsigned wheel = 0; wheel < 4U; ++wheel)
  {
    assert(fake_gpio_e.mode[pwm_pins[wheel]] == GPIO_MODE_AF_PP);
  }
  assert(fake_gpio_d.mode[7] == GPIO_MODE_INPUT);
  assert(fake_gpio_d.mode[3] == GPIO_MODE_INPUT);
  assert(fake_gpio_e.mode[4] == GPIO_MODE_INPUT);
  assert(fake_gpio_e.mode[5] == GPIO_MODE_INPUT);
  TestFaultMappingAndWake();
  TestStartupFaultWindow();
  TestIndependentDutyAndDirection();
  TestInvalidDutySleeps();
  TestFullDutyBoundary();
  puts("Four-driver DRV8874 PCB output tests passed");
  return 0;
}
