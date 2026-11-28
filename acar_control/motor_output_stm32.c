#include "motor_output_stm32.h"
#include "driver_startup_guard.h"

#include "stm32h7xx_hal.h"
#include <math.h>

#define MOTOR_COUNT 4U
#define PWM_PERIOD_TICKS 3200U

typedef struct
{
  GPIO_TypeDef *direction_port;
  uint16_t direction_pin;
  GPIO_TypeDef *fault_port;
  uint16_t fault_pin;
  uint32_t channel;
} MotorPins;

static const MotorPins pins[MOTOR_COUNT] = {
  {GPIOG, GPIO_PIN_14, GPIOD, GPIO_PIN_7, TIM_CHANNEL_1},
  {GPIOG, GPIO_PIN_12, GPIOD, GPIO_PIN_3, TIM_CHANNEL_2},
  {GPIOF, GPIO_PIN_3, GPIOE, GPIO_PIN_4, TIM_CHANNEL_3},
  {GPIOD, GPIO_PIN_14, GPIOE, GPIO_PIN_5, TIM_CHANNEL_4}
};

static TIM_HandleTypeDef pwm;
static bool initialized;
static bool awake;
static DriverStartupGuard startup;
static uint32_t commanded_compare[MOTOR_COUNT];

static void ConfigurePins(GPIO_TypeDef *port, uint16_t mask, uint32_t mode)
{
  GPIO_InitTypeDef config = {
    .Pin = mask,
    .Mode = mode,
    .Pull = GPIO_NOPULL,
    .Speed = GPIO_SPEED_FREQ_LOW,
    .Alternate = GPIO_AF1_TIM1
  };
  HAL_GPIO_Init(port, &config);
}

void MotorOutput_Sleep(void)
{
  /* Drop the common bridge enable before touching timer registers. */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, GPIO_PIN_RESET);
  awake = false;
  if (pwm.Instance == TIM1)
  {
    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
    TIM1->CCR3 = 0;
    TIM1->CCR4 = 0;
    /* Transfer the zero compares immediately, including their preload. */
    TIM1->EGR = TIM_EGR_UG;
  }
  for (unsigned index = 0; index < MOTOR_COUNT; ++index)
  {
    commanded_compare[index] = 0;
  }
  DriverStartupGuard_Init(&startup);
}

bool MotorOutput_Init(void)
{
  initialized = false;
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  uint16_t pwm_pins = GPIO_PIN_9 | GPIO_PIN_11 | GPIO_PIN_13 | GPIO_PIN_14;
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0 | pwm_pins, GPIO_PIN_RESET);
  ConfigurePins(GPIOE, GPIO_PIN_0 | pwm_pins, GPIO_MODE_OUTPUT_PP);
  MotorOutput_Sleep();
  for (unsigned index = 0; index < MOTOR_COUNT; ++index)
  {
    HAL_GPIO_WritePin(pins[index].direction_port, pins[index].direction_pin,
                     GPIO_PIN_RESET);
    ConfigurePins(pins[index].direction_port, pins[index].direction_pin,
                  GPIO_MODE_OUTPUT_PP);
    ConfigurePins(pins[index].fault_port, pins[index].fault_pin, GPIO_MODE_INPUT);
  }

  /* With APB2 divided by one, both TIMPRE settings select the same 64 MHz
   * timer clock. Reject clock-tree changes until this driver is adapted. */
  if (HAL_RCC_GetHCLKFreq() != 64000000U ||
      HAL_RCC_GetPCLK2Freq() != 64000000U)
  {
    return false;
  }
  __HAL_RCC_TIM1_CLK_ENABLE();
  __HAL_RCC_TIM1_FORCE_RESET();
  __HAL_RCC_TIM1_RELEASE_RESET();
  pwm = (TIM_HandleTypeDef){
    .Instance = TIM1,
    .Init = {
      .Prescaler = 0,
      .CounterMode = TIM_COUNTERMODE_UP,
      .Period = PWM_PERIOD_TICKS - 1U,
      .ClockDivision = TIM_CLOCKDIVISION_DIV1,
      .RepetitionCounter = 0,
      .AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE
    }
  };
  if (HAL_TIM_PWM_Init(&pwm) != HAL_OK)
  {
    return false;
  }
  TIM_OC_InitTypeDef config = {
    .OCMode = TIM_OCMODE_PWM1,
    .Pulse = 0,
    .OCPolarity = TIM_OCPOLARITY_HIGH,
    .OCNPolarity = TIM_OCNPOLARITY_HIGH,
    .OCFastMode = TIM_OCFAST_DISABLE,
    .OCIdleState = TIM_OCIDLESTATE_RESET,
    .OCNIdleState = TIM_OCNIDLESTATE_RESET
  };
  for (unsigned index = 0; index < MOTOR_COUNT; ++index)
  {
    if (HAL_TIM_PWM_ConfigChannel(&pwm, &config, pins[index].channel) != HAL_OK)
    {
      MotorOutput_Sleep();
      return false;
    }
    __HAL_TIM_ENABLE_OCxPRELOAD(&pwm, pins[index].channel);
  }
  MotorOutput_Sleep();
  ConfigurePins(GPIOE, pwm_pins, GPIO_MODE_AF_PP);
  for (unsigned index = 0; index < MOTOR_COUNT; ++index)
  {
    if (HAL_TIM_PWM_Start(&pwm, pins[index].channel) != HAL_OK)
    {
      MotorOutput_Sleep();
      return false;
    }
  }
  initialized = true;
  return true;
}

uint8_t MotorOutput_RawFaultMask(void)
{
  uint8_t faults = 0;
  for (unsigned index = 0; index < MOTOR_COUNT; ++index)
  {
    if (HAL_GPIO_ReadPin(pins[index].fault_port, pins[index].fault_pin) ==
        GPIO_PIN_RESET)
    {
      faults |= (uint8_t)(1U << index);
    }
  }
  return faults;
}

uint8_t MotorOutput_FaultMask(void)
{
  uint8_t raw = MotorOutput_RawFaultMask();
  if (!awake) { return raw; }
  /* Figure 28 of the DRV8874 data sheet shows a wake-up nFAULT pulse.
   * The only masked interval is bounded and all PWM compares stay zero.
   * Once ready, even a single sampled active fault remains immediate. */
  (void)DriverStartupGuard_Sample(&startup, HAL_GetTick(), raw);
  return DriverStartupGuard_Faults(&startup);
}

bool MotorOutput_Wake(void)
{
  MotorOutput_Sleep();
  if (!initialized || MotorOutput_RawFaultMask() != 0U)
  {
    return false;
  }
  awake = true;
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, GPIO_PIN_SET);
  if (!DriverStartupGuard_OnWake(&startup, HAL_GetTick()))
  {
    MotorOutput_Sleep();
    return false;
  }
  return true;
}

bool MotorOutput_SetDirection(unsigned index, bool phase_high)
{
  if (!initialized || index >= MOTOR_COUNT || commanded_compare[index] != 0U ||
      __HAL_TIM_GET_COMPARE(&pwm, pins[index].channel) != 0U)
  {
    return false;
  }
  HAL_GPIO_WritePin(pins[index].direction_port, pins[index].direction_pin,
                   phase_high ? GPIO_PIN_SET : GPIO_PIN_RESET);
  return true;
}

bool MotorOutput_SetDuty(unsigned index, float duty)
{
  if (!initialized || index >= MOTOR_COUNT || !isfinite(duty) ||
      duty < 0.0f || duty > 1.0f || (!awake && duty != 0.0f))
  {
    MotorOutput_Sleep();
    return false;
  }
  if (awake && !DriverStartupGuard_CanDrive(&startup))
  {
    if (startup.phase != DRIVER_STARTUP_SETTLING)
    {
      MotorOutput_Sleep();
      return false;
    }
    /* A command cannot complete startup: only a fault sample at/after the
     * deadline can grant READY. Defer requested duty until that check. */
    duty = 0.0f;
  }
  uint32_t compare = (uint32_t)(duty * PWM_PERIOD_TICKS + 0.5f);
  commanded_compare[index] = compare;
  __HAL_TIM_SET_COMPARE(&pwm, pins[index].channel, compare);
  return true;
}
