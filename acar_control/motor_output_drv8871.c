#include "motor_output_stm32.h"

#include "stm32h7xx_hal.h"
#include <math.h>

#define PWM_PERIOD_TICKS 3200U
#define MOTOR_COUNT 4U

static TIM_HandleTypeDef pwm;
static bool initialized;
static bool awake;
static uint32_t commanded_compare;

static void ConfigurePins(GPIO_TypeDef *port, uint16_t pins, uint32_t mode)
{
  GPIO_InitTypeDef config = {
    .Pin = pins,
    .Mode = mode,
    .Pull = GPIO_NOPULL,
    .Speed = GPIO_SPEED_FREQ_LOW,
    .Alternate = GPIO_AF1_TIM1
  };
  HAL_GPIO_Init(port, &config);
}

void MotorOutput_Sleep(void)
{
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  uint16_t disabled_pins = GPIO_PIN_0 | GPIO_PIN_9 | GPIO_PIN_11 |
                           GPIO_PIN_13 | GPIO_PIN_14;
  HAL_GPIO_WritePin(GPIOE, disabled_pins, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOG, GPIO_PIN_12 | GPIO_PIN_14, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOF, GPIO_PIN_3, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOD, GPIO_PIN_14, GPIO_PIN_RESET);
  /* IN1 and IN2 both low select coast, then hardware sleep. The GPIO mode
   * forces the stop immediately, independently of timer preload state. */
  ConfigurePins(GPIOE, disabled_pins, GPIO_MODE_OUTPUT_PP);
  ConfigurePins(GPIOG, GPIO_PIN_12 | GPIO_PIN_14, GPIO_MODE_OUTPUT_PP);
  ConfigurePins(GPIOF, GPIO_PIN_3, GPIO_MODE_OUTPUT_PP);
  ConfigurePins(GPIOD, GPIO_PIN_14, GPIO_MODE_OUTPUT_PP);
  if (pwm.Instance == TIM1)
  {
    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
    TIM1->CCR3 = 0;
    TIM1->CCR4 = 0;
    TIM1->EGR = TIM_EGR_UG;
  }
  commanded_compare = 0;
  awake = false;
}

bool MotorOutput_Init(void)
{
  initialized = false;
  MotorOutput_Sleep();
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
  TIM_OC_InitTypeDef channel = {
    .OCMode = TIM_OCMODE_PWM1,
    .Pulse = 0,
    .OCPolarity = TIM_OCPOLARITY_HIGH,
    .OCNPolarity = TIM_OCNPOLARITY_HIGH,
    .OCFastMode = TIM_OCFAST_DISABLE,
    .OCIdleState = TIM_OCIDLESTATE_RESET,
    .OCNIdleState = TIM_OCNIDLESTATE_RESET
  };
  if (HAL_TIM_PWM_ConfigChannel(&pwm, &channel, TIM_CHANNEL_1) != HAL_OK)
  {
    return false;
  }
  __HAL_TIM_ENABLE_OCxPRELOAD(&pwm, TIM_CHANNEL_1);
  if (HAL_TIM_PWM_Start(&pwm, TIM_CHANNEL_1) != HAL_OK)
  {
    MotorOutput_Sleep();
    return false;
  }
  initialized = true;
  MotorOutput_Sleep();
  return true;
}

bool MotorOutput_Wake(void)
{
  MotorOutput_Sleep();
  if (!initialized)
  {
    return false;
  }
  ConfigurePins(GPIOE, GPIO_PIN_9, GPIO_MODE_AF_PP);
  awake = true;
  return true;
}

bool MotorOutput_SetDirection(unsigned index, bool phase_high)
{
  if (!initialized || index >= MOTOR_COUNT || phase_high)
  {
    return false;
  }
  /* The single-motor bench holds IN2 low. Reversing requires a separate
   * input strategy and is excluded by this profile. */
  return index != 0U ||
         (commanded_compare == 0U &&
          __HAL_TIM_GET_COMPARE(&pwm, TIM_CHANNEL_1) == 0U);
}

bool MotorOutput_SetDuty(unsigned index, float duty)
{
  if (!initialized || index >= MOTOR_COUNT || !isfinite(duty) ||
      duty < 0.0f || duty > 1.0f || (index != 0U && duty != 0.0f) ||
      (!awake && duty != 0.0f))
  {
    MotorOutput_Sleep();
    return false;
  }
  if (index == 0U)
  {
    commanded_compare = (uint32_t)(duty * PWM_PERIOD_TICKS + 0.5f);
    __HAL_TIM_SET_COMPARE(&pwm, TIM_CHANNEL_1, commanded_compare);
  }
  return true;
}

uint8_t MotorOutput_FaultMask(void)
{
  /* DRV8871 exposes no nFAULT signal. Protection remains internal. */
  return 0;
}
