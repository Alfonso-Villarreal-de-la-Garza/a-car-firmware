#ifndef DRV8871_TEST_HAL_H
#define DRV8871_TEST_HAL_H

#include <stdint.h>

typedef struct
{
  uint16_t output;
  uint16_t input;
  uint32_t mode[16];
} GPIO_TypeDef;

typedef struct
{
  uint32_t CCR1, CCR2, CCR3, CCR4, EGR;
} TIM_TypeDef;

typedef struct
{
  uint32_t Prescaler, CounterMode, Period, ClockDivision;
  uint32_t RepetitionCounter, AutoReloadPreload;
} TIM_Base_InitTypeDef;

typedef struct
{
  TIM_TypeDef *Instance;
  TIM_Base_InitTypeDef Init;
} TIM_HandleTypeDef;

typedef struct
{
  uint32_t Pin, Mode, Pull, Speed, Alternate;
} GPIO_InitTypeDef;

typedef struct
{
  uint32_t OCMode, Pulse, OCPolarity, OCNPolarity, OCFastMode;
  uint32_t OCIdleState, OCNIdleState;
} TIM_OC_InitTypeDef;

extern GPIO_TypeDef fake_gpio_d, fake_gpio_e, fake_gpio_f, fake_gpio_g;
extern TIM_TypeDef fake_tim1;

#define GPIOD (&fake_gpio_d)
#define GPIOE (&fake_gpio_e)
#define GPIOF (&fake_gpio_f)
#define GPIOG (&fake_gpio_g)
#define TIM1 (&fake_tim1)

#define GPIO_PIN_0 (1U << 0)
#define GPIO_PIN_3 (1U << 3)
#define GPIO_PIN_4 (1U << 4)
#define GPIO_PIN_5 (1U << 5)
#define GPIO_PIN_7 (1U << 7)
#define GPIO_PIN_9 (1U << 9)
#define GPIO_PIN_11 (1U << 11)
#define GPIO_PIN_12 (1U << 12)
#define GPIO_PIN_13 (1U << 13)
#define GPIO_PIN_14 (1U << 14)
#define GPIO_PIN_RESET 0U
#define GPIO_PIN_SET 1U
#define GPIO_MODE_INPUT 0U
#define GPIO_MODE_OUTPUT_PP 1U
#define GPIO_MODE_AF_PP 2U
#define GPIO_NOPULL 0U
#define GPIO_SPEED_FREQ_LOW 0U
#define GPIO_AF1_TIM1 1U

#define TIM_CHANNEL_1 0U
#define TIM_CHANNEL_2 4U
#define TIM_CHANNEL_3 8U
#define TIM_CHANNEL_4 12U
#define TIM_COUNTERMODE_UP 0U
#define TIM_CLOCKDIVISION_DIV1 0U
#define TIM_AUTORELOAD_PRELOAD_ENABLE 1U
#define TIM_OCMODE_PWM1 6U
#define TIM_OCPOLARITY_HIGH 0U
#define TIM_OCNPOLARITY_HIGH 0U
#define TIM_OCFAST_DISABLE 0U
#define TIM_OCIDLESTATE_RESET 0U
#define TIM_OCNIDLESTATE_RESET 0U
#define TIM_EGR_UG 1U
#define HAL_OK 0U
#define HAL_ERROR 1U
uint32_t HAL_GetTick(void);

#define __HAL_RCC_GPIOE_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOF_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOG_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOD_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM1_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM1_FORCE_RESET() ((void)0)
#define __HAL_RCC_TIM1_RELEASE_RESET() ((void)0)

void HAL_GPIO_Init(GPIO_TypeDef *port, const GPIO_InitTypeDef *config);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, uint32_t level);
uint32_t HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pins);
uint32_t HAL_RCC_GetHCLKFreq(void);
uint32_t HAL_RCC_GetPCLK2Freq(void);
uint32_t HAL_TIM_PWM_Init(TIM_HandleTypeDef *handle);
uint32_t HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *handle,
                                  const TIM_OC_InitTypeDef *config,
                                  uint32_t channel);
uint32_t HAL_TIM_PWM_Start(TIM_HandleTypeDef *handle, uint32_t channel);
void FakeTimPreload(TIM_HandleTypeDef *handle, uint32_t channel);
uint32_t FakeTimGetCompare(const TIM_HandleTypeDef *handle, uint32_t channel);
void FakeTimSetCompare(TIM_HandleTypeDef *handle, uint32_t channel, uint32_t value);

#define __HAL_TIM_ENABLE_OCxPRELOAD(handle, channel) FakeTimPreload(handle, channel)
#define __HAL_TIM_GET_COMPARE(handle, channel) FakeTimGetCompare(handle, channel)
#define __HAL_TIM_SET_COMPARE(handle, channel, value) FakeTimSetCompare(handle, channel, value)

#endif
