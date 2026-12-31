// Run with: sh fw/test/test_drv8313_gpio.sh
#include <assert.h>
#include <stdio.h>
#include "tim.h"
#include "config.h"

// Exercise separate ports, including equal pin numbers on different ports.
#undef PWM_PHASE_V_ENABLE_PORT
#undef PWM_PHASE_V_ENABLE_PIN
#define PWM_PHASE_V_ENABLE_PORT GPIOA
#define PWM_PHASE_V_ENABLE_PIN GPIO_PIN_0
#undef PWM_PHASE_W_ENABLE_PORT
#undef PWM_PHASE_W_ENABLE_PIN
#define PWM_PHASE_W_ENABLE_PORT GPIOF
#define PWM_PHASE_W_ENABLE_PIN GPIO_PIN_0
#undef DRIVER_CONTROL_2_PORT
#undef DRIVER_CONTROL_2_PIN
#define DRIVER_CONTROL_2_PORT GPIOF
#define DRIVER_CONTROL_2_PIN GPIO_PIN_1

// Host tests must not access the MCU clock registers.
#undef BOARD_GPIO_CLOCKS_ENABLE
#define BOARD_GPIO_CLOCKS_ENABLE() ((void)0)
#undef __HAL_RCC_TIM1_CLK_ENABLE
#define __HAL_RCC_TIM1_CLK_ENABLE() ((void)0)
#undef __HAL_RCC_TIM1_FORCE_RESET
#define __HAL_RCC_TIM1_FORCE_RESET() ((void)0)
#undef __HAL_RCC_TIM1_RELEASE_RESET
#define __HAL_RCC_TIM1_RELEASE_RESET() ((void)0)

#undef __HAL_RCC_TIM4_CLK_ENABLE
#undef __HAL_RCC_TIM4_FORCE_RESET
#undef __HAL_RCC_TIM4_RELEASE_RESET
#define __HAL_RCC_TIM4_CLK_ENABLE() ((void)0)
#define __HAL_RCC_TIM4_FORCE_RESET() ((void)0)
#define __HAL_RCC_TIM4_RELEASE_RESET() ((void)0)

static TIM_TypeDef mock_tim1, mock_tim4;
#undef TIM1
#undef TIM4
#define TIM1 (&mock_tim1)
#define TIM4 (&mock_tim4)

#include "../embed/platform/stm32g4/src/tim.c"

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t pin;
  GPIO_PinState initial;
  GPIO_PinState state;
  int written;
  int initialized;
} output_t;

static output_t outputs[] = {
    {PWM_PHASE_U_ENABLE_PORT, PWM_PHASE_U_ENABLE_PIN, DRIVER_ENABLE_INITIAL_LEVEL},
    {PWM_PHASE_V_ENABLE_PORT, PWM_PHASE_V_ENABLE_PIN, DRIVER_ENABLE_INITIAL_LEVEL},
    {PWM_PHASE_W_ENABLE_PORT, PWM_PHASE_W_ENABLE_PIN, DRIVER_ENABLE_INITIAL_LEVEL},
    {DRIVER_CONTROL_1_PORT, DRIVER_CONTROL_1_PIN, DRIVER_CONTROL_1_INITIAL_LEVEL},
    {DRIVER_CONTROL_2_PORT, DRIVER_CONTROL_2_PIN, DRIVER_CONTROL_2_INITIAL_LEVEL},
};
static int fail_start;
static int stop_count;
static int wake_delay;

static output_t *find_output(GPIO_TypeDef *port, uint16_t pin)
{
  for (unsigned i = 0; i < sizeof(outputs) / sizeof(outputs[0]); i++)
    if (outputs[i].port == port && outputs[i].pin == pin)
      return &outputs[i];
  assert(0 && "write/init used the wrong GPIO port or a combined pin mask");
  return NULL;
}

static void check_enables(GPIO_PinState state)
{
  for (unsigned i = 0; i < 3; i++)
    assert(outputs[i].written && outputs[i].state == state);
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
  output_t *output = find_output(port, pin);
  output->state = state;
  output->written = 1;
}

void HAL_GPIO_Init(GPIO_TypeDef *port, const GPIO_InitTypeDef *cfg)
{
  if (cfg->Mode != GPIO_MODE_OUTPUT_PP)
    return;
  output_t *output = find_output(port, cfg->Pin);
  assert(output->written && output->state == output->initial);
  output->initialized++;
}

void HAL_RCC_GetClockConfig(RCC_ClkInitTypeDef *cfg, uint32_t *latency)
{
  cfg->APB2CLKDivider = RCC_HCLK_DIV1;
  *latency = 0;
}
uint32_t HAL_RCC_GetPCLK2Freq(void) { return 170000000U; }
void HAL_Delay(uint32_t delay)
{
  assert(outputs[4].state == GPIO_PIN_SET && delay >= 1U);
  check_enables(DRIVER_ENABLE_INITIAL_LEVEL);
  wake_delay = 1;
}
HAL_StatusTypeDef HAL_TIM_Base_Init(TIM_HandleTypeDef *timer)
{
  assert(timer->Instance == TIM4);
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIMEx_MasterConfigSynchronization(TIM_HandleTypeDef *timer,
                                                        const TIM_MasterConfigTypeDef *cfg)
{
  assert(timer->Instance == TIM1 || timer->Instance == TIM4);
  assert(cfg->MasterOutputTrigger == (timer->Instance == TIM1 ? TIM_TRGO_OC4REF : TIM_TRGO_UPDATE));
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_SlaveConfigSynchro(TIM_HandleTypeDef *timer,
                                            const TIM_SlaveConfigTypeDef *cfg)
{
  assert(timer->Instance == TIM4 && cfg->SlaveMode == TIM_SLAVEMODE_TRIGGER);
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Init(TIM_HandleTypeDef *timer)
{
  (void)timer;
  check_enables(DRIVER_ENABLE_INITIAL_LEVEL);
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_ConfigClockSource(TIM_HandleTypeDef *timer,
                                            const TIM_ClockConfigTypeDef *cfg)
{
  (void)timer; (void)cfg;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *timer,
                                            const TIM_OC_InitTypeDef *cfg, uint32_t channel)
{
  assert(timer->Instance == TIM1);
  if (channel == TIM_CHANNEL_4)
  {
    assert(cfg->OCMode == TIM_OCMODE_PWM2);
    timer->Instance->CCR4 = cfg->Pulse;
  }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *timer, uint32_t channel)
{
  (void)timer;
  assert(channel != TIM_CHANNEL_4);
  assert(outputs[4].state == GPIO_PIN_SET && wake_delay);
  check_enables(DRIVER_ENABLE_INITIAL_LEVEL);
  return fail_start && channel == PWM_PHASE_V_CHANNEL ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *timer, uint32_t channel)
{
  (void)timer; (void)channel;
  check_enables(DRIVER_ENABLE_INITIAL_LEVEL);
  stop_count++;
  return HAL_OK;
}

int main(void)
{
  assert(!start_drv8313());
  assert(!stop_drv8313());
  assert(init_drv8313());
  assert(outputs[4].state == GPIO_PIN_RESET);
  assert(TIM1->CCR4 == htim1.Init.Period - 1U);
  for (unsigned i = 0; i < sizeof(outputs) / sizeof(outputs[0]); i++)
    assert(outputs[i].initialized == 1 && outputs[i].state == outputs[i].initial);
  assert(start_drv8313());
  check_enables(DRIVER_ENABLE_ACTIVE_LEVEL);
  assert(stop_drv8313());
  check_enables(DRIVER_ENABLE_INITIAL_LEVEL);
  assert(stop_count == 3 && outputs[4].state == GPIO_PIN_RESET);

  wake_delay = 0;
  fail_start = 1;
  stop_count = 0;
  assert(!start_drv8313());
  check_enables(DRIVER_ENABLE_INITIAL_LEVEL);
  assert(stop_count == 3 && outputs[4].state == GPIO_PIN_RESET);
  puts("DRV8313 GPIO: init order, separate ports/levels, start, stop and failed start passed");
}
