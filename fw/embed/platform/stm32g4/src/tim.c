#include "tim.h"
#include "config.h"
#include <math.h>

TIM_HandleTypeDef htim1 = {0};
TIM_HandleTypeDef htim4 = {0};
static drv8313_en_pins pin_drv8313;
static const uint16_t tim_pin_define[] = {PWM_PHASE_U_ENABLE_PIN, PWM_PHASE_V_ENABLE_PIN, PWM_PHASE_W_ENABLE_PIN};
static GPIO_TypeDef *const tim_port_define[] = {PWM_PHASE_U_ENABLE_PORT, PWM_PHASE_V_ENABLE_PORT, PWM_PHASE_W_ENABLE_PORT};

static void write_driver_enables(GPIO_PinState state)
{
  for (int i = 0; i < 3; i++)
  {
    HAL_GPIO_WritePin(tim_port_define[i], tim_pin_define[i], state);
  }
}

uint8_t init_drv8313(void)
{
  BOARD_GPIO_CLOCKS_ENABLE();
  // Set the output latch before switching EN1/EN2/EN3 to output mode.
  write_driver_enables(DRIVER_ENABLE_INITIAL_LEVEL);
  GPIO_InitTypeDef enable_pins =
      {
          .Mode = GPIO_MODE_OUTPUT_PP,
          .Pull = GPIO_NOPULL,
          .Speed = GPIO_SPEED_FREQ_VERY_HIGH};

  for (int i = 0; i < 3; i++)
  {
    enable_pins.Pin = tim_pin_define[i];
    HAL_GPIO_Init(tim_port_define[i], &enable_pins);
  }

  RCC_ClkInitTypeDef clocks = {0};
  uint32_t flash_latency;
  HAL_RCC_GetClockConfig(&clocks, &flash_latency);
  uint32_t timer_hz = HAL_RCC_GetPCLK2Freq();
  // TIM1 uses PCLK2, doubled when the APB2 prescaler is not /1.
  if (clocks.APB2CLKDivider != RCC_HCLK_DIV1)
  {
    timer_hz *= 2U;
  }

  const uint32_t pwm_hz = PWM_FREQUENCY_HZ;
  // Center-aligned counting: 0 -> ARR -> 0 takes 2 * ARR timer ticks.
  uint32_t period = timer_hz / (2U * pwm_hz);
  if (period < 2U || period > 65535U || timer_hz % (2U * pwm_hz) != 0U)
  {
    return 0;
  }

  __HAL_RCC_TIM1_CLK_ENABLE();
  __HAL_RCC_TIM1_FORCE_RESET();
  __HAL_RCC_TIM1_RELEASE_RESET();
  __HAL_RCC_TIM4_CLK_ENABLE();
  __HAL_RCC_TIM4_FORCE_RESET();
  __HAL_RCC_TIM4_RELEASE_RESET();
  htim1 = (TIM_HandleTypeDef){0};
  htim1.Instance = PWM_INSTANCE;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = PWM_COUNTER_MODE;
  htim1.Init.Period = period;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    return 0;
  }
  // PCLK1 = 170MHz
  uint32_t deadtime = (uint32_t)(TIM_ADC_INT_DEADTIME / 6U); // cnt of ns to deadtime
  htim4 = (TIM_HandleTypeDef){0};
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = deadtime - 1;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.RepetitionCounter = 0;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    return 0;
  }

  TIM_ClockConfigTypeDef clock_source4 = {.ClockSource = TIM_CLOCKSOURCE_INTERNAL};
  if (HAL_TIM_ConfigClockSource(&htim4, &clock_source4) != HAL_OK)
  {
    return 0;
  }
  TIM_ClockConfigTypeDef clock_source = {.ClockSource = TIM_CLOCKSOURCE_INTERNAL};
  if (HAL_TIM_ConfigClockSource(&htim1, &clock_source) != HAL_OK)
  {
    return 0;
  }

  TIM_SlaveConfigTypeDef tim4 = {0};
  TIM_MasterConfigTypeDef tim1 = {0};
  TIM_MasterConfigTypeDef adc = {0};

  TIM4->CR1 |= TIM_CR1_OPM;
  // Trigger TIM4 once near the top of the PWM cycle, while the low-side shunts conduct.
  TIM_OC_InitTypeDef sample = {.OCMode = TIM_OCMODE_PWM2, .Pulse = period - 1U};
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sample, TIM_CHANNEL_4) != HAL_OK)
    return 0;
  tim1.MasterOutputTrigger = TIM_TRGO_OC4REF;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &tim1) != HAL_OK)
  {
    return 0;
  }
  TIM1->RCR = 0;
  TIM1->EGR = TIM_EGR_UG;
  TIM1->RCR = 1;

  tim4.SlaveMode = TIM_SLAVEMODE_TRIGGER;
  tim4.InputTrigger = TIM_TS_ITR0;
  tim4.TriggerPolarity = TIM_TRIGGERPOLARITY_RISING;
  if (HAL_TIM_SlaveConfigSynchro(&htim4, &tim4) != HAL_OK)
  {
    return 0;
  }

  adc.MasterOutputTrigger = TIM_TRGO_UPDATE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &adc) != HAL_OK)
  {
    return 0;
  }

  TIM_OC_InitTypeDef channel = {
      .OCMode = TIM_OCMODE_PWM1,
      .Pulse = period / 2U,
      .OCPolarity = TIM_OCPOLARITY_HIGH,
      .OCNPolarity = TIM_OCNPOLARITY_HIGH,
      .OCFastMode = TIM_OCFAST_DISABLE,
      .OCIdleState = TIM_OCIDLESTATE_RESET,
      .OCNIdleState = TIM_OCNIDLESTATE_RESET};
  const uint32_t channels[] = {PWM_PHASE_U_CHANNEL, PWM_PHASE_V_CHANNEL, PWM_PHASE_W_CHANNEL};
  for (uint32_t i = 0; i < 3U; ++i)
  {
    // HAL_TIM_PWM_ConfigChannel also enables each channel's CCR preload.
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &channel, channels[i]) != HAL_OK)
    {
      return 0;
    }
  }

  BOARD_GPIO_CLOCKS_ENABLE();
  GPIO_InitTypeDef pwm_pins = {
      .Pin = PWM_PHASE_U_PIN | PWM_PHASE_V_PIN | PWM_PHASE_W_PIN,
      .Mode = GPIO_MODE_AF_PP,
      .Pull = GPIO_NOPULL,
      .Speed = GPIO_SPEED_FREQ_VERY_HIGH,
      .Alternate = PWM_PHASE_U_AF};

  GPIO_InitTypeDef feedback_pins = {
      .Pin = DRIVER_CONTROL_1_PIN,
      .Mode = GPIO_MODE_OUTPUT_PP,
      .Pull = GPIO_NOPULL,
      .Speed = GPIO_SPEED_FREQ_VERY_HIGH};
  pin_drv8313.tim = &htim1;
  HAL_GPIO_Init(PWM_PHASE_U_PORT, &pwm_pins);
  BOARD_GPIO_CLOCKS_ENABLE();
  HAL_GPIO_WritePin(DRIVER_CONTROL_1_PORT, feedback_pins.Pin, DRIVER_CONTROL_1_INITIAL_LEVEL);
  HAL_GPIO_Init(DRIVER_CONTROL_1_PORT, &feedback_pins);
  feedback_pins.Pin = DRIVER_CONTROL_2_PIN;
  HAL_GPIO_WritePin(DRIVER_CONTROL_2_PORT, feedback_pins.Pin, DRIVER_CONTROL_2_INITIAL_LEVEL);
  HAL_GPIO_Init(DRIVER_CONTROL_2_PORT, &feedback_pins);
  return 1;
}

uint8_t start_drv8313(void)
{
  if (pin_drv8313.tim == NULL)
  {
    return 0;
  }
  write_driver_enables(DRIVER_ENABLE_INITIAL_LEVEL);
  // Keep all phases disabled while the DRV8313 wakes up (nSLEEP, PC15).
  HAL_GPIO_WritePin(DRIVER_CONTROL_2_PORT, DRIVER_CONTROL_2_PIN, GPIO_PIN_SET);
  HAL_Delay(DRIVER_STARTUP_DELAY_MS);
  const uint32_t channels[] = {PWM_PHASE_U_CHANNEL, PWM_PHASE_V_CHANNEL, PWM_PHASE_W_CHANNEL};
  for (uint32_t i = 0; i < 3U; ++i)
  {
    if (HAL_TIM_PWM_Start(pin_drv8313.tim, channels[i]) != HAL_OK)
    {
      stop_drv8313();
      return 0;
    }
  }
  write_driver_enables(DRIVER_ENABLE_ACTIVE_LEVEL);
  return 1;
}

uint8_t write_drv8313(phase_duty_t duty, channels_name chnl)
{
  if (pin_drv8313.tim == NULL || pin_drv8313.tim->Instance == NULL ||
      (unsigned)chnl > ALL_CHNL)
    return 0;

  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(pin_drv8313.tim);
  const uint32_t channels[] = {PWM_PHASE_U_CHANNEL, PWM_PHASE_V_CHANNEL, PWM_PHASE_W_CHANNEL};
  const float dutys[] = {duty.a, duty.b, duty.c};
  uint32_t first = chnl == ALL_CHNL ? 0U : (uint32_t)chnl;
  uint32_t end = chnl == ALL_CHNL ? 3U : first + 1U;
  if (arr == 0)
    return 0;
  for (uint32_t i = first; i < end; ++i)
  {
    if (!isfinite(dutys[i]) || dutys[i] < 0.0f || dutys[i] > 1.0f)
      return 0;
  }
  for (uint32_t i = first; i < end; ++i)
  {
    uint32_t compare = (uint32_t)(dutys[i] * arr + 0.5f);
    __HAL_TIM_SET_COMPARE(pin_drv8313.tim, channels[i], compare);
  }
  return 1;
}

uint8_t stop_drv8313(void)
{
  if (pin_drv8313.tim == NULL)
  {
    return 0;
  }
  write_driver_enables(DRIVER_ENABLE_INITIAL_LEVEL);
  HAL_GPIO_WritePin(DRIVER_CONTROL_2_PORT, DRIVER_CONTROL_2_PIN, GPIO_PIN_RESET);
  HAL_TIM_PWM_Stop(pin_drv8313.tim, PWM_PHASE_U_CHANNEL);
  HAL_TIM_PWM_Stop(pin_drv8313.tim, PWM_PHASE_V_CHANNEL);
  HAL_TIM_PWM_Stop(pin_drv8313.tim, PWM_PHASE_W_CHANNEL);
  return 1;
}
