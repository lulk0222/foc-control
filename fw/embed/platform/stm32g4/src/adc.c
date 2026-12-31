#include "adc.h"
#include "platform.h"
#include "stm32g4xx.h"
#include "stm32g4xx_hal.h"
#include "stm32g4xx_hal_adc.h"
#include "stm32g4xx_hal_adc_ex.h"
#include <math.h>
#include <stdint.h>

static ADC_HandleTypeDef hadc1 = {0};
static volatile uint8_t conv_cplt = 0U;
static volatile uint16_t current_raw[CURRENT_CHANNELS];
static void (*on_currents)(void);

void platform_on_currents(void (*callback)(void))
{
  on_currents = callback;
}

// CURRENT1 - PA2
// CURRENT2 - PA3
// CURRENT3 - PB1
int16_t adc_init_ina240a2(current_sample_t *adc, current_channel_cfg_t *channel)
{
  if (adc == NULL || channel == NULL)
  {
    return HAL_ERROR;
  }

  // VREF+ and the INA240 REF2 inputs share the board's 2.9 V reference.
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  HAL_SYSCFG_VREFBUF_VoltageScalingConfig(SYSCFG_VREFBUF_VOLTAGE_SCALE2);
  HAL_SYSCFG_VREFBUF_HighImpedanceConfig(SYSCFG_VREFBUF_HIGH_IMPEDANCE_DISABLE);
  HAL_StatusTypeDef status = HAL_SYSCFG_EnableVREFBUF();
  if (status != HAL_OK)
  {
    return status;
  }

  __HAL_RCC_ADC12_CLK_ENABLE();
  BOARD_GPIO_CLOCKS_ENABLE();

  ADC_InitTypeDef adc_cfg = {0};
  ADC_InjectionConfTypeDef inj_ch_cfg = {0};
  GPIO_InitTypeDef adc_gpio = (GPIO_InitTypeDef){
      .Pin = ADC_CURRENT_A_PIN,
      .Mode = GPIO_MODE_ANALOG,
      .Pull = GPIO_NOPULL};
  HAL_GPIO_Init(ADC_CURRENT_A_PORT, &adc_gpio);
  adc_gpio.Pin = ADC_CURRENT_B_PIN;
  HAL_GPIO_Init(ADC_CURRENT_B_PORT, &adc_gpio);
  adc_gpio.Pin = ADC_CURRENT_C_PIN;
  HAL_GPIO_Init(ADC_CURRENT_C_PORT, &adc_gpio);

  adc_cfg.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1; // PLLP / 1 = 56.67 MHz
  adc_cfg.Resolution = ADC_RESOLUTION;
  adc_cfg.DataAlign = ADC_DATAALIGN_RIGHT;
  adc_cfg.ScanConvMode = ADC_SCAN_ENABLE;
  adc_cfg.NbrOfConversion = CURRENT_CHANNELS;
  adc_cfg.ContinuousConvMode = DISABLE;
  adc_cfg.DiscontinuousConvMode = DISABLE;
  adc_cfg.EOCSelection = ADC_EOC_SEQ_CONV;
  adc_cfg.LowPowerAutoWait = DISABLE;
  adc_cfg.ExternalTrigConv = ADC_EXTERNALTRIG_T4_TRGO;
  adc_cfg.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;

  hadc1.Instance = ADC_INSTANCE;
  hadc1.Init = adc_cfg;
  status = HAL_ADC_Init(&hadc1);
  if (status != HAL_OK)
  {
    return status;
  }

  inj_ch_cfg.InjectedChannel = ADC_CURRENT_A_CHANNEL;
  inj_ch_cfg.InjectedRank = ADC_CURRENT_A_RANK;
  inj_ch_cfg.InjectedNbrOfConversion = CURRENT_CHANNELS;
  // Four conversions per shunt, retaining the 12-bit scale used for zero calibration.
  inj_ch_cfg.InjecOversamplingMode = ENABLE;
  inj_ch_cfg.InjecOversampling.Ratio = ADC_OVERSAMPLING_RATIO_4;
  inj_ch_cfg.InjecOversampling.RightBitShift = ADC_RIGHTBITSHIFT_2;
  inj_ch_cfg.InjectedSamplingTime = ADC_SAMPLING_TIME;
  inj_ch_cfg.InjectedSingleDiff = ADC_SINGLE_ENDED;
  inj_ch_cfg.InjectedOffsetNumber = ADC_OFFSET_NONE;
  inj_ch_cfg.InjectedOffset = 0;
  inj_ch_cfg.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T4_TRGO;
  inj_ch_cfg.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  inj_ch_cfg.InjectedDiscontinuousConvMode = DISABLE;
  inj_ch_cfg.AutoInjectedConv = DISABLE;
  status = HAL_ADCEx_InjectedConfigChannel(&hadc1, &inj_ch_cfg);
  if (status != HAL_OK)
  {
    return status;
  }

  inj_ch_cfg.InjectedChannel = ADC_CURRENT_B_CHANNEL;
  inj_ch_cfg.InjectedRank = ADC_CURRENT_B_RANK;
  inj_ch_cfg.InjectedSamplingTime = ADC_SAMPLING_TIME;
  inj_ch_cfg.InjectedSingleDiff = ADC_SINGLE_ENDED;
  inj_ch_cfg.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T4_TRGO;
  inj_ch_cfg.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  inj_ch_cfg.InjectedDiscontinuousConvMode = DISABLE;
  inj_ch_cfg.AutoInjectedConv = DISABLE;
  status = HAL_ADCEx_InjectedConfigChannel(&hadc1, &inj_ch_cfg);
  if (status != HAL_OK)
  {
    return status;
  }

  inj_ch_cfg.InjectedChannel = ADC_CURRENT_C_CHANNEL;
  inj_ch_cfg.InjectedRank = ADC_CURRENT_C_RANK;
  inj_ch_cfg.InjectedSamplingTime = ADC_SAMPLING_TIME;
  inj_ch_cfg.InjectedSingleDiff = ADC_SINGLE_ENDED;
  inj_ch_cfg.ExternalTrigInjecConv = ADC_EXTERNALTRIGINJEC_T4_TRGO;
  inj_ch_cfg.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_RISING;
  inj_ch_cfg.InjectedDiscontinuousConvMode = DISABLE;
  inj_ch_cfg.AutoInjectedConv = DISABLE;
  status = HAL_ADCEx_InjectedConfigChannel(&hadc1, &inj_ch_cfg);
  if (status != HAL_OK)
  {
    return status;
  }

  return HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
}

int adc_start_cnv(adc_h *adc_s)
{
  if (adc_s == NULL || adc_s->adc_init == NULL)
  {
    return HAL_ERROR;
  }

  if (adc_s->adc.init_flag == 0)
  {
    int ret = adc_s->adc_init(&adc_s->adc.sample, adc_s->adc.cfg);
    if (ret != HAL_OK)
    {
      return ret;
    }
    adc_s->adc.hadc = &hadc1;
    adc_s->adc.init_flag = 1U;
  }
  conv_cplt = 0U;
  HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
  return HAL_ADCEx_InjectedStart_IT(&hadc1);
}

float adc_get_current(adc_h *adc_s)
{
  if (adc_s == NULL || adc_s->get_data == NULL ||
      (unsigned)adc_s->current_id >= CURRENT_CHANNELS)
  {
    return NAN;
  }
  if (adc_s->get_data(&adc_s->adc) != HAL_OK)
  {
    return NAN;
  }
  return adc_s->adc.sample.channel[adc_s->current_id].current;
}

static uint8_t take_raw(uint16_t raw[CURRENT_CHANNELS])
{
  if (!conv_cplt)
    return 0;

  // Only calibration reads from outside the ADC interrupt.
  uint32_t irq_enabled = !on_currents && NVIC_GetEnableIRQ(ADC1_2_IRQn);
  if (irq_enabled)
    HAL_NVIC_DisableIRQ(ADC1_2_IRQn);
  for (uint16_t i = 0; i < CURRENT_CHANNELS; i++)
  {
    raw[i] = current_raw[i];
  }
  conv_cplt = 0U;
  if (irq_enabled)
  {
    HAL_NVIC_EnableIRQ(ADC1_2_IRQn);
  }
  return 1;
}

HAL_StatusTypeDef adc_calibrate_zero(adc_api *api)
{
  if (!api || !api->hadc || !api->init_flag)
    return HAL_ERROR;

  enum { SAMPLES = 256, TIMEOUT_MS = 100 };
  const uint32_t full_scale = __HAL_ADC_DIGITAL_SCALE(ADC_RESOLUTION);
  uint32_t sum[CURRENT_CHANNELS] = {0};
  uint32_t started = HAL_GetTick();
  for (unsigned n = 0; n < SAMPLES; ++n)
  {
    uint16_t raw[CURRENT_CHANNELS];
    while (!take_raw(raw))
    {
      if (HAL_GetTick() - started >= TIMEOUT_MS)
        return HAL_TIMEOUT;
    }
    for (unsigned i = 0; i < CURRENT_CHANNELS; ++i)
    {
      if (raw[i] == 0 || raw[i] >= full_scale)
        return HAL_ERROR;
      sum[i] += raw[i];
    }
  }
  for (unsigned i = 0; i < CURRENT_CHANNELS; ++i)
  {
    // SENSE3 (CURRENT_C) measures phase U on this board.
    const float shunt_ohm = i == CURRENT_C ? SENSE3_EFFECTIVE_SHUNT_OHM : CURRENT_SHUNT_OHM;
    api->cfg[i].zero_raw = (float)sum[i] / SAMPLES;
    api->cfg[i].amp_per_count =
        CURRENT_REFERENCE_V / ((full_scale + 1U) * CURRENT_GAIN * shunt_ohm);
  }
  return HAL_OK;
}

uint16_t adc_get_data_ina240a2(adc_api *api)
{
  if (!api || !api->hadc || !api->init_flag || !api->cfg[0].amp_per_count)
    return HAL_ERROR;

  uint16_t raw[CURRENT_CHANNELS];
  if (!take_raw(raw))
  {
    return HAL_BUSY;
  }

  for (uint16_t i = 0; i < CURRENT_CHANNELS; i++)
  {
    api->sample.channel[i].raw_median = raw[i];
    api->sample.channel[i].current =
        (raw[i] - api->cfg[i].zero_raw) * api->cfg[i].amp_per_count;
  }
  api->sample.seqence++;
  api->sample.t_end_ms = HAL_GetTick();
  return HAL_OK;
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  if (hadc->Instance == ADC_INSTANCE)
  {
    // shortcut: service this IRQ before the next sequence overwrites JDR; verify latency before FOC.
    static const uint32_t cur_rank[CURRENT_CHANNELS] = {
        [CURRENT_A] = ADC_CURRENT_A_RANK,
        [CURRENT_B] = ADC_CURRENT_B_RANK,
        [CURRENT_C] = ADC_CURRENT_C_RANK,
    };
    for (uint16_t i = 0; i < CURRENT_CHANNELS; i++)
    {
      current_raw[i] = HAL_ADCEx_InjectedGetValue(hadc, cur_rank[i]);
    }
    conv_cplt = 1U;
    if (on_currents)
      on_currents();
  }
}

void ADC1_2_IRQHandler(void)
{
  HAL_ADC_IRQHandler(&hadc1);
}
