// cc -O2 -DSTM32G431xx $(sed -n 's/^C_INCLUDES = //p' build/CMakeFiles/luz.elf.dir/flags.make) -ffunction-sections -Wl,--gc-sections tests/test_adc_zero.c -o build/test_adc_zero && build/test_adc_zero
#include <assert.h>
#include "adc.h"

#undef NVIC_GetEnableIRQ
#define NVIC_GetEnableIRQ(irq) 1U
#include "../platform/stm32g4/src/adc.c"

static unsigned frames, limit;
static uint32_t ticks;
static uint16_t phase_c = 2050;
static unsigned callbacks;

static void on_sample(void)
{
  uint16_t raw[CURRENT_CHANNELS];
  assert(take_raw(raw) && raw[CURRENT_C] == phase_c);
  assert(!take_raw(raw));
  ++callbacks;
}

void HAL_NVIC_DisableIRQ(IRQn_Type irq) { assert(irq == ADC1_2_IRQn); }
void HAL_NVIC_EnableIRQ(IRQn_Type irq) { assert(irq == ADC1_2_IRQn); }

uint32_t HAL_ADCEx_InjectedGetValue(const ADC_HandleTypeDef *adc, uint32_t rank)
{
  assert(adc == &hadc1);
  if (rank == ADC_CURRENT_A_RANK)
    return 2040 + frames % 2;
  if (rank == ADC_CURRENT_B_RANK)
    return 2060;
  assert(rank == ADC_CURRENT_C_RANK);
  return phase_c;
}

uint32_t HAL_GetTick(void)
{
  if (frames < limit && !conv_cplt)
  {
    HAL_ADCEx_InjectedConvCpltCallback(&hadc1);
    ++frames;
  }
  return ticks++ / 20;
}

int main(void)
{
  hadc1.Instance = ADC_INSTANCE;
  adc_api api = {.hadc = &hadc1, .init_flag = 1};
  assert(adc_get_data_ina240a2(&api) == HAL_ERROR);
  limit = 257;
  assert(adc_calibrate_zero(&api) == HAL_OK);
  assert(frames == 256);
  assert(api.cfg[CURRENT_A].zero_raw == 2040.5f);
  assert(api.cfg[CURRENT_B].zero_raw == 2060.0f);
  assert(api.cfg[CURRENT_C].zero_raw == 2050.0f);

  phase_c = 2052;
  HAL_GetTick();
  assert(adc_get_data_ina240a2(&api) == HAL_OK);
  const float step = CURRENT_REFERENCE_V / (4096.0f * CURRENT_GAIN * CURRENT_SHUNT_OHM);
  const float sense3_step = CURRENT_REFERENCE_V / (4096.0f * CURRENT_GAIN * SENSE3_EFFECTIVE_SHUNT_OHM);
  assert(api.cfg[CURRENT_B].amp_per_count == step);
  assert(api.sample.channel[CURRENT_A].current == -0.5f * step);
  assert(api.sample.channel[CURRENT_B].current == 0.0f);
  assert(api.sample.channel[CURRENT_C].current == 2.0f * sense3_step);

  limit += 255;
  assert(adc_calibrate_zero(&api) == HAL_TIMEOUT);
  assert(api.cfg[CURRENT_C].zero_raw == 2050.0f);
  phase_c = 4095;
  ++limit;
  assert(adc_calibrate_zero(&api) == HAL_ERROR);
  assert(api.cfg[CURRENT_C].zero_raw == 2050.0f);
  platform_on_currents(on_sample);
  HAL_ADCEx_InjectedConvCpltCallback(&hadc1);
  assert(callbacks == 1);
}
