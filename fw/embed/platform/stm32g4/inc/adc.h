#pragma once
#include "config.h"
#include "stm32g4xx_hal.h"

enum
{
  CURRENT_CHANNELS = ADC_CHANNEL_COUNT
};

typedef enum
{
  CURRENT_A = ADC_CURRENT_A_INDEX,
  CURRENT_B = ADC_CURRENT_B_INDEX,
  CURRENT_C = ADC_CURRENT_C_INDEX
} current_id_t;

typedef struct
{
  uint16_t raw_median;
  uint16_t raw_median_x2;

  float current;
  uint32_t flags;
  ADC_ChannelConfTypeDef *channels;
} current_value_t; // object for once adc

typedef struct
{
  current_value_t channel[CURRENT_CHANNELS];
  uint32_t seqence;
  uint32_t t_end_ms;
  uint32_t dropped_blocks;
  uint32_t flags;
} current_sample_t; // object for measurement

typedef struct
{
  float zero_raw;
  float amp_per_count;
  uint16_t rail_low;
  uint16_t rail_high;
} current_channel_cfg_t; // hardware config

typedef struct
{
  uint8_t init_flag;
  current_sample_t sample;
  current_channel_cfg_t cfg[CURRENT_CHANNELS];
  ADC_HandleTypeDef *hadc;
} adc_api; // drivers for work with adc and support SOLID patterns

typedef int16_t (*init_func)(current_sample_t *, current_channel_cfg_t *);
typedef uint16_t (*get_adc_data)(adc_api *);

//
typedef struct
{
  adc_api adc;
  current_id_t current_id;
  init_func adc_init;
  get_adc_data get_data;
} adc_h;

int adc_start_cnv(adc_h *adc);
// Run with the ADC trigger active and all phase currents at zero.
HAL_StatusTypeDef adc_calibrate_zero(adc_api *api);
// Returns the selected channel current, or NAN if the read fails.
float adc_get_current(adc_h *adc);
// get data take in &adc_api current and calc his. Count of current = CURRENT_CHANNELS
uint16_t adc_get_data(adc_api *);
int16_t adc_init_ina240a2(current_sample_t *adc, current_channel_cfg_t *channel);
uint16_t adc_get_data_ina240a2(adc_api *api);
