#pragma once
#include <stdint.h>

typedef enum
{
  U,
  V,
  W,
  ALL_CHNL
} channels_name;

typedef struct
{
  float a;
  float b;
  float c;
} phase_duty_t;

typedef uint8_t (*init)(void);
typedef uint8_t (*write)(phase_duty_t duty, channels_name chn);
typedef uint8_t (*start)(void);
typedef uint8_t (*stop)(void);

typedef struct
{
  uint8_t init_drv;
  phase_duty_t duty;
  init init_pwm;
  write write_pwm;
  start start_pwm;
  stop stop_pwm;
} pwm_h;

phase_duty_t
sine_calculate(float angle, float amplitude);
