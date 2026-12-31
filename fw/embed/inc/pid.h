#pragma once
#include <stdint.h>
#include "math.h"

enum
{
  PID_GAIN_KP = 1U << 0,
  PID_GAIN_KI = 1U << 1,
  PID_GAIN_KD = 1U << 2,
  PID_GAIN_ALL = PID_GAIN_KP | PID_GAIN_KI | PID_GAIN_KD
};
typedef struct
{
  float kp;
  float ki;
  float kd;
} pid_coef_t;
// Use T_FREQ for know te period of system
typedef struct
{
  pid_coef_t cf;
  float error;
  float preverror;
  float reference;
  float prevmeasure;
  float integral;
  float diff;
  float ki_dt; // this use for accelerate calc
  float kd_dt;
  float min;
  float max;

  float lowpass_filter_val;

  float T;
  float res;
} pid_ctrl_h;

// Sampling period in seconds.
void PIDInit(pid_ctrl_h *pid, float p, float i, float d, float min, float max, float period);
void UpdatePIDCoef(pid_ctrl_h *pid, uint8_t choose_cf, const pid_coef_t *src);
float PIDUpdate(pid_ctrl_h *pid, float set_val, float measure);
