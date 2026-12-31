#include "pid.h"

void PIDInit(pid_ctrl_h *pid, float p, float i, float d, float min, float max, float period)
{
  if (!pid || !isfinite(period) || period <= 0.0f)
    return;
  pid->min = min;
  pid->max = max;
  pid->T = period;
  const pid_coef_t pid_cf = {.kp = p, .ki = i, .kd = d};
  UpdatePIDCoef(pid, PID_GAIN_ALL, &pid_cf);
}

void UpdatePIDCoef(pid_ctrl_h *pid, uint8_t choose_cf, const pid_coef_t *src)
{
  if (!pid || !src)
    return;

  if (choose_cf & PID_GAIN_KP)
    pid->cf.kp = src->kp;

  if (choose_cf & PID_GAIN_KI)
  {
    pid->cf.ki = src->ki;
    pid->ki_dt = src->ki * pid->T * 0.5f;
  }

  if (choose_cf & PID_GAIN_KD)
  {
    pid->cf.kd = src->kd;
    pid->kd_dt = src->kd == 0.0f ? 0.0f :
        2.0f * src->kd / (2.0f * pid->lowpass_filter_val + pid->T);
  }
}

float PIDUpdate(pid_ctrl_h *pid, float set_val, float measure)
{
  if (!pid || pid->T <= 0.0f)
    return NAN;
  pid->error = set_val - measure;
  float p = pid->cf.kp * pid->error;
  float i = pid->ki_dt * (pid->error + pid->preverror) + pid->integral;
  float d = 0.0f;
  if (pid->cf.kd != 0.0f)
  {
    float tau2 = 2.0f * pid->lowpass_filter_val;
    d = pid->kd_dt * (measure - pid->prevmeasure) +
        (tau2 - pid->T) / (tau2 + pid->T) * pid->diff;
  }

  float ret = p + i + d;
  if (!isfinite(ret))
    return NAN;
  pid->preverror = pid->error;
  if (!((ret > pid->max && pid->error > 0) || (ret < pid->min && pid->error < 0)))
  {
    pid->integral = i;
  }
  ret = fminf(pid->max, fmaxf(pid->min, ret));
  pid->diff = d;
  pid->prevmeasure = measure;
  pid->res = ret;
  return ret;
}
