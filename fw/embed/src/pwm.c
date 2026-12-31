#include "pwm.h"
#include "motor.h"
#include "platform.h"
#include <stddef.h>
#include <math.h>

#define TWO_PI_F 6.283185307f
#define PHASE_120_RAD (TWO_PI_F / 3.0f)
phase_duty_t
sine_calculate(float angle, float amplitude)
{
  phase_duty_t buffer = {0};
  amplitude = fminf(fmaxf(amplitude, 0.0f), 0.5f * motor_bus_voltage);
  float scale = amplitude / motor_bus_voltage;
  buffer.a = 0.5f + scale * sinf(angle);
  buffer.b = 0.5f + scale * sinf(angle - PHASE_120_RAD);
  buffer.c = 0.5f + scale * sinf(angle + PHASE_120_RAD);
  return buffer;
}

uint8_t motor_update(motor_t *motor, float dt)
{
  if (motor == NULL || !motor->running || !motor->pwm.init_drv ||
      motor->pwm.write_pwm == NULL)
    return 0;

  if (!isfinite(dt) || dt <= 0.0f || !isfinite(motor->el_angle) ||
      !isfinite(motor->frequency_hz) || !isfinite(motor->amplitude) ||
      motor->amplitude < 0.0f || motor->amplitude > 0.5f * motor_bus_voltage)
    return 0;
  float angle = motor->el_angle + TWO_PI_F * motor->frequency_hz * dt;
  if (!isfinite(angle))
    return 0;
  angle = fmodf(angle, TWO_PI_F);
  if (angle < 0.0f)
    angle += TWO_PI_F;

  phase_duty_t duty = sine_calculate(angle, motor->amplitude);
  if (!motor->pwm.write_pwm(duty, ALL_CHNL))
    return 0;

  motor->el_angle = angle;
  motor->pwm.duty = duty;
  return 1;
}
