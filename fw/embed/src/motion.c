#include "motion.h"
#include <float.h>

#define TWO_PI_F 6.283185307f

static float angle_delta(float delta)
{
  // Avoid remainderf in the ADC interrupt, including when crossing zero.
  if (fabsf(delta) <= 0.5f * TWO_PI_F)
    return delta;
  if (fabsf(delta) < 1.5f * TWO_PI_F)
    return delta - copysignf(TWO_PI_F, delta);
  return remainderf(delta, TWO_PI_F);
}

float motion_filter_angle(float previous, float angle, float dt)
{
  const float tau = 0.002f;
  if (!isfinite(previous))
    return angle;

  // Follow the shortest arc across the encoder's zero.
  float delta = angle_delta(angle - previous);
  float filtered = previous + dt / (tau + dt) * delta;
  if (filtered < 0.0f)
    filtered += TWO_PI_F;
  if (filtered >= TWO_PI_F)
    filtered -= TWO_PI_F;
  return filtered;
}

uint8_t motion_update_feedback(motion_t *m, float angle, float dt)
{
  if (!m || !isfinite(angle) || !isfinite(dt) || dt <= 0.0f)
    return 0;

  if (!m->has_angle)
  {
    m->previous_angle = angle;
    m->abs_angle = angle;
    m->speed = 0.0f;
    m->round = 0;
    m->sign = 0;
    m->has_angle = 1;
    return 1;
  }

  const float step = angle - m->previous_angle;
  float delta = angle_delta(step);
  // A half-turn has no unique direction. Allow for rounding in radians.
  if (fabsf(delta) >= (0.5f - FLT_EPSILON) * TWO_PI_F)
    delta = 0.0f;
  else if (step < -0.5f * TWO_PI_F && m->round < INT32_MAX)
  {
    ++m->round;
  }
  else if (step > 0.5f * TWO_PI_F && m->round > INT32_MIN)
  {
    --m->round;
  }
  m->abs_angle = m->round * TWO_PI_F + angle;
  m->sign = (delta > 0.0f) - (delta < 0.0f);
  m->previous_angle = angle;
  const float tau = 0.012f;
  float speed = delta / dt;
  m->speed += dt / (tau + dt) * (speed - m->speed);
  return 1;
}

uint8_t motion_update(motion_t *m, float angle)
{
  if (!m)
    return 0;
  const uint8_t had_angle = m->has_angle;
  if (!motion_update_feedback(m, angle, m->velocity.T))
    return 0;
  if (!had_angle)
    return 1;

  float iq = m->target;
  if (m->mode != MOTION_CURRENT)
  {
    float speed_ref = m->target;
    if (m->mode == MOTION_POSITION)
    {
      float error = m->target - m->abs_angle;
      speed_ref = PIDUpdate(&m->position, error, 0.0f);
    }
    iq = PIDUpdate(&m->velocity, speed_ref, m->speed);
    if (m->encoder_sign < 0)
      iq = -iq;
  }
  if (!isfinite(iq) || fabsf(iq) > m->velocity.max)
    return 0;
  m->foc.current_ref.q = iq;
  return 1;
}
