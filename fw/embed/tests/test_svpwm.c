// cc -std=c11 -Iinc -I../config tests/test_svpwm.c src/control.c -lm -o /tmp/test_svpwm && /tmp/test_svpwm
#include "control.h"
#include <assert.h>
#include <math.h>

int main(void)
{
  for (int i = 0; i < 3600; ++i)
  {
    const float angle = i * (6.283185307f / 3600.0f);
    alpha_beta_t v = {16.0f * cosf(angle), 16.0f * sinf(angle)};
    const rotate_t rot = {cosf(angle), sinf(angle)};
    dq_t dq = park_transform(&v, rot);
    assert(fabsf(dq.d - 16.0f) < 1e-5f && fabsf(dq.q) < 1e-5f);
    alpha_beta_t ab = inverse_park_transform(&dq, rot);
    assert(fabsf(ab.alpha - v.alpha) < 1e-5f && fabsf(ab.beta - v.beta) < 1e-5f);

    phase_duty_t duty = svpwm(&v, 24.0f);
    assert(duty.a >= 0.0f && duty.a <= 1.0f);
    assert(duty.b >= 0.0f && duty.b <= 1.0f);
    assert(duty.c >= 0.0f && duty.c <= 1.0f);
  }
  alpha_beta_t invalid = {NAN, 0.0f};
  assert(isnan(svpwm(&invalid, 24.0f).a));
}
