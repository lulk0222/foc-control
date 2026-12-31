#pragma once
#include "pwm.h"
#include <stddef.h>
#include <math.h>
#define CNT_SECTORS 6
typedef struct
{
  float a;
  float b;
  float c;
} abc_t;

typedef struct
{
  float alpha;
  float beta;
} alpha_beta_t;

typedef struct
{
  float cosin;
  float sinus;
} rotate_t;

typedef struct
{
  float d;
  float q;
} dq_t;

// Check all measured phases and the inferred Ia before replacing it for FOC.
uint8_t reconstruct_phase_a(abc_t *currents, float limit);
alpha_beta_t clarke_transform(abc_t *abc);
abc_t inverse_clarke_transform(alpha_beta_t *ab);

dq_t park_transform(alpha_beta_t *ab, rotate_t rot);
alpha_beta_t inverse_park_transform(dq_t *dq, rotate_t rot);

phase_duty_t svpwm(alpha_beta_t *voltage, float v_bus);
