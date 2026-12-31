#include "control.h"

const float sqrt3 = 1.7320508f;

static const rotate_t rotation[CNT_SECTORS] = {
    {1.0f, 0.0000000f},   // 0°
    {0.5f, 0.8660254f},   // 60°
    {-0.5f, 0.8660254f},  // 120°
    {-1.0f, 0.0000000f},  // 180°
    {-0.5f, -0.8660254f}, // 240°
    {0.5f, -0.8660254f}   // 300°
};

uint8_t reconstruct_phase_a(abc_t *currents, float limit)
{
  if (!currents || !isfinite(limit) || limit <= 0.0f)
    return 0;

  float ia = -currents->b - currents->c;
  if (!(fabsf(currents->a) <= limit && fabsf(currents->b) <= limit &&
        fabsf(currents->c) <= limit && fabsf(ia) <= limit))
    return 0;

  currents->a = ia;
  return 1;
}

alpha_beta_t clarke_transform(abc_t *abc)
{
  if (!abc || !isfinite(abc->a) || !isfinite(abc->b) || !isfinite(abc->c) ||
      fabsf(abc->a + abc->b + abc->c) > 0.03f)
    return (alpha_beta_t){NAN, NAN}; // if current don't match
  alpha_beta_t clark_data = {0.0f, 0.0f};
  clark_data.alpha = abc->a;
  clark_data.beta = (2 * abc->b + abc->a) / sqrt3;
  return clark_data;
}

abc_t inverse_clarke_transform(alpha_beta_t *ab)
{
  if (ab == NULL)
  {
    while (1)
    {
      // add error proccesing
    }
  }
  abc_t res_data = {0};
  res_data.a = ab->alpha;
  res_data.b = (sqrt3 * ab->beta - res_data.a) / 2;
  res_data.c = -res_data.a - res_data.b;
  return res_data;
}

dq_t park_transform(alpha_beta_t *ab, rotate_t rot)
{
  if (ab == NULL)
  {
    while (1)
    {
      // add error proccesing
    }
  }
  const float c = rot.cosin;
  const float s = rot.sinus;
  dq_t park_data = {0};
  park_data.d = ab->alpha * c + ab->beta * s;
  park_data.q = -ab->alpha * s + ab->beta * c;
  return park_data;
}

alpha_beta_t inverse_park_transform(dq_t *dq, rotate_t rot)
{
  if (dq == NULL)
  {
    while (1)
    {
      // add error proccesing
    }
  }
  const float c = rot.cosin;
  const float s = rot.sinus;
  alpha_beta_t part_ret = {0};
  part_ret.alpha = dq->d * c - dq->q * s;
  part_ret.beta = dq->d * s + dq->q * c;
  return part_ret;
}

static uint8_t get_sector(alpha_beta_t *v)
{
  if (v == NULL)
  {
    while (1)
    {
      // add error proccesing
    }
  }
  uint8_t offset = 0;
  float a = v->alpha, b = v->beta;
  if ((b < 0.0f) || (a < 0.0f && b == 0.0f)) // if lower part
  {
    // Figure simmetric and we check only up part
    a = -v->alpha;
    b = -v->beta;
    offset = 3;
  }

  const float h = sqrt3 * a;
  if (b < h) // 1 or 4 sector
  {
    offset += 1;
  }

  else if (b > -h)
  {
    offset += 2;
  }

  else
  {
    offset += 3;
  }
  return offset;
}

phase_duty_t svpwm(alpha_beta_t *voltage, float v_bus)
{
  if (voltage == NULL)
  {
    while (1)
    {
      // add error proccesiing
    }
  }
  phase_duty_t res = {0.5f, 0.5f, 0.5f};
  uint8_t sector = get_sector(voltage);
  rotate_t buff = rotation[sector - 1];
  float x = voltage->alpha * buff.cosin + voltage->beta * buff.sinus;
  float y = voltage->alpha * -buff.sinus + voltage->beta * buff.cosin;

  float T1 = (3.0f * x - sqrt3 * y) / (2 * v_bus);
  float T2 = sqrt3 * y / v_bus;

  float sum = T1 + T2;
  if (sum > 1.0f)
  {
    T1 /= sum;
    T2 /= sum;
  }

  float T0 = (1.0f - T1 - T2) * 0.5f;

  switch (sector)
  {
  case 1:
    res.a = T1 + T2 + T0;
    res.b = T2 + T0;
    res.c = T0;
    break;

  case 2:
    res.a = T1 + T0;
    res.b = T1 + T2 + T0;
    res.c = T0;
    break;

  case 3:
    res.a = T0;
    res.b = T1 + T2 + T0;
    res.c = T2 + T0;
    break;

  case 4:
    res.a = T0;
    res.b = T1 + T0;
    res.c = T1 + T2 + T0;
    break;

  case 5:
    res.a = T2 + T0;
    res.b = T0;
    res.c = T1 + T2 + T0;
    break;

  case 6:
    res.a = T1 + T2 + T0;
    res.b = T0;
    res.c = T1 + T0;
    break;
  }

  if (isfinite(res.a) && isfinite(res.b) && isfinite(res.c))
  {
    res.a = fminf(1.0f, fmaxf(0.0f, res.a));
    res.b = fminf(1.0f, fmaxf(0.0f, res.b));
    res.c = fminf(1.0f, fmaxf(0.0f, res.c));
  }
  return res;
}
