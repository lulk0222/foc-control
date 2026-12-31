#include "cordic.h"
#include "platform.h"
#include "stm32g4xx_hal.h"
#include "stm32g4xx_ll_cordic.h"

void cordic_init(void)
{
  __HAL_RCC_CORDIC_CLK_ENABLE();
  // Reset restores the unit modulus, so only the angle needs to be written.
  __HAL_RCC_CORDIC_FORCE_RESET();
  __HAL_RCC_CORDIC_RELEASE_RESET();
  LL_CORDIC_Config(CORDIC, LL_CORDIC_FUNCTION_COSINE,
                   LL_CORDIC_PRECISION_6CYCLES, LL_CORDIC_SCALE_0,
                   LL_CORDIC_NBWRITE_1, LL_CORDIC_NBREAD_2,
                   LL_CORDIC_INSIZE_32BITS, LL_CORDIC_OUTSIZE_32BITS);
}

rotate_t platform_sincos(float angle)
{
  if (!isfinite(angle))
    return (rotate_t){NAN, NAN};

  const float pi = 3.14159265359f;
  const float phase = remainderf(angle, 2.0f * pi) / pi;
  // Q1.31 represents -pi but not +pi, which is the same direction.
  const int32_t q = phase >= 1.0f ? INT32_MIN : (int32_t)(phase * 0x1p31f);
  LL_CORDIC_WriteData(CORDIC, (uint32_t)q);

  rotate_t r;
  r.cosin = (int32_t)LL_CORDIC_ReadData(CORDIC) * 0x1p-31f;
  r.sinus = (int32_t)LL_CORDIC_ReadData(CORDIC) * 0x1p-31f;
  return r;
}
