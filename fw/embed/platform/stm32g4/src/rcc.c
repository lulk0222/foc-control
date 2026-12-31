#include "rcc.h"

int rcc_init()
{
  __HAL_RCC_PWR_CLK_ENABLE();
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST) !=
      HAL_OK)
  {
    return 0;
  }

  RCC_OscInitTypeDef osc = {
      .OscillatorType = RCC_OSCILLATORTYPE_HSI,
      .HSEState = RCC_HSE_OFF,
      .LSEState = RCC_LSE_OFF,
      .HSIState = RCC_HSI_ON,
      .LSIState = RCC_LSI_OFF,
      .HSI48State = RCC_HSI48_ON,
      .PLL.PLLState = RCC_PLL_ON,
      .PLL.PLLSource = RCC_PLLSOURCE_HSI,
      .PLL.PLLM = RCC_PLLM_DIV4,
      .PLL.PLLN = (uint32_t)85,  // 340MHz
      .PLL.PLLP = RCC_PLLP_DIV6, // 56.67 MHz for single ADC operation
      .PLL.PLLQ = RCC_PLLQ_DIV4, // 85 MHz for FDCAN
      .PLL.PLLR = RCC_PLLR_DIV2, // 170 MHz for core
      .HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT,
  };

  if (HAL_RCC_OscConfig(&osc) != HAL_OK)
  {
    return 0;
  }
  RCC_ClkInitTypeDef clk = {
      .ClockType = RCC_CLOCKTYPE_ALL,
      .SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK,
      .AHBCLKDivider = RCC_SYSCLK_DIV1,
      .APB1CLKDivider = RCC_HCLK_DIV1,
      .APB2CLKDivider = RCC_HCLK_DIV1,

  };

  if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4) != HAL_OK)
  {
    return 0;
  }

  RCC_PeriphCLKInitTypeDef per = {
      .PeriphClockSelection = RCC_PERIPHCLK_FDCAN | RCC_PERIPHCLK_ADC12,
      .FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL,
      .Adc12ClockSelection = RCC_ADC12CLKSOURCE_PLL,
  };
  if (HAL_RCCEx_PeriphCLKConfig(&per) != HAL_OK)
  {
    return 0;
  }

  return 1;
}
