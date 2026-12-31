#pragma once
#include "spi.h"
#include "stm32g4xx_hal.h"

typedef struct
{
  GPIO_TypeDef *port;
  uint16_t pin;
} spi_cs_t;

extern const spi_device_t encoder_spi;
uint32_t encoder_now_us(void);
