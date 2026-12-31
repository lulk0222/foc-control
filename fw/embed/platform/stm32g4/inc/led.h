#pragma once
#include "stm32g4xx_hal.h"

int led_heartbit_init(GPIO_TypeDef *port, uint16_t pin, uint16_t delay_ms);
int set_delay_heatbeat(uint32_t del);
