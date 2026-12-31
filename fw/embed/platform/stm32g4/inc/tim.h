#pragma once
#include "stm32g4xx_hal.h"
#include "pwm.h"
extern TIM_HandleTypeDef htim1;

typedef struct
{
  TIM_HandleTypeDef *tim;
} drv8313_en_pins;
// Call after rcc_init(), before starting PWM. Returns 1 on success, 0 on error.
// Resets TIM1 and leaves the timer and all three driver enables off.
uint8_t init_drv8313(void);
uint8_t start_drv8313(void);
uint8_t write_drv8313(phase_duty_t duty, channels_name chnl);
uint8_t stop_drv8313(void);
