#pragma once
#include "FreeRTOS.h"
#include "queue.h"
#include "fdcan.h"
#include "motion.h"

enum
{
  LED_PRIOR = 1,
  SAVE_PRIOR,
  CAN_PRIOR,
  ENC_PRIOR,
  MOTOR_PRIOR = CAN_PRIOR + 1
};

extern QueueHandle_t cmd_can;
extern motion_t motion;
extern foc_calibrate_t cal;
void foc_callback(void);
uint8_t app_tasks_init(encoder_t *encoder);
