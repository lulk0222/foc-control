#include "platform.h"
#include "config.h"
#include "led.h"
#include "fdcan_hw.h"
#include "rcc.h"
#include "as5048.h"
#include "spi_hw.h"
#include "adc.h"
#include "tim.h"
#include "cordic.h"
#include "FreeRTOS.h"
#include "task.h"

const float motor_bus_voltage = MOTOR_BUS_VOLTAGE_V;
const uint32_t pwm_frequency_hz = PWM_FREQUENCY_HZ;
FDCAN_HandleTypeDef fdcan;

void xPortSysTickHandler(void);

void SysTick_Handler(void)
{
  HAL_IncTick();
  if (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED)
    xPortSysTickHandler();
}

static adc_h ina240a2;

// SENSE1/2/3 measure PGND3/2/1. Positive shunt current flows out of the motor.
static inline abc_t phase_currents(const volatile current_sample_t *sample)
{
  return (abc_t){
      .a = -sample->channel[CURRENT_C].current,
      .b = -sample->channel[CURRENT_B].current,
      .c = -sample->channel[CURRENT_A].current,
  };
}

uint8_t motor_init(motor_t *mtr)
{
  if (mtr == NULL)
    return 0;

  // Initialization leaves motion parameters at zero and the motor stopped.
  *mtr = (motor_t){0};

  mtr->pwm.init_pwm = init_drv8313;
  mtr->pwm.write_pwm = write_drv8313;
  mtr->pwm.start_pwm = start_drv8313;
  mtr->pwm.stop_pwm = stop_drv8313;
  mtr->pwm.duty = (phase_duty_t){
      .a = 0.5f,
      .b = 0.5f,
      .c = 0.5f,
  };
  if (!mtr->pwm.init_pwm())
    return 0;
  mtr->pwm.init_drv = 1;
  return 1;
}

uint32_t platform_millis(void) { return HAL_GetTick(); }

_Noreturn void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

uint8_t platform_monitor_currents(void)
{
  if (!stop_drv8313())
    return 0;
  // Keep the ADC trigger running with all three outputs disabled.
  return HAL_TIM_Base_Start(&htim1) == HAL_OK;
}

current_status_t platform_read_currents(abc_t *currents)
{
  if (!currents || !ina240a2.get_data)
    return CURRENT_ERROR;
  uint16_t status = ina240a2.get_data(&ina240a2.adc);
  if (status != HAL_OK)
    return status == HAL_BUSY ? CURRENT_BUSY : CURRENT_ERROR;
  *currents = phase_currents(&ina240a2.adc.sample);
  return CURRENT_OK;
}

uint8_t platform_last_currents(abc_t *currents)
{
  const volatile current_sample_t *sample = &ina240a2.adc.sample;
  uint32_t seq;
  do
  {
    seq = sample->seqence;
    *currents = phase_currents(sample);
  } while (seq != sample->seqence);
  return seq != 0;
}

uint8_t platform_init(motor_t *motor, encoder_t *encoder)
{
  if (!motor || !encoder || HAL_Init() != HAL_OK || !rcc_init())
  {
    return 0;
  }
  cordic_init();
  if (!motor_init(motor))
  {
    return 0;
  }
  static as5048_t sensor = {.spi = &encoder_spi, .now_us = encoder_now_us};
  *encoder = as5048_encoder(&sensor);
  if (encoder->init(encoder->ctx) != ENC_OK)
  {
    return 0;
  }
  ina240a2.adc_init = adc_init_ina240a2;
  ina240a2.get_data = adc_get_data_ina240a2;

  if (led_heartbit_init(LED_PORT, LED_PIN, LED_TOGGLE_INTERVAL_MS) <= 0)
  {
    return 0; // error
  }
  if (fd_init(CAN_INSTANCE, &fdcan) != FDCAN_RDY)
  {
    return 0;
  }
  int adc_status = adc_start_cnv(&ina240a2);
  // TIM1 triggers TIM4 and the ADC while PWM channels and driver enables stay off.
  if (adc_status != HAL_OK || HAL_TIM_Base_Start(&htim1) != HAL_OK)
  {
    return 0;
  }
  adc_status = adc_calibrate_zero(&ina240a2.adc);
  if (HAL_TIM_Base_Stop(&htim1) != HAL_OK || adc_status != HAL_OK)
  {
    return 0;
  }
  return 1;
}
