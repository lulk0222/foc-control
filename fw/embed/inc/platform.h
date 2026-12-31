#pragma once
#include "control.h"
#include "encoder.h"
#include "motor.h"

typedef enum
{
  CURRENT_OK,
  CURRENT_BUSY,
  CURRENT_ERROR
} current_status_t;

extern const float motor_bus_voltage;
extern const uint32_t pwm_frequency_hz;

// Initializes the board and calibrates the current sensors with PWM disabled.
uint8_t platform_init(motor_t *motor, encoder_t *encoder);
_Noreturn void Error_Handler(void);
uint32_t platform_millis(void);
// Angle in radians. Only the FOC loop owns the CORDIC transaction.
rotate_t platform_sincos(float angle);
int led_toggle(void);
uint32_t led_get_delay(void);
current_status_t platform_read_currents(abc_t *currents);
// Copy the last converted sample without consuming the next ADC reading.
uint8_t platform_last_currents(abc_t *currents);
// Register with PWM stopped, after ADC zero calibration.
void platform_on_currents(void (*callback)(void));
// Start ADC triggering with the driver outputs disabled.
uint8_t platform_monitor_currents(void);
