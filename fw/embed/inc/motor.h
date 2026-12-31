#pragma once
#include "pwm.h"

typedef struct
{
  uint8_t pole_pairs;
  pwm_h pwm;
  float m_angle;            // Mechanical angle, radians
  float el_angle;           // Electrical angle, radians.
  float frequency_hz;       // Signed electrical frequency.
  float amplitude;          // Phase voltage amplitude in volts.
  volatile uint8_t running; // Cleared by the ADC interrupt on a fault.
} motor_t;

// Called by platform_init with PWM disabled.
// Returns 1 on success, 0 on failure; assign motion parameters after this call.
uint8_t motor_init(motor_t *mtr);
// Call periodically after successful init/start; dt is elapsed time in seconds.
// Returns 0 when inactive or on error; the caller must stop on an active error.
uint8_t motor_update(motor_t *motor, float dt);
