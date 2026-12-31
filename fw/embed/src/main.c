#include "app_tasks.h"
#include "commands.h"
#include "config.h"
#include "platform.h"
#include "storage.h"
#include "task.h"

static motor_t motor;
static encoder_t encoder;
motion_t motion;
foc_calibrate_t cal = {.status = CAL_NOT_RUN, .delta = NAN};

static bool controllers_init(void)
{
  const float iq_limit = 0.85f * 1.2f;
  const float kp = PID_CURRENT_KP;
  const float ki = PID_CURRENT_KI;

  if (!pwm_frequency_hz || pwm_frequency_hz % 1000U || kp <= 0.0f)
    return false;

  motor.pole_pairs = 14;
  motion.torque_constant = 0.25f; // Estimated N·m/A for GM6208-150T.
  if (!foc_init(&motion.foc, &motor, 0.0f, kp, ki, ki / kp, 1.0f / pwm_frequency_hz))
    return false;

  PIDInit(&motion.position, 0, 0, 0, -5.0f, 5.0f, 0.001f);
  PIDInit(&motion.velocity, 0, 0, 0, -iq_limit, iq_limit, 0.001f);
  for (uint8_t i = 0; i < PID_COUNT; i++)
  {
    if (!load_pid(&motion, i) && !load_std_val_config(&motion, i))
      return false;
  }
  return true;
}

void app_start(void)
{
  const float alignment_voltage = 3.0f; // V
  const float current_limit = 2.5f;     // A per phase during calibration

  if (!platform_init(&motor, &encoder))
    Error_Handler();

  if (!storage_init())
    Error_Handler();

  if (!controllers_init())
    Error_Handler();

  // Keep CAN diagnostics available even if calibration fails.
  (void)foc_calibrate(&motion.foc, &cal, &encoder, alignment_voltage, current_limit);

  platform_on_currents(foc_callback);
  if (!platform_monitor_currents())
    Error_Handler();

  if (!app_tasks_init(&encoder))
    Error_Handler();

  vTaskStartScheduler();
  Error_Handler(); // The scheduler returns only if it failed to start.
}

int main(void)
{
  app_start();
}
