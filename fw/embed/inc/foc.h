#pragma once
#include "control.h"
#include "encoder.h"
#include "motor.h"
#include "pid.h"

enum
{
  MOVE_MS = 250,
  SETTLE_MS = 250,
  READ_MS = 10
};

// Values are also reported by CMD_CALIBRATION.
typedef enum
{
  CAL_NOT_RUN = 0,
  CAL_OK = 1,
  CAL_INVALID = 2,
  CAL_PWM_ERROR = 3,
  CAL_ADC_ERROR = 4,
  CAL_OVERCURRENT = 5,
  CAL_ENCODER_ERROR = 6,
  CAL_TRAVEL_ERROR = 7,
  CAL_RETURN_ERROR = 8
} calibration_status_t;

typedef struct
{
  int8_t encoder_sign;
  float el_angle;
  calibration_status_t status;
  float delta;        // Signed mechanical travel in rad, NAN until both readings succeed.
  float peak_current; // Largest absolute phase current in A.
} foc_calibrate_t;

typedef struct
{
  motor_t *mtr;
  pid_ctrl_h pid_d;
  pid_ctrl_h pid_q;
  dq_t current_ref;
  dq_t current_measured;
  float electrical_offset;
  float kaw_dt;
  uint8_t faulted;
} foc_t;

// Call after motor_init and setting pole_pairs, before starting PWM.
// Offset in electrical radians, kp in V/A, ki in V/(A*s), kaw in 1/s, dt in seconds.
// Use positive gains and 0 < kaw * dt <= 1 to correct at most the saturation error per step.
uint8_t foc_init(foc_t *f, motor_t *motor, float electrical_offset,
                 float kp, float ki, float kaw, float dt);

// Blocking startup calibration after foc_init, before registering the ADC callback.
uint8_t foc_calibrate(foc_t *f, foc_calibrate_t *cal, encoder_t *encoder,
                      float alignment_voltage, float current_limit);

uint8_t foc_pid_upd(pid_ctrl_h *pid, uint8_t cf, const pid_coef_t *pid_cf);

// One call per PWM period with fresh currents and a signed mechanical angle (rad).
// A fault stops PWM and requires reinitialization.
uint8_t foc_update(foc_t *f, float mechanical_angle, abc_t *currents, float v_bus);
