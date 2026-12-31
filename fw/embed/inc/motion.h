#pragma once
#include "foc.h"

typedef enum
{
  MOTION_CURRENT,
  MOTION_VELOCITY,
  MOTION_POSITION
} motion_mode_t;

typedef struct
{
  foc_t foc;
  pid_ctrl_h position;
  pid_ctrl_h velocity;
  motion_mode_t mode;
  float target;          // A, rad/s or absolute position in rad, according to mode.
  float torque_constant; // Nm/A. Zero disables torque commands.
  float previous_angle;
  float abs_angle; // Multi-turn mechanical angle, rad.
  float speed;
  int32_t round; // Signed zero crossings since the first valid angle.
  int8_t sign;   // Direction of the last step, independent of encoder_sign.
  int8_t encoder_sign; // Calibrated polarity of encoder coordinates relative to Iq.
  uint8_t has_angle;
  uint8_t torque_command; // A torque command and a direct Iq command share MOTION_CURRENT.
} motion_t;

// Single-turn encoder angle in radians, before applying encoder_sign. Use NAN on reset.
float motion_filter_angle(float previous, float angle, float dt);

// Update angle and speed without running the PI controllers.
uint8_t motion_update_feedback(motion_t *m, float angle, float dt);

// Call at the period configured for both outer PI controllers.
uint8_t motion_update(motion_t *m, float angle);
