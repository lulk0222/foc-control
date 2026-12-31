#include "commands.h"
#include "config.h"
#include "storage.h"
#include <string.h>

_Static_assert(sizeof(float) == 4, "CAN uses little-endian float32");

static pid_entry_t controller(motion_t *m, uint8_t loop)
{
  if (!m)
    return (pid_entry_t){0};

  switch (loop)
  {
  case PID_CURRENT_D:
    return (pid_entry_t){&m->foc.pid_d, "current_d"};
  case PID_CURRENT_Q:
    return (pid_entry_t){&m->foc.pid_q, "current_q"};
  case PID_VELOCITY:
    return (pid_entry_t){&m->velocity, "velocity"};
  case PID_POSITION:
    return (pid_entry_t){&m->position, "position"};
  default:
    return (pid_entry_t){0};
  }
}

bool save_pid(motion_t *m, uint8_t loop)
{
  pid_entry_t entry = controller(m, loop);
  return entry.pid && storage_write(entry.key, &entry.pid->cf, sizeof(entry.pid->cf));
}

bool load_pid(motion_t *m, uint8_t loop)
{
  pid_entry_t entry = controller(m, loop);
  pid_coef_t coef;
  if (!entry.pid || !storage_read(entry.key, &coef, sizeof(coef)))
    return false;

  if (!isfinite(coef.kp) || !isfinite(coef.ki) || !isfinite(coef.kd) ||
      coef.kp < 0.0f || coef.ki < 0.0f || coef.kd < 0.0f)
    return false;
  if ((loop == PID_VELOCITY || loop == PID_POSITION) && coef.kd != 0.0f)
    return false;

  return foc_pid_upd(entry.pid, PID_GAIN_ALL, &coef) && isfinite(entry.pid->kd_dt);
}

bool load_std_val_config(motion_t *m, uint8_t loop)
{
  static const pid_coef_t defaults[PID_COUNT] = {
      [PID_CURRENT_D] = {PID_CURRENT_KP, PID_CURRENT_KI, PID_CURRENT_KD},
      [PID_CURRENT_Q] = {PID_CURRENT_KP, PID_CURRENT_KI, PID_CURRENT_KD},
      [PID_VELOCITY] = {PID_VELOCITY_KP, PID_VELOCITY_KI, 0.0f},
      [PID_POSITION] = {PID_POSITION_KP, PID_POSITION_KI, 0.0f},
  };
  pid_ctrl_h *pid = controller(m, loop).pid;
  return pid && foc_pid_upd(pid, PID_GAIN_ALL, &defaults[loop]);
}

size_t can_read_settings(motion_t *m, uint8_t index, uint8_t running, uint8_t reply[SETTINGS_REPLY_SIZE])
{
  if (!m || !reply)
    return 0;
  reply[0] = CMD_PID;
  reply[1] = index;
  reply[2] = 0;
  reply[3] = 0;
  if (index == READ_TARGETS)
  {
    uint8_t command = m->torque_command ? CMD_TORQUE : CMD_CURRENT;
    if (m->mode == MOTION_POSITION)
      command = CMD_ANGLE;
    else if (m->mode == MOTION_VELOCITY)
      command = CMD_VELOCITY;

    reply[2] = command;
    reply[3] = running;
    const float values[] = {m->target, m->position.res, m->foc.current_ref.d,
                            m->foc.current_ref.q, m->torque_constant};
    memcpy(reply + 4, values, sizeof(values));
    return 4 + sizeof(values);
  }
  pid_ctrl_h *pid = controller(m, index).pid;
  if (!pid)
    return 0;
  const float gains[] = {pid->cf.kp, pid->cf.ki, pid->cf.kd};
  memcpy(reply + 4, gains, sizeof(gains));
  return 4 + sizeof(gains);
}

static uint8_t set_gain(motion_t *m, uint8_t loop, uint8_t mask, float value)
{
  pid_ctrl_h *pid = controller(m, loop).pid;
  if (!pid || value < 0.0f)
    return 0;

  pid_coef_t coef = {0};
  switch (mask)
  {
  case PID_GAIN_KP:
    coef.kp = value;
    break;
  case PID_GAIN_KI:
    coef.ki = value;
    break;
  case PID_GAIN_KD:
    if (loop == PID_POSITION || loop == PID_VELOCITY)
      return 0; // Outer loops are PI only.
    coef.kd = value;
    break;
  default:
    return 0;
  }
  return foc_pid_upd(pid, mask, &coef);
}

uint8_t can_process_command(motion_t *m, const can_frame_t *frame)
{
  if (!m || !frame)
    return 0;
  const uint8_t offset = frame->id == (CMD_PID << 8) ? 2 : 0;
  if (frame->len != offset + sizeof(float))
    return 0;
  float value;
  memcpy(&value, frame->data + offset, sizeof(value));
  if (!isfinite(value))
    return 0;

  motion_mode_t mode;
  switch (frame->id)
  {
  case CMD_PID << 8:
    return set_gain(m, frame->data[0], frame->data[1], value);
  case CMD_ANGLE << 8:
    if (fabsf(value) > 6.283185307f)
      return 0;
    mode = MOTION_POSITION;
    break;
  case CMD_VELOCITY << 8:
    if (fabsf(value) > m->position.max)
      return 0;
    mode = MOTION_VELOCITY;
    break;
  case CMD_TORQUE << 8:
    if (!isfinite(m->torque_constant) || m->torque_constant <= 0.0f)
      return 0;
    value /= m->torque_constant;
    // Fall through
  case CMD_CURRENT << 8:
    if (fabsf(value) > m->velocity.max)
      return 0;
    mode = MOTION_CURRENT;
    break;
  default:
    return 0;
  }

  if (m->mode != mode)
  {
    m->position.integral = m->position.preverror = 0.0f;
    m->velocity.integral = m->velocity.preverror = 0.0f;
    m->mode = mode;
  }
  m->target = value;
  m->torque_command = frame->id == (CMD_TORQUE << 8);
  return 1;
}
