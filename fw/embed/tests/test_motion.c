// cc -std=c11 -Iinc -I../config tests/test_motion.c src/{motion,commands,foc,pid,control}.c -lm -o build/test_motion
#include "commands.h"
#include "config.h"
#include "platform.h"
#include "storage.h"
#include <assert.h>
#include <string.h>

const float motor_bus_voltage = 24;
uint32_t platform_millis(void) { return 0; }
current_status_t platform_read_currents(abc_t *currents)
{
  (void)currents;
  return CURRENT_ERROR;
}

rotate_t platform_sincos(float angle)
{
  return (rotate_t){cosf(angle), sinf(angle)};
}

static motion_t m;

static const char *saved_key;
static const void *saved_data;

bool storage_read(const char *key, void *data, size_t size)
{
  assert(size == sizeof(pid_coef_t));
  if (!saved_key || strcmp(saved_key, key))
    return false;
  memcpy(data, saved_data, size);
  return true;
}

bool storage_write(const char *key, const void *data, size_t size)
{
  assert(size == sizeof(pid_coef_t));
  saved_key = key;
  saved_data = data;
  return true;
}

static uint8_t command(uint8_t cmd, float value)
{
  can_frame_t frame = {.id = cmd << 8, .len = 4};
  memcpy(frame.data, &value, sizeof(value));
  return can_process_command(&m, &frame);
}

int main(void)
{
  assert(CMD_VELOCITY == 1 && CMD_ANGLE == 2 && CMD_TORQUE == 3 && CMD_CURRENT == 4);
  assert(CMD_SAVE == 5 && CMD_PID == 6 && CMD_CALIBRATION == 7);
  assert(!save_pid(NULL, PID_POSITION) && !save_pid(&m, 99) && !saved_key);

  const float turn = 6.283185307f;
  assert(motion_filter_angle(NAN, 4.0f, 0.001f) == 4.0f);
  assert(fabsf(motion_filter_angle(1.0f, 1.003f, 0.001f) - 1.001f) < 1e-6f);
  assert(fabsf(motion_filter_angle(turn - 0.001f, 0.003f, 0.002f) - 0.001f) < 1e-6f);
  assert(fabsf(motion_filter_angle(0.001f, turn - 0.003f, 0.002f) - (turn - 0.001f)) < 1e-6f);

  PIDInit(&m.position, 2, 0, 0, -3, 3, 0.001f);
  PIDInit(&m.velocity, 0.5f, 0, 0, -1, 1, 0.001f);
  PIDInit(&m.foc.pid_q, 1, 0, 0, -24, 24, 0.00005f);
  can_frame_t gain = {.id = 0x600, .len = 6, .data = {1, 1, 0, 0, 0x40, 0x40}};
  assert(can_process_command(&m, &gain) && m.foc.pid_q.cf.kp == 3);
  uint8_t reply[SETTINGS_REPLY_SIZE];
  float data[5];
  assert(can_read_settings(&m, PID_CURRENT_Q, 1, reply) == 16);
  assert(!memcmp(reply, (uint8_t[]){CMD_PID, PID_CURRENT_Q, 0, 0}, 4));
  memcpy(data, reply + 4, 12);
  assert(data[0] == 3 && data[1] == 0 && data[2] == 0);
  assert(!can_read_settings(&m, 4, 1, reply));
  gain.data[0] = PID_POSITION;
  gain.data[1] = PID_GAIN_KI;
  assert(can_process_command(&m, &gain) && m.position.ki_dt == 0.0015f);
  gain.data[1] = PID_GAIN_KD;
  assert(!can_process_command(&m, &gain));
  gain.data[1] = PID_GAIN_ALL;
  assert(!can_process_command(&m, &gain));
  gain.len = 4;
  assert(!can_process_command(&m, &gain));

  assert(command(CMD_ANGLE, 0.1f));
  assert(save_pid(&m, PID_POSITION) && !strcmp(saved_key, "position") && saved_data == &m.position.cf);
  assert(save_pid(&m, PID_VELOCITY) && !strcmp(saved_key, "velocity") && saved_data == &m.velocity.cf);
  assert(save_pid(&m, PID_CURRENT_D) && !strcmp(saved_key, "current_d") && saved_data == &m.foc.pid_d.cf);
  assert(save_pid(&m, PID_CURRENT_Q) && !strcmp(saved_key, "current_q") && saved_data == &m.foc.pid_q.cf);
  assert(m.mode == MOTION_POSITION && m.target == 0.1f);

  motion_t boot = {0};
  boot.foc.pid_d.T = boot.foc.pid_q.T = 0.00005f;
  boot.velocity.T = boot.position.T = 0.001f;
  pid_coef_t saved = {3, 100, 0.001f};
  saved_data = &saved;
  for (uint8_t i = 0; i < PID_COUNT; i++)
    if (!load_pid(&boot, i))
      assert(load_std_val_config(&boot, i));
  assert(boot.foc.pid_q.cf.kp == 3 && fabsf(boot.foc.pid_q.ki_dt - 0.0025f) < 1e-6f);
  assert(fabsf(boot.foc.pid_q.kd_dt - 40) < 1e-4f);
  assert(boot.foc.pid_d.cf.kp == PID_CURRENT_KP && boot.foc.pid_d.cf.ki == PID_CURRENT_KI);
  assert(boot.position.cf.kp == PID_POSITION_KP && boot.velocity.cf.ki == PID_VELOCITY_KI);
  saved_key = "position";
  assert(!load_pid(&boot, PID_POSITION)); // Outer loops reject Kd.
  saved = (pid_coef_t){NAN, 1, 0};
  assert(!load_pid(&boot, PID_POSITION) && boot.position.cf.kp == PID_POSITION_KP);
  assert(!load_pid(&boot, PID_COUNT) && !load_std_val_config(&boot, PID_COUNT));
  assert(motion_update(&m, 6.2821853f));
  assert(m.speed == 0.0f && m.round == 0 && m.sign == 0);
  assert(motion_update(&m, 0));
  assert(m.round == 1 && m.sign == 1);
  assert(fabsf(m.speed - 1.0f / 13.0f) < 0.001f);
  assert(m.position.error == 0.1f - turn);
  assert(m.foc.current_ref.q == -1.0f);
  assert(can_read_settings(&m, READ_TARGETS, 1, reply) == 24);
  assert(!memcmp(reply, (uint8_t[]){CMD_PID, READ_TARGETS, CMD_ANGLE, 1}, 4));
  memcpy(data, reply + 4, sizeof(data));
  assert(data[0] == 0.1f && data[1] == m.position.res);
  assert(data[2] == 0 && data[3] == m.foc.current_ref.q);
  assert(motion_update(&m, 6.2821853f));
  assert(m.round == 0 && m.sign == -1);
  assert(m.speed < 0.0f && fabsf(m.speed) < 0.01f);
  for (int i = 0; i < 50; ++i)
    assert(motion_update(&m, 6.2821853f));
  assert(fabsf(m.speed) < 0.001f);
  assert(m.round == 0 && m.sign == 0);
  assert(m.position.error == 0.1f - m.abs_angle && m.foc.current_ref.q == -1.0f);

  assert(command(CMD_VELOCITY, -3) && m.position.integral == 0);
  assert(motion_update(&m, 6.2821853f) && m.foc.current_ref.q == -1);
  assert(!command(CMD_VELOCITY, 4) && !command(CMD_ANGLE, NAN));
  assert(!command(CMD_CURRENT, 2) && !command(CMD_TORQUE, 0.05f));
  assert(m.mode == MOTION_VELOCITY && m.target == -3);
  m.torque_constant = 0.2f;
  assert(command(CMD_TORQUE, 0.05f));
  assert(motion_update(&m, 0) && m.foc.current_ref.q == 0.25f);
  assert(can_read_settings(&m, READ_TARGETS, 1, reply) == 24 && reply[2] == CMD_TORQUE);
  memcpy(data, reply + 4, sizeof(data));
  assert(data[0] == 0.25f && data[4] == 0.2f);
  assert(command(CMD_CURRENT, -0.5f));
  assert(motion_update(&m, 0) && m.foc.current_ref.q == -0.5f);
  assert(can_read_settings(&m, READ_TARGETS, 0, reply) == 24);
  assert(reply[2] == CMD_CURRENT && reply[3] == 0);
  assert(!can_process_command(&m, &(can_frame_t){.id = 0x200, .len = 1}));
  assert(m.mode == MOTION_CURRENT && m.target == -0.5f);

  m.has_angle = 0;
  assert(motion_update(&m, 0.0f));
  assert(motion_update(&m, turn - 0.001f) && m.round == -1 && m.sign == -1);
  m.has_angle = 0;
  assert(motion_update(&m, 2.0f) && m.speed == 0.0f);
  assert(m.round == 0 && m.sign == 0);
  assert(motion_update(&m, 2.0f + turn / 2) && m.round == 0 && m.sign == 0);
  assert(motion_update(&m, 2.0f) && m.round == 0 && m.sign == 0 && m.speed == 0.0f);
  for (int i = 1; i <= 100; ++i)
    assert(motion_update(&m, 2.0f + 0.001f * i));
  assert(fabsf(m.speed - 1.0f) < 0.001f);

  PIDInit(&m.velocity, 0.02f, 0.01f, 0, -0.18f, 0.18f, 0.001f);
  m.torque_constant = 0.25f;
  assert(command(CMD_ANGLE, 2.1f) && !command(CMD_TORQUE, 0.046f));
  assert(m.mode == MOTION_POSITION && m.target == 2.1f);
  for (int sign = -1; sign <= 1; sign += 2)
  {
    assert(command(CMD_CURRENT, sign * 0.18f) && !command(CMD_CURRENT, sign * 0.181f));
    assert(motion_update(&m, 2.1f) && m.foc.current_ref.q == sign * 0.18f);
    assert(command(CMD_TORQUE, -sign * 0.045f) && !command(CMD_TORQUE, -sign * 0.046f));
    assert(motion_update(&m, 2.1f) && m.foc.current_ref.q == -sign * 0.18f);
  }

  // With negative encoder polarity the input angles run from 0 to -2π.
  m.has_angle = 0;
  assert(motion_update(&m, 0.0f));
  assert(motion_update(&m, -turn + 0.001f) && m.round == 1 && m.sign == 1);
  assert(motion_update(&m, 0.0f) && m.round == 0 && m.sign == -1);
  m.round = INT32_MAX;
  assert(motion_update(&m, -turn + 0.001f) && m.round == INT32_MAX && m.sign == 1);
  m.round = INT32_MIN;
  assert(motion_update(&m, 0.0f) && m.round == INT32_MIN && m.sign == -1);

  // A full turn changes the position error even at the same encoder reading.
  for (int sign = -1; sign <= 1; sign += 2)
  {
    m.has_angle = 0;
    assert(command(CMD_ANGLE, sign * 5.0f));
    assert(motion_update(&m, 0) && motion_update(&m, 0));
    assert(m.position.error == sign * 5.0f && sign * m.foc.current_ref.q > 0);
    m.round = sign * 2;
    assert(command(CMD_ANGLE, 0));
    assert(motion_update(&m, 0));
    assert(m.position.error == -sign * 2 * turn && sign * m.foc.current_ref.q < 0);
  }
}
