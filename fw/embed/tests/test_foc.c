// cc -std=c11 -Iinc tests/test_foc.c src/foc.c src/control.c src/pid.c -lm -o /tmp/test_foc && /tmp/test_foc
#include "foc.h"
#include "platform.h"
#include <assert.h>

static int writes, stops, fail_write;
static int rotations;
const float motor_bus_voltage = 24;
static uint32_t now;
static float angles[3], phase_current;
static unsigned reads;
static int pending;

uint32_t platform_millis(void) { return now++; }

current_status_t platform_read_currents(abc_t *currents)
{
  *currents = (abc_t){phase_current, 0, -phase_current};
  return CURRENT_OK;
}

static int first_step;
static uint8_t start_pwm(void)
{
  first_step = 1;
  return 1;
}

static encoder_status_t start_angle(void *ctx)
{
  (void)ctx;
  pending = 1;
  return ENC_OK;
}

static encoder_status_t get_angle(void *ctx, angle_sample_t *sample)
{
  (void)ctx;
  if (pending)
  {
    pending = 0;
    return ENC_PENDING;
  }
  assert(reads < 3);
  sample->angl_rad = angles[reads++];
  return isfinite(sample->angl_rad) ? ENC_OK : ENC_DATA_ERROR;
}

rotate_t platform_sincos(float angle)
{
  ++rotations;
  return (rotate_t){cosf(angle), sinf(angle)};
}

static uint8_t write_pwm(phase_duty_t duty, channels_name channel)
{
  assert(channel == ALL_CHNL);
  assert(duty.a >= 0 && duty.a <= 1);
  assert(duty.b >= 0 && duty.b <= 1);
  assert(duty.c >= 0 && duty.c <= 1);
  if (first_step)
  {
    assert(fabsf(duty.a - duty.b) < 0.001f);
    first_step = 0;
  }
  ++writes;
  return !fail_write;
}

static uint8_t stop_pwm(void)
{
  ++stops;
  return 1;
}

int main(void)
{
  abc_t measured = {0.474f, -0.107f, -0.109f};
  assert(reconstruct_phase_a(&measured, 0.5f));
  assert(fabsf(measured.a - 0.216f) < 1e-6f);
  assert(measured.b == -0.107f && measured.c == -0.109f);
  assert(isfinite(clarke_transform(&measured).alpha));
  assert(!reconstruct_phase_a(&(abc_t){0.502f, -0.107f, -0.109f}, 0.5f));
  assert(!reconstruct_phase_a(&(abc_t){0, -0.6f, 0.3f}, 0.5f));
  assert(!reconstruct_phase_a(&(abc_t){0, -0.3f, 0.6f}, 0.5f));
  assert(!reconstruct_phase_a(&(abc_t){0, 0.3f, 0.3f}, 0.5f));
  assert(!reconstruct_phase_a(&(abc_t){NAN, 0, 0}, 0.5f));

  motor_t motor = {.pwm = {.init_drv = 1, .write_pwm = write_pwm, .stop_pwm = stop_pwm}};
  foc_t f = {0};
  abc_t zero = {0};
  const float dt = 1.0f / 20000.0f;
  assert(!foc_init(&f, &motor, 0, 1, 100, 1000, dt));
  motor.pole_pairs = 2;
  assert(foc_init(&f, &motor, 0.5f, 1, 100, 1000, dt));
  assert(!foc_update(&f, 0, &zero, 24) && !writes);
  motor.running = 1;

  abc_t currents = {1, -0.5f, -0.5f};
  f.current_ref.d = 1;
  assert(foc_update(&f, 0.25f, &currents, 24));
  assert(motor.el_angle == 0 && f.current_measured.d == 1 && f.current_measured.q == 0);
  assert(motor.pwm.duty.a == 0.5f && motor.pwm.duty.b == 0.5f && motor.pwm.duty.c == 0.5f);

  f.current_ref = (dq_t){12, 16};
  assert(foc_update(&f, 0.25f, &zero, 24));
  const float limit = 24.0f / sqrtf(3.0f);
  phase_duty_t duty = motor.pwm.duty;
  float alpha = 8.0f * (2 * duty.a - duty.b - duty.c);
  float beta = 24.0f * (duty.b - duty.c) / sqrtf(3.0f);
  assert(fabsf(alpha - 0.6f * limit) < 1e-5f && fabsf(beta - 0.8f * limit) < 1e-5f);
  assert(f.pid_d.integral < 0 && f.pid_q.integral < 0);
  for (int i = 0; i < 1000; ++i)
    assert(foc_update(&f, 0.01f * i, &zero, 24));
  assert(rotations == 1002);
  assert(fabsf(f.pid_d.integral) < 10 && fabsf(f.pid_q.integral) < 10);

  currents.c = 1;
  assert(!foc_update(&f, 0, &currents, 24));
  assert(!motor.running && stops == 1 && writes == 1002);
  assert(f.mtr == &motor && f.faulted);
  motor.running = 1;
  assert(!foc_update(&f, 0, &zero, 24) && writes == 1002);
  motor.running = 0;
  assert(foc_init(&f, &motor, 0, 1, 100, 1000, dt));
  assert(!f.faulted);
  assert(f.pid_d.integral == 0 && f.pid_q.integral == 0);
  motor.running = 1;
  fail_write = 1;
  assert(!foc_update(&f, 0, &zero, 24) && stops == 2);
  assert(foc_init(&f, &motor, 0, 1, 100, 1000, dt));
  motor.running = 1;
  assert(!foc_update(&f, 0, &zero, 0) && stops == 3 && writes == 1003);

  // Replay the stored integrals from the stopped motor, then reverse the error.
  fail_write = 0;
  assert(foc_init(&f, &motor, 0, 0.8f, 1700, 1700 / 0.8f, dt));
  motor.running = 1;
  f.pid_d.integral = -1020.09f;
  f.pid_q.integral = 337.44f;
  f.current_ref = (dq_t){-0.3f, 0.1f};
  for (int i = 0; i < 20000; ++i)
  {
    assert(foc_update(&f, 0, &zero, 24));
    assert(hypotf(f.pid_d.integral, f.pid_q.integral) <= limit + 1e-5f);
  }
  assert(f.pid_d.res < 0 && f.pid_q.res > 0);
  f.current_ref = (dq_t){0.3f, -0.1f};
  for (int i = 0; i < 600; ++i)
    assert(foc_update(&f, 0, &zero, 24));
  assert(f.pid_d.res > 0 && f.pid_q.res < 0);
  assert(hypotf(f.pid_d.res, f.pid_q.res) < limit);
  motor.running = 0;

  pid_ctrl_h pid = {0};
  PIDInit(&pid, 1, 100, 0, -1, 1, dt);
  assert(PIDUpdate(&pid, 2, 0) == 1 && pid.integral == 0);
  assert(PIDUpdate(&pid, -2, 0) == -1 && pid.integral == 0);
  assert(PIDUpdate(&pid, -2, 0) == -1 && pid.integral == 0);

  const pid_coef_t coef = {.kp = 3, .ki = 200, .kd = 0.5f};
  pid.integral = 0.25f;
  assert(!foc_pid_upd(&pid, 0, &coef));
  assert(!foc_pid_upd(&pid, PID_GAIN_KP | 8U, &coef));
  assert(foc_pid_upd(&pid, PID_GAIN_KD, &coef));
  assert(pid.cf.kp == 1 && pid.cf.ki == 100 && pid.ki_dt == 50 * dt);
  assert(pid.cf.kd == 0.5f && pid.kd_dt == 1 / dt);
  const pid_coef_t pi = {.kp = 2, .ki = 50};
  assert(foc_pid_upd(&pid, PID_GAIN_KP | PID_GAIN_KI, &pi));
  assert(pid.cf.kp == 2 && pid.cf.ki == 50 && pid.ki_dt == 25 * dt);
  assert(pid.cf.kd == 0.5f && pid.kd_dt == 1 / dt && pid.integral == 0.25f);

  motor.pwm.start_pwm = start_pwm;
  motor.pole_pairs = 14;
  fail_write = 0;
  encoder_t encoder = {.start = start_angle, .get = get_angle};
  foc_calibrate_t cal;
  assert(foc_init(&f, &motor, 0, 1, 100, 1000, dt));
  const float turn = 6.283185307f;
  const float step = turn / 4 / motor.pole_pairs;
  for (int sign = -1; sign <= 1; sign += 2)
  {
    reads = 0;
    angles[0] = sign < 0 ? 0.05f : turn - 0.05f;
    angles[1] = fmodf(angles[0] + sign * step + turn, turn);
    angles[2] = angles[0] + 0.001f;
    assert(foc_calibrate(&f, &cal, &encoder, 1, 0.1f));
    assert(reads == 3 && cal.encoder_sign == sign && !motor.running);
    assert(cal.status == CAL_OK && fabsf(cal.delta - sign * step) < 1e-5f);
    assert(cal.el_angle == f.electrical_offset);
    assert(fabsf(remainderf(sign * angles[2] * 14 - cal.el_angle, turn)) < 1e-5f);
  }
  const float saved = f.electrical_offset;
  const int before = stops;
  angles[0] = 0;
  const float bad_angles[] = {0, 2 * step, NAN};
  for (unsigned i = 0; i < 3; ++i)
  {
    reads = 0;
    angles[1] = bad_angles[i];
    assert(!foc_calibrate(&f, &cal, &encoder, 1, 0.1f));
    if (isfinite(angles[1]))
      assert(cal.status == CAL_TRAVEL_ERROR && cal.delta == angles[1]);
    else
      assert(cal.status == CAL_ENCODER_ERROR && isnan(cal.delta));
  }
  reads = 0;
  angles[1] = step;
  angles[2] = step;
  assert(!foc_calibrate(&f, &cal, &encoder, 1, 0.1f));
  assert(cal.status == CAL_RETURN_ERROR && cal.delta == step);
  phase_current = 0.2f;
  assert(!foc_calibrate(&f, &cal, &encoder, 1, 0.1f));
  assert(cal.status == CAL_OVERCURRENT && cal.peak_current == 0.2f && isnan(cal.delta));
  assert(stops == before + 5 && f.electrical_offset == saved);
  phase_current = NAN;
  assert(!foc_calibrate(&f, &cal, &encoder, 0.3f, 0.5f));
  assert(cal.status == CAL_ADC_ERROR && cal.peak_current == 0);
  phase_current = -0.5f;
  fail_write = 1;
  assert(!foc_calibrate(&f, &cal, &encoder, 0.3f, 0.5f));
  assert(cal.status == CAL_PWM_ERROR && cal.peak_current == 0.5f);
  assert(stops == before + 7 && !motor.running);
}
