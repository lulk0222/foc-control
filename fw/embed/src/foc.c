#include "foc.h"
#include "platform.h"

#define TWO_PI_F 6.283185307f

uint8_t foc_init(foc_t *f, motor_t *motor, float electrical_offset,
                 float kp, float ki, float kaw, float dt)
{
  if (!f || !motor || motor->running || !motor->pwm.init_drv ||
      !motor->pwm.write_pwm || !motor->pwm.stop_pwm || !motor->pole_pairs ||
      !isfinite(electrical_offset) || !isfinite(kp) || kp <= 0.0f ||
      !isfinite(ki) || ki <= 0.0f || !isfinite(dt) || dt <= 0.0f ||
      !isfinite(kaw) || kaw <= 0.0f || kaw * dt > 1.0f)
    return 0;

  *f = (foc_t){.mtr = motor, .electrical_offset = electrical_offset, .kaw_dt = kaw * dt};
  // Both axes share one voltage limit. Keep the requested PI outputs for anti-windup.
  PIDInit(&f->pid_d, kp, ki, 0.0f, -INFINITY, INFINITY, dt);
  PIDInit(&f->pid_q, kp, ki, 0.0f, -INFINITY, INFINITY, dt);
  return 1;
}

static float alignment_error(foc_calibrate_t *cal, calibration_status_t status)
{
  cal->status = status;
  return NAN;
}

static float align_rotor(motor_t *motor, encoder_t *encoder, dq_t *voltage,
                         float from, float to, float current_limit, foc_calibrate_t *cal)
{
  uint32_t start = platform_millis();
  uint32_t last_current = start;
  uint32_t step = 0;
  uint8_t reading = 0;
  angle_sample_t sample;
  while (1)
  {
    uint32_t now = platform_millis();
    uint32_t elapsed = now - start;
    abc_t currents;
    current_status_t status = platform_read_currents(&currents);
    if (status == CURRENT_OK)
    {
      if (!isfinite(currents.a) || !isfinite(currents.b) || !isfinite(currents.c))
        return alignment_error(cal, CAL_ADC_ERROR);
      float peak = fmaxf(fabsf(currents.a), fmaxf(fabsf(currents.b), fabsf(currents.c)));
      if (peak > cal->peak_current)
        cal->peak_current = peak;
      if (peak > current_limit)
        return alignment_error(cal, CAL_OVERCURRENT);
      last_current = now;
    }
    if (status == CURRENT_ERROR || now - last_current >= 2U)
      return alignment_error(cal, CAL_ADC_ERROR);
    if (elapsed >= MOVE_MS + SETTLE_MS + READ_MS)
      return alignment_error(cal, CAL_ENCODER_ERROR);

    if (step <= MOVE_MS && elapsed >= step)
    {
      float progress = fminf(1.0f, (float)elapsed / MOVE_MS);
      float angle = from + (to - from) * progress;
      dq_t command = *voltage;
      if (from == to)
        command.d *= progress;
      rotate_t rot = platform_sincos(angle);
      alpha_beta_t ab = inverse_park_transform(&command, rot);
      phase_duty_t duty = svpwm(&ab, motor_bus_voltage);
      if (!motor->pwm.write_pwm(duty, ALL_CHNL))
        return alignment_error(cal, CAL_PWM_ERROR);
      step = elapsed + 1;
    }
    if (elapsed < MOVE_MS + SETTLE_MS)
      continue;

    if (!reading && encoder->start(encoder->ctx) != ENC_OK)
      return alignment_error(cal, CAL_ENCODER_ERROR);
    reading = 1;
    encoder_status_t result = encoder->get(encoder->ctx, &sample);
    if (result == ENC_PENDING)
      continue;
    if (result == ENC_OK && isfinite(sample.angl_rad))
      return sample.angl_rad;
    return alignment_error(cal, CAL_ENCODER_ERROR);
  }
}

uint8_t foc_calibrate(foc_t *f, foc_calibrate_t *cal, encoder_t *encoder,
                      float alignment_voltage, float current_limit)
{
  if (!cal)
    return 0;
  *cal = (foc_calibrate_t){.status = CAL_INVALID, .delta = NAN};
  if (!f || !f->mtr || f->faulted || !encoder || !encoder->start || !encoder->get ||
      f->mtr->running || !f->mtr->pwm.start_pwm || !f->mtr->pwm.write_pwm ||
      !f->mtr->pwm.stop_pwm || !f->mtr->pole_pairs ||
      !isfinite(current_limit) || current_limit <= 0.0f ||
      !isfinite(alignment_voltage) || alignment_voltage <= 0.0f ||
      alignment_voltage > motor_bus_voltage / sqrtf(3.0f))
    return 0;

  motor_t *motor = f->mtr;
  dq_t voltage = {.d = alignment_voltage, .q = 0.0f};
  const float alignment_angle = TWO_PI_F / 4.0f;
  const float expected = alignment_angle / motor->pole_pairs;
  const float tolerance = 0.25f * expected;

  cal->status = CAL_PWM_ERROR;
  if (!motor->pwm.start_pwm())
    goto fault;
  float start_angle = align_rotor(motor, encoder, &voltage, 0.0f, 0.0f, current_limit, cal);
  if (!isfinite(start_angle))
    goto fault;

  float end_angle = align_rotor(motor, encoder, &voltage, 0.0f, alignment_angle, current_limit, cal);
  if (!isfinite(end_angle))
    goto fault;
  cal->delta = remainderf(end_angle - start_angle, TWO_PI_F);
  if (!isfinite(cal->delta) || fabsf(fabsf(cal->delta) - expected) > tolerance)
  {
    cal->status = CAL_TRAVEL_ERROR;
    goto fault;
  }

  float zero_angle = align_rotor(motor, encoder, &voltage, alignment_angle, 0.0f, current_limit, cal);
  if (!isfinite(zero_angle))
    goto fault;
  if (fabsf(remainderf(zero_angle - start_angle, TWO_PI_F)) > tolerance)
  {
    cal->status = CAL_RETURN_ERROR;
    goto fault;
  }

  // Restore neutral duty before the next PWM start.
  if (!motor->pwm.write_pwm((phase_duty_t){0.5f, 0.5f, 0.5f}, ALL_CHNL))
    goto fault;
  if (!motor->pwm.stop_pwm())
    return 0;
  cal->status = CAL_OK;
  cal->encoder_sign = cal->delta > 0.0f ? 1 : -1;
  cal->el_angle = remainderf(cal->encoder_sign * zero_angle * motor->pole_pairs, TWO_PI_F);
  f->electrical_offset = cal->el_angle;
  return 1;

fault:
  motor->pwm.stop_pwm();
  if (encoder->stop)
    encoder->stop(encoder->ctx);
  return 0;
}

uint8_t foc_pid_upd(pid_ctrl_h *pid, uint8_t cf, const pid_coef_t *pid_cf)
{
  if (!pid || !pid_cf || !cf || (cf & ~PID_GAIN_ALL) ||
      !isfinite(pid->T) || pid->T <= 0.0f)
    return 0;

  UpdatePIDCoef(pid, cf, pid_cf);
  return 1;
}

uint8_t foc_update(foc_t *f, float mechanical_angle, abc_t *currents, float v_bus)
{
  if (!f || !f->mtr || f->faulted || !f->mtr->running)
    return 0;

  motor_t *motor = f->mtr;
  const float angle = mechanical_angle * motor->pole_pairs - f->electrical_offset;
  if (!isfinite(angle) || !isfinite(v_bus) || v_bus <= 0.0f)
    goto fault;

  alpha_beta_t i_ab = clarke_transform(currents);
  if (!isfinite(i_ab.alpha) || !isfinite(i_ab.beta))
    goto fault;
  const rotate_t rot = platform_sincos(angle);
  f->current_measured = park_transform(&i_ab, rot);

  dq_t v = {
      .d = PIDUpdate(&f->pid_d, f->current_ref.d, f->current_measured.d),
      .q = PIDUpdate(&f->pid_q, f->current_ref.q, f->current_measured.q),
  };
  const float limit = v_bus / sqrtf(3.0f);
  const float magnitude = hypotf(v.d, v.q);
  if (!isfinite(magnitude))
    goto fault;
  if (magnitude > limit)
  {
    const float scale = limit / magnitude;
    v.d *= scale;
    v.q *= scale;
    f->pid_d.integral += f->kaw_dt * (v.d - f->pid_d.res);
    f->pid_q.integral += f->kaw_dt * (v.q - f->pid_q.res);

    // Bound the stored voltage even after a gain change or a bus voltage drop.
    const float integral = hypotf(f->pid_d.integral, f->pid_q.integral);
    if (!isfinite(integral))
      goto fault;
    if (integral > limit)
    {
      const float ratio = limit / integral;
      f->pid_d.integral *= ratio;
      f->pid_q.integral *= ratio;
    }
  }

  alpha_beta_t v_ab = inverse_park_transform(&v, rot);
  phase_duty_t duty = svpwm(&v_ab, v_bus);
  if (!isfinite(duty.a) || !isfinite(duty.b) || !isfinite(duty.c) ||
      !motor->pwm.write_pwm(duty, ALL_CHNL))
    goto fault;

  motor->pwm.duty = duty;
  motor->m_angle = mechanical_angle;
  motor->el_angle = angle;
  return 1;

fault:
  motor->pwm.stop_pwm();
  motor->running = 0;
  f->faulted = 1;
  return 0;
}
