#include "app_tasks.h"
#include "commands.h"
#include "platform.h"
#include "task.h"
#include <stdatomic.h>
#include <string.h>

QueueHandle_t cmd_can;
static QueueHandle_t mtr_can;
static QueueHandle_t tx_can;
static volatile uint32_t cnt_tx_full;
static volatile uint32_t cnt_error_tx;
static volatile uint32_t cnt_mtr_full;
static _Atomic float foc_angle = NAN;
static _Atomic uint32_t angle_ms;
static _Atomic uint32_t current_ms;
enum
{
  SAMPLE_TIMEOUT_MS = 3
};

_Static_assert(sizeof(abc_t) == 3 * sizeof(float), "CAN expects three consecutive floats");

static void led_task(void *arg)
{
  (void)arg;
  while (1)
  {
    led_toggle();
    vTaskDelay(pdMS_TO_TICKS(300));
  }
}

static bool save_active_mode(void)
{
  switch (motion.mode)
  {
  case MOTION_POSITION:
    return save_pid(&motion, PID_POSITION);
  case MOTION_VELOCITY:
    return save_pid(&motion, PID_VELOCITY);
  case MOTION_CURRENT:
    return save_pid(&motion, PID_CURRENT_D) && save_pid(&motion, PID_CURRENT_Q);
  default:
    return false;
  }
}

static size_t save_settings(const can_frame_t *frame, uint8_t *ret)
{
  if ((frame->len != 1 && frame->len != 2) || frame->data[0] != 1)
    return 0;

  ret[0] = CMD_SAVE;
  ret[1] = 1; // PWM active
  if (!motion.foc.mtr->running)
  {
    bool saved = frame->len == 2 ? save_pid(&motion, frame->data[1]) : save_active_mode();
    ret[1] = saved ? 0 : 2;
  }
  return 2;
}

static uint8_t app_can_request(const can_frame_t *frame, size_t *len, uint8_t *buff, size_t buf_len)
{
  *len = 0;
  if (!motion.foc.mtr || buf_len < SETTINGS_REPLY_SIZE)
    return 0;

  if (frame->id == (CMD_SAVE << 8))
  {
    *len = save_settings(frame, buff);
    return 1;
  }

  const bool running = motion.foc.mtr->running;
  if (frame->len != 1)
  {
    bool pid = frame->id == (CMD_PID << 8) && frame->len == 2 + sizeof(float);
    bool target = frame->id >= (CMD_VELOCITY << 8) && frame->id <= (CMD_CURRENT << 8) && frame->len == sizeof(float);
    if ((pid || (running && target)) && xQueueSend(mtr_can, frame, 0) != pdPASS)
      ++cnt_mtr_full;
    return 1;
  }

  if (frame->id != (CMD_PID << 8) && frame->data[0] != 0)
    return 0;

  switch (frame->id)
  {
  case CMD_ANGLE << 8:
  case CMD_VELOCITY << 8:
  {
    float value = frame->id == (CMD_ANGLE << 8) ? motion.abs_angle : motion.speed;
    if (motion.has_angle && isfinite(value))
    {
      memcpy(buff, &value, sizeof(value));
      *len = sizeof(value);
    }
    break;
  }
  case CMD_CURRENT << 8:
  {
    abc_t currents;
    if (platform_last_currents(&currents))
    {
      memcpy(buff, &currents, sizeof(currents));
      *len = sizeof(currents);
    }
    break;
  }
  case CMD_PID << 8:
    *len = can_read_settings(&motion, frame->data[0], running && cal.encoder_sign, buff);
    break;

  case CMD_CALIBRATION << 8:
  {
    uint16_t peak_ma = (uint16_t)fminf(cal.peak_current * 1000.0f + 0.5f, UINT16_MAX);
    buff[0] = cal.status;
    buff[1] = running;
    memcpy(buff + 2, &peak_ma, sizeof(peak_ma));
    memcpy(buff + 4, &cal.delta, sizeof(cal.delta));
    *len = 8;
    break;
  }
  }
  return 1;
}

static void can_tx_task(void *arg)
{
  (void)arg;
  uint8_t data[FDCAN_SIZE_MSG_TX];
  fdcan_start();
  while (1)
  {
    if (xQueueReceive(tx_can, data, portMAX_DELAY) == pdPASS && !fdcan_send(data))
      ++cnt_error_tx;
  }
}
// len size of type in buff
static void queue_tx(const uint8_t *data, size_t len)
{
  // Only can_task writes this queue. Reserve space for the whole reply.
  if (len > uxQueueSpacesAvailable(tx_can) * FDCAN_SIZE_MSG_TX)
  {
    ++cnt_tx_full;
    return;
  }

  for (size_t i = 0; i < len; i += FDCAN_SIZE_MSG_TX)
  {
    uint8_t frame[FDCAN_SIZE_MSG_TX] = {0};
    // how much data need to send
    size_t n = len - i;
    if (n > sizeof(frame))
    {
      n = sizeof(frame);
    }
    memcpy(frame, data + i, n);
    xQueueSend(tx_can, frame, 0);
  }
}

static void can_task(void *arg)
{
  (void)arg;
  can_frame_t cmd;
  while (1)
  {
    if (xQueueReceive(cmd_can, &cmd, portMAX_DELAY) != pdPASS)
      continue;

    if (cmd.len > sizeof(cmd.data))
      continue;

    size_t len;
    uint8_t data[SETTINGS_REPLY_SIZE];
    if (app_can_request(&cmd, &len, data, sizeof(data)) && len)
      queue_tx(data, len);
  }
}

void foc_callback(void)
{
  motor_t *m = motion.foc.mtr;
  abc_t currents;
  // Keep the CAN current sample up to date even when PWM is off.
  current_status_t status = platform_read_currents(&currents);
  const bool valid = status == CURRENT_OK && reconstruct_phase_a(&currents, 1.5f);
  if (!m || !m->running)
  {
    current_ms = valid ? platform_millis() : 0;
    return;
  }

  const float angle = foc_angle;
  if (!valid || cal.status != CAL_OK ||
      !cal.encoder_sign || motion.foc.faulted ||
      !isfinite(angle) || platform_millis() - angle_ms >= SAMPLE_TIMEOUT_MS)
  {
    m->pwm.stop_pwm();
    m->running = 0;
    motion.foc.faulted = 1;
    return;
  }

  foc_update(&motion.foc, angle, &currents, motor_bus_voltage);
}

static void update_encoder(encoder_t *encoder, uint32_t now)
{
  static uint32_t last_ms;
  if (encoder->start(encoder->ctx) != ENC_OK)
  {
    foc_angle = NAN;
    motion.has_angle = 0;
    return;
  }

  angle_sample_t sample;
  encoder_status_t status;
  do
  {
    // SPI wakes us after each frame. A lost IRQ must still let the driver time out.
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1));
    status = encoder->get(encoder->ctx, &sample);
  } while (status == ENC_PENDING);

  if (status != ENC_OK || !isfinite(sample.angl_rad))
  {
    foc_angle = NAN;
    motion.has_angle = 0;
    return;
  }

  // Publish the unfiltered angle before its timestamp for the ADC interrupt.
  foc_angle = cal.encoder_sign * sample.angl_rad;
  angle_ms = now;
  float dt = motion.has_angle ? (now - last_ms) * 0.001f : 0.001f;
  last_ms = now;
  float previous = motion.has_angle ? motion.previous_angle : NAN;
  float angle = motion_filter_angle(previous, sample.angl_rad, dt);
  if (!motion.foc.mtr->running)
  {
    motion_update_feedback(&motion, angle, dt);
    return;
  }

  motion.encoder_sign = cal.encoder_sign;
  if (!motion_update(&motion, angle))
  {
    // Let the ADC callback stop PWM instead of using the previous Iq.
    foc_angle = NAN;
    motion.has_angle = 0;
  }
}

static void motor_cmd_task(void *arg)
{
  (void)arg;
  can_frame_t frame;

  while (1)
  {
    if (xQueueReceive(mtr_can, &frame, portMAX_DELAY) == pdPASS)
      can_process_command(&motion, &frame);
  }
}

static bool startup_samples_ready(void)
{
  const uint32_t adc_ms = current_ms;
  const uint32_t now = platform_millis();
  return adc_ms && now - adc_ms < SAMPLE_TIMEOUT_MS &&
         motion.has_angle && isfinite(foc_angle) && now - angle_ms < SAMPLE_TIMEOUT_MS;
}

static void motor_start(void)
{
  motor_t *m = motion.foc.mtr;
  if (cal.status != CAL_OK || !cal.encoder_sign || motion.foc.faulted ||
      m->running || !startup_samples_ready())
    return;

  motion.foc.current_ref = (dq_t){0};
  // Require a new ADC sample during the driver's wake-up delay.
  current_ms = 0;
  if (!m->pwm.write_pwm((phase_duty_t){0.5f, 0.5f, 0.5f}, ALL_CHNL) ||
      !m->pwm.start_pwm() || !startup_samples_ready())
  {
    m->pwm.stop_pwm();
    motion.foc.faulted = 1;
    return;
  }
  m->running = 1;
}

static void encoder_task(void *arg)
{
  encoder_t *encoder = arg;
  vTaskDelay(pdMS_TO_TICKS(1));
  update_encoder(encoder, platform_millis());
  motor_start();

  // Refresh the angle immediately after the wake-up delay. Never auto-restart.
  while (1)
  {
    update_encoder(encoder, platform_millis());
    vTaskDelay(pdMS_TO_TICKS(1));
  }
}

uint8_t app_tasks_init(encoder_t *encoder)
{
  if (!encoder || !encoder->start || !encoder->get || !motion.foc.mtr)
    return 0;

  cmd_can = xQueueCreate(8, sizeof(can_frame_t));
  mtr_can = xQueueCreate(4, sizeof(can_frame_t));
  tx_can = xQueueCreate(16, FDCAN_SIZE_MSG_TX);
  if (!cmd_can || !mtr_can || !tx_can)
    return 0;
  if (xTaskCreate(motor_cmd_task, "motor_cmd", 192, NULL, MOTOR_PRIOR, NULL) != pdPASS)
    return 0;
  if (xTaskCreate(can_tx_task, "can_tx", 128, NULL, CAN_PRIOR, NULL) != pdPASS)
    return 0;
  if (xTaskCreate(can_task, "can", 384, NULL, CAN_PRIOR, NULL) != pdPASS)
    return 0;
  if (xTaskCreate(encoder_task, "encoder", 256, encoder, ENC_PRIOR, NULL) != pdPASS)
    return 0;
  return xTaskCreate(led_task, "led", 128, NULL, LED_PRIOR, NULL) == pdPASS;
}
