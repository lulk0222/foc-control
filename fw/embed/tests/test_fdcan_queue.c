// After CMake configure, run from embed with GCC and the includes from flags.make.
// cc -O2 -ffunction-sections -Wl,--gc-sections -DSTM32G431xx $(sed -n 's/^C_INCLUDES = //p' build/CMakeFiles/luz.elf.dir/flags.make) tests/test_fdcan_queue.c src/commands.c src/motion.c src/foc.c src/control.c src/pid.c -lm -o build/test_fdcan_queue
#include "fdcan_hw.h"
#include "app_tasks.h"
#include "storage.h"
#include <assert.h>

static can_frame_t received[2];
static unsigned count, yields, next;
static BaseType_t wake;

static BaseType_t enqueue(QueueHandle_t queue, const can_frame_t *frame, BaseType_t *woken)
{
  assert(queue == cmd_can);
  if (count == 2)
    return errQUEUE_FULL;
  if (!count)
    *woken = pdTRUE;
  received[count++] = *frame;
  return pdPASS;
}

#undef xQueueSendFromISR
#undef portYIELD_FROM_ISR
#define xQueueSendFromISR enqueue
#define portYIELD_FROM_ISR(woken) (++yields, wake = (woken))
#include "../platform/stm32g4/src/fdcan.c"
#include "../src/app_tasks.c"

static uint8_t frames[3][8];
static unsigned queued, sent, waits, room;
static can_frame_t command;
motion_t motion;
foc_calibrate_t cal;

bool storage_write(const char *key, const void *value, size_t size)
{
  return !strcmp(key, "current_q") && value == &motion.foc.pid_q.cf && size == sizeof(pid_coef_t);
}

uint8_t platform_last_currents(abc_t *currents)
{
  *currents = (abc_t){1, 2, -3};
  return 1;
}

const float motor_bus_voltage = 24;
static uint32_t now_ms;
static unsigned samples, writes, stops;
static abc_t measured;

uint32_t platform_millis(void) { return now_ms; }
rotate_t platform_sincos(float angle) { return (rotate_t){cosf(angle), sinf(angle)}; }

current_status_t platform_read_currents(abc_t *currents)
{
  ++samples;
  *currents = measured;
  return CURRENT_OK;
}

static uint8_t write_pwm(phase_duty_t duty, channels_name channel)
{
  assert(channel == ALL_CHNL && isfinite(duty.a));
  ++writes;
  return 1;
}

static uint8_t stop_pwm(void)
{
  ++stops;
  return 1;
}

static unsigned starts;
static bool adc_during_start = true;
static uint8_t start_pwm(void)
{
  assert(!motion.foc.mtr->running && motion.has_angle && isfinite(foc_angle));
  ++starts;
  now_ms += 2; // The HAL wake-up delay spans two ticks.
  if (adc_during_start)
    foc_callback();
  return 1;
}

static encoder_status_t start_sample(void *ctx)
{
  (void)ctx;
  return ENC_OK;
}

static unsigned encoder_waits;
static bool encoder_error;
static encoder_status_t read_sample(void *ctx, angle_sample_t *sample)
{
  if (encoder_waits % 2)
    return ENC_PENDING;
  if (encoder_error)
    return ENC_IO_ERROR;
  sample->angl_rad = *(float *)ctx;
  return ENC_OK;
}

static void test_telemetry(void)
{
  motor_t motor = {.pole_pairs = 14, .pwm = {.init_drv = 1, .write_pwm = write_pwm, .stop_pwm = stop_pwm}};
  assert(foc_init(&motion.foc, &motor, 0, 0.8f, 1700, 2125, 0.00005f));
  cal = (foc_calibrate_t){.status = CAL_OK, .encoder_sign = -1};
  foc_callback();
  assert(samples == 1 && !writes && !stops);
  float angle = 6.28f;
  encoder_t encoder = {.ctx = &angle, .start = start_sample, .get = read_sample};
  update_encoder(&encoder, 1);
  angle = 0.02f;
  update_encoder(&encoder, 2);
  assert(encoder_waits == 4);
  assert(motion.has_angle && motion.abs_angle > 6.283f && motion.speed > 0);
  assert(!motor.running && motion.foc.current_ref.q == 0);

  uint8_t data[SETTINGS_REPLY_SIZE];
  size_t len;
  can_frame_t frame = {.id = CMD_ANGLE << 8, .len = 1};
  assert(app_can_request(&frame, &len, data, sizeof(data)));
  assert(len == 4 && !memcmp(data, &motion.abs_angle, len));
  frame.id = CMD_VELOCITY << 8;
  assert(app_can_request(&frame, &len, data, sizeof(data)));
  assert(len == 4 && !memcmp(data, &motion.speed, len));

  motor.running = 1;
  now_ms = 4;
  foc_callback();
  assert(writes == 1 && motor.m_angle == -angle && !stops);
  now_ms = 5;
  foc_callback();
  assert(!motor.running && motion.foc.faulted && stops == 1 && writes == 1);
  assert(foc_init(&motion.foc, &motor, 0, 0.8f, 1700, 2125, 0.00005f));
  motor.running = 1;
  now_ms = 6;
  encoder_error = true;
  update_encoder(&encoder, now_ms);
  encoder_error = false;
  assert(!motion.has_angle && isnan(foc_angle));
  foc_callback();
  assert(!motor.running && motion.foc.faulted && stops == 2 && writes == 1);
  assert(app_can_request(&frame, &len, data, sizeof(data)) && !len);

  assert(foc_init(&motion.foc, &motor, 0, 0.8f, 1700, 2125, 0.00005f));
  update_encoder(&encoder, ++now_ms);
  motor.running = 1;
  measured.a = 1.51f;
  foc_callback();
  assert(!motor.running && motion.foc.faulted && stops == 3 && writes == 1);
  motion = (motion_t){0};
  cal = (foc_calibrate_t){0};
}

static void test_position_task(void)
{
  motor_t motor = {.pole_pairs = 14, .pwm = {.init_drv = 1, .write_pwm = write_pwm,
                                             .start_pwm = start_pwm, .stop_pwm = stop_pwm}};
  assert(foc_init(&motion.foc, &motor, 0, 0.8f, 1700, 2125, 0.00005f));
  PIDInit(&motion.position, 2, 0, 0, -5, 5, 0.001f);
  PIDInit(&motion.velocity, 0.25f, 0, 0, -1, 1, 0.001f);
  cal = (foc_calibrate_t){.status = CAL_OK, .encoder_sign = 1};
  float angle = 1.0f;
  encoder_t encoder = {.ctx = &angle, .start = start_sample, .get = read_sample};
  measured = (abc_t){0};
  foc_callback();
  motor_start();
  assert(!starts && !motor.running);
  update_encoder(&encoder, ++now_ms);
  cal.status = CAL_TRAVEL_ERROR;
  motor_start();
  assert(!starts && !motor.running);
  cal.status = CAL_OK;
  now_ms += 3;
  foc_callback();
  motor_start();
  assert(!starts && !motor.running);
  update_encoder(&encoder, ++now_ms);
  motor_start();
  assert(starts == 1 && motor.running && !motion.foc.current_ref.q);
  update_encoder(&encoder, now_ms);
  foc_callback();
  assert(!motion.foc.faulted && motor.m_angle == angle);

  const float target = 1.25f;
  can_frame_t frame = {.id = CMD_ANGLE << 8, .len = sizeof(target)};
  memcpy(frame.data, &target, sizeof(target));
  uint8_t data[SETTINGS_REPLY_SIZE];
  size_t len;
  mtr_can = (QueueHandle_t)&command;
  assert(app_can_request(&frame, &len, data, sizeof(data)) && !len);
  assert(can_process_command(&motion, &command));
  update_encoder(&encoder, ++now_ms);
  assert(motion.position.res == 0.5f && motion.foc.current_ref.q == 0.125f);
  foc_callback();
  assert(motor.running && motor.pwm.duty.a != motor.pwm.duty.b);
  cal.encoder_sign = -1;
  update_encoder(&encoder, ++now_ms);
  assert(motion.foc.current_ref.q == -0.125f);

  motion.position.cf.kp = NAN;
  update_encoder(&encoder, ++now_ms);
  assert(!motion.has_angle && isnan(foc_angle));
  foc_callback();
  assert(!motor.running && motion.foc.faulted);
  update_encoder(&encoder, ++now_ms);
  foc_callback();
  motor_start();
  assert(!motor.running && starts == 1);

  assert(foc_init(&motion.foc, &motor, 0, 0.8f, 1700, 2125, 0.00005f));
  adc_during_start = false;
  motor_start();
  assert(starts == 2 && !motor.running && motion.foc.faulted);
  motion = (motion_t){0};
  cal = (foc_calibrate_t){0};
}

UBaseType_t uxQueueSpacesAvailable(QueueHandle_t queue)
{
  assert(queue == tx_can);
  return 3 - queued;
}

BaseType_t xQueueGenericSend(QueueHandle_t queue, const void *item, TickType_t wait, BaseType_t pos)
{
  if (queue == mtr_can)
  {
    command = *(const can_frame_t *)item;
    return pdPASS;
  }
  assert(uxQueueSpacesAvailable(queue) && !wait && pos == queueSEND_TO_BACK);
  memcpy(frames[queued++], item, 8);
  return pdPASS;
}

static void test_requests(void)
{
  motor_t motor = {0};
  motion.foc.mtr = &motor;
  motion.mode = MOTION_POSITION;
  motion.target = 1.0f;
  motion.foc.pid_q.cf.kp = 3.0f;
  mtr_can = (QueueHandle_t)&command;
  size_t len;
  can_frame_t frame = {.id = CMD_PID << 8, .len = 1, .data = {READ_TARGETS}};
  uint8_t data[SETTINGS_REPLY_SIZE];
  assert(!app_can_request(&frame, &len, data, sizeof(data) - 1) && !len);
  assert(app_can_request(&frame, &len, data, sizeof(data)));
  assert(len == 24 && !memcmp(data, (uint8_t[]){6, 0xFF, 2, 0}, 4));
  assert(!memcmp(data + 4, &motion.target, sizeof(float)));
  frame.data[0] = PID_CURRENT_Q;
  assert(app_can_request(&frame, &len, data, sizeof(data)));
  assert(len == 16 && !memcmp(data + 4, &motion.foc.pid_q.cf, 12));
  frame.len = 6;
  frame.data[1] = PID_GAIN_KP;
  assert(app_can_request(&frame, &len, data, sizeof(data)) && !len && command.id == frame.id);
  frame = (can_frame_t){.id = CMD_ANGLE << 8, .len = 4};
  assert(app_can_request(&frame, &len, data, sizeof(data)) && !len && command.id == (CMD_PID << 8));
  frame = (can_frame_t){.id = CMD_SAVE << 8, .len = 2, .data = {1, PID_CURRENT_Q}};
  assert(app_can_request(&frame, &len, data, sizeof(data)));
  assert(len == 2 && data[0] == CMD_SAVE && data[1] == 0);
  motor.running = 1;
  frame.len = 1;
  assert(app_can_request(&frame, &len, data, sizeof(data)));
  assert(len == 2 && data[1] == 1);
  frame = (can_frame_t){.id = CMD_CURRENT << 8, .len = 1};
  assert(app_can_request(&frame, &len, data, sizeof(data)));
  assert(len == 12 && !memcmp(data, (float[]){1, 2, -3}, 12));
  frame.data[0] = 1;
  assert(!app_can_request(&frame, &len, data, sizeof(data)) && !len);
  motor.running = 0;
  motion.foc.faulted = 1;
  frame = (can_frame_t){.id = CMD_CALIBRATION << 8, .len = 1};
  assert(app_can_request(&frame, &len, data, sizeof(data)) && len == 8 && !data[1]);
  motion.foc.mtr = NULL;
  assert(!app_can_request(&frame, &len, data, sizeof(data)) && !len);
}

uint32_t HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *fd)
{
  assert(fd == fdcan);
  return room;
}

HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *fd,
                                               const FDCAN_TxHeaderTypeDef *header, const uint8_t *data)
{
  assert(fd == fdcan && header == &tx_fdcan && room && sent < queued);
  assert(!memcmp(data, frames[sent], 8));
  --room;
  ++sent;
  return HAL_OK;
}

void vTaskGenericNotifyGiveFromISR(TaskHandle_t task, UBaseType_t index, BaseType_t *woken)
{
  assert(task == tx_task && !index && *woken == pdFALSE);
  *woken = pdTRUE;
}

uint32_t ulTaskGenericNotifyTake(UBaseType_t index, BaseType_t clear, TickType_t timeout)
{
  if (timeout == pdMS_TO_TICKS(1))
  {
    assert(!index && clear);
    ++encoder_waits;
    return 1;
  }
  assert(!index && clear && timeout == portMAX_DELAY && !room);
  if (++waits == 1)
    return 1; // Old notification, FIFO still full.
  room = 3;
  HAL_FDCAN_TxBufferCompleteCallback(fdcan, FDCAN_TX_BUFFER0);
  return 1;
}

static const uint32_t ids[] = {0x1A0, 0x2A1, 0x3A0, 0x6A0, 0x4A0};

uint32_t HAL_FDCAN_GetRxFifoFillLevel(const FDCAN_HandleTypeDef *fd, uint32_t fifo)
{
  assert(fd->Instance == CAN_INSTANCE && fifo == FDCAN_RX_FIFO0);
  return sizeof(ids) / sizeof(*ids) - next;
}

HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *fd, uint32_t fifo,
                                         FDCAN_RxHeaderTypeDef *header, uint8_t *data)
{
  assert(HAL_FDCAN_GetRxFifoFillLevel(fd, fifo));
  header->Identifier = ids[next];
  header->DataLength = next == 2 ? FDCAN_DLC_BYTES_12 : FDCAN_DLC_BYTES_1;
  data[0] = ++next;
  return HAL_OK;
}

int main(void)
{
  test_telemetry();
  test_position_task();
  test_requests();
  FDCAN_HandleTypeDef fd = {.Instance = CAN_INSTANCE};
  cmd_can = (QueueHandle_t)received;
  HAL_FDCAN_RxFifo0Callback(&fd, 0);
  assert(!next && !yields);
  HAL_FDCAN_RxFifo0Callback(&fd, FDCAN_IT_RX_FIFO0_NEW_MESSAGE);
  assert(next == 5 && count == 2 && cnt_error_rx == 1);
  assert(received[0].id == 0x100 && received[0].data[0] == 1);
  assert(received[1].id == 0x600 && received[1].data[0] == 4);
  assert(received[1].len == 1);
  assert(yields == 1 && wake == pdTRUE);

  fdcan = &fd;
  tx_can = (QueueHandle_t)frames;
  tx_task = (TaskHandle_t)&fd;
  const uint8_t reply[24] = {1, [8] = 2, [12] = 9, [16] = 3, [23] = 4};
  queue_tx(reply, 12);
  assert(queued == 2 && !memcmp(frames, reply, 12));
  assert(!memcmp(frames[1] + 4, (uint8_t[4]){0}, 4));
  queue_tx(reply, 24);
  assert(queued == 2 && cnt_tx_full == 1);
  queued = 0;
  queue_tx(reply, 24);
  assert(queued == 3 && !memcmp(frames, reply, 24));
  for (unsigned i = 0; i < queued; ++i)
    assert(fdcan_send(frames[i]));
  assert(sent == 3 && waits == 2 && yields == 2 && wake == pdTRUE);
}
