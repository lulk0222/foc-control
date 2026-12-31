// cc -std=c11 -Iinc -Isensors/encoder/inc tests/test_as5048.c sensors/encoder/src/as5048.c -o /tmp/test_as5048 && /tmp/test_as5048
#include "as5048.h"
#include <assert.h>
#include <stddef.h>

static uint32_t now;
static const uint16_t *tx;
static uint16_t *rx;
static spi_status_t send_status, result, abort_status;
static unsigned aborts;

static uint32_t now_us(void) { return now; }
static spi_status_t init(void *ctx)
{
  assert(ctx == &now);
  return SPI_OK;
}

static spi_status_t send(void *ctx, const uint16_t *word, uint16_t *reply)
{
  assert(ctx == &now && !rx);
  if (send_status == SPI_OK)
  {
    tx = word;
    rx = reply;
  }
  return send_status;
}

static spi_status_t get(void *ctx)
{
  assert(ctx == &now && rx);
  if (result != SPI_PENDING)
    rx = NULL;
  return result;
}

static spi_status_t cancel(void *ctx)
{
  assert(ctx == &now && rx);
  rx = NULL;
  ++aborts;
  return abort_status;
}

static angle_sample_t read_raw(encoder_t *enc, uint16_t raw)
{
  angle_sample_t sample;
  assert(enc->start(enc->ctx) == ENC_OK);
  assert(enc->get(enc->ctx, &sample) == ENC_PENDING);
  *rx = raw | (__builtin_parity(raw) << 15);
  assert(enc->get(enc->ctx, &sample) == ENC_OK);
  return sample;
}

int main(void)
{
  const spi_device_t spi = {.ctx = &now, .init = init, .send = send, .get = get, .abort = cancel};
  as5048_t sensor = {.spi = &spi, .now_us = now_us, .zero_pos = 12288};
  encoder_t enc = as5048_encoder(&sensor);
  angle_sample_t sample = {0};

  assert(enc.start(enc.ctx) == ENC_INVALID);
  assert(enc.init(enc.ctx) == ENC_OK);
  assert(enc.get(enc.ctx, &sample) == ENC_INVALID);
  send_status = SPI_BUSY;
  assert(enc.start(enc.ctx) == ENC_OK);
  assert(enc.start(enc.ctx) == ENC_BUSY);
  send_status = SPI_OK;
  assert(enc.get(enc.ctx, &sample) == ENC_PENDING);
  assert(*tx == 0xFFFF);
  *rx = 0xFFFF; // Ignore the previous response during the command frame.
  result = SPI_PENDING;
  assert(enc.get(enc.ctx, &sample) == ENC_PENDING);
  result = SPI_OK;
  send_status = SPI_BUSY;
  assert(enc.get(enc.ctx, &sample) == ENC_PENDING);
  assert(!rx);
  send_status = SPI_OK;
  assert(enc.get(enc.ctx, &sample) == ENC_PENDING);
  assert(*tx == 0);
  now = 123;
  *rx = 0;
  assert(enc.get(enc.ctx, &sample) == ENC_OK);
  assert(sample.angl_rad > 1.5707f && sample.angl_rad < 1.5709f);
  const float last_good = sample.angl_rad;

  const uint16_t invalid[] = {0xC000, 0x0001}; // EF with even parity, then odd parity.
  for (unsigned i = 0; i < 2; ++i)
  {
    assert(enc.start(enc.ctx) == ENC_OK);
    assert(enc.get(enc.ctx, &sample) == ENC_PENDING);
    *rx = invalid[i];
    assert(enc.get(enc.ctx, &sample) == ENC_DATA_ERROR);
    assert(sample.angl_rad == last_good);
  }

  send_status = SPI_ERROR;
  assert(enc.start(enc.ctx) == ENC_IO_ERROR);
  send_status = SPI_OK;
  assert(enc.start(enc.ctx) == ENC_OK);
  result = SPI_ERROR;
  assert(enc.get(enc.ctx, &sample) == ENC_IO_ERROR);

  now = UINT32_MAX - 100;
  assert(enc.start(enc.ctx) == ENC_OK);
  result = SPI_PENDING;
  now += 9999;
  assert(enc.get(enc.ctx, &sample) == ENC_PENDING);
  ++now;
  assert(enc.get(enc.ctx, &sample) == ENC_TIMEOUT);
  assert(aborts == 1 && !rx);

  assert(enc.start(enc.ctx) == ENC_OK);
  result = SPI_OK;
  send_status = SPI_BUSY;
  assert(enc.get(enc.ctx, &sample) == ENC_PENDING);
  assert(enc.stop(enc.ctx) == ENC_OK && aborts == 1);
  send_status = SPI_OK;
  assert(enc.start(enc.ctx) == ENC_OK);
  assert(enc.stop(enc.ctx) == ENC_OK && aborts == 2);
  assert(enc.start(enc.ctx) == ENC_OK);
  abort_status = SPI_ERROR;
  assert(enc.stop(enc.ctx) == ENC_IO_ERROR);
  assert(enc.start(enc.ctx) == ENC_INVALID);
  assert(enc.init(enc.ctx) == ENC_OK);
  assert(enc.start(enc.ctx) == ENC_OK);
  assert(enc.get(enc.ctx, &sample) == ENC_PENDING);
  *rx = 0x8001;
  assert(enc.get(enc.ctx, &sample) == ENC_OK);
  assert(sample.angl_rad > 1.5711f && sample.angl_rad < 1.5712f);

  assert(read_raw(&enc, sensor.zero_pos - 1).angl_rad > 6.28f);
  assert(read_raw(&enc, sensor.zero_pos).angl_rad == 0.0f);
  assert(read_raw(&enc, sensor.zero_pos + 1).angl_rad < 0.0004f);
}
