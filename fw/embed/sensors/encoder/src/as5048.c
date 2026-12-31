#include "as5048.h"
#include <stddef.h>

#define AS5048_TIMEOUT_US 10000U
#define COUNTS_PER_TURN 16384U

static encoder_status_t io_error(spi_status_t status)
{
  return status == SPI_TIMEOUT ? ENC_TIMEOUT : ENC_IO_ERROR;
}

static encoder_status_t as5048_init(void *ctx)
{
  as5048_t *enc = ctx;
  if (!enc || !enc->spi || !enc->now_us)
    return ENC_INVALID;

  const spi_device_t *spi = enc->spi;
  if (!spi->init || !spi->send || !spi->get || !spi->abort)
    return ENC_INVALID;
  if (enc->state != AS5048_UNINITIALIZED && enc->state != AS5048_IDLE)
    return ENC_BUSY;

  spi_status_t status = spi->init(spi->ctx);
  if (status != SPI_OK)
  {
    enc->state = AS5048_UNINITIALIZED;
    return io_error(status);
  }
  enc->state = AS5048_IDLE;
  return ENC_OK;
}

static encoder_status_t send_frame(as5048_t *enc)
{
  const spi_device_t *spi = enc->spi;
  // The angle requested in the first frame arrives during the NOP.
  const int command = enc->state == AS5048_NEED_COMMAND;
  enc->tx = command ? 0xFFFFU : 0x0000U;
  spi_status_t status = spi->send(spi->ctx, &enc->tx, &enc->rx);
  if (status == SPI_OK)
    enc->state = command ? AS5048_WAIT_COMMAND : AS5048_WAIT_RESPONSE;
  else if (status != SPI_BUSY)
  {
    enc->state = AS5048_IDLE;
    return io_error(status);
  }
  return ENC_PENDING;
}

static encoder_status_t as5048_start(void *ctx)
{
  as5048_t *enc = ctx;
  if (!enc || enc->state == AS5048_UNINITIALIZED)
    return ENC_INVALID;
  if (enc->state != AS5048_IDLE)
    return ENC_BUSY;

  enc->started_us = enc->now_us();
  enc->state = AS5048_NEED_COMMAND;
  encoder_status_t status = send_frame(enc);
  return status == ENC_PENDING ? ENC_OK : status;
}

static encoder_status_t as5048_stop(void *ctx)
{
  as5048_t *enc = ctx;
  if (!enc || enc->state == AS5048_UNINITIALIZED)
    return ENC_INVALID;

  // A busy bus may belong to another device between frames.
  if (enc->state == AS5048_WAIT_COMMAND || enc->state == AS5048_WAIT_RESPONSE)
  {
    spi_status_t status = enc->spi->abort(enc->spi->ctx);
    if (status != SPI_OK)
    {
      enc->state = AS5048_UNINITIALIZED;
      return io_error(status);
    }
  }
  enc->state = AS5048_IDLE;
  return ENC_OK;
}

static encoder_status_t as5048_get(void *ctx, angle_sample_t *sample)
{
  as5048_t *enc = ctx;
  if (!enc || !sample || enc->state == AS5048_UNINITIALIZED || enc->state == AS5048_IDLE)
    return ENC_INVALID;

  if ((uint32_t)(enc->now_us() - enc->started_us) >= AS5048_TIMEOUT_US)
  {
    encoder_status_t status = as5048_stop(enc);
    return status == ENC_OK ? ENC_TIMEOUT : status;
  }

  if (enc->state == AS5048_NEED_COMMAND || enc->state == AS5048_NEED_RESPONSE)
    return send_frame(enc);

  spi_status_t status = enc->spi->get(enc->spi->ctx);
  if (status == SPI_PENDING)
    return ENC_PENDING;
  if (status != SPI_OK)
  {
    enc->state = AS5048_IDLE;
    return io_error(status);
  }
  if (enc->state == AS5048_WAIT_COMMAND)
  {
    enc->state = AS5048_NEED_RESPONSE;
    return send_frame(enc);
  }

  enc->state = AS5048_IDLE;
  // Reject the error flag and odd parity before publishing the sample.
  if ((enc->rx & 0x4000U) || __builtin_parity((unsigned)enc->rx))
    return ENC_DATA_ERROR;

  const float pi = 3.14159265359f;
  const float rad_per_count = 2.0f * pi / COUNTS_PER_TURN;
  const uint16_t raw = enc->rx & 0x3FFFU;
  const uint16_t corrected = ((uint32_t)raw + COUNTS_PER_TURN - enc->zero_pos) & 0x3FFFU;
  sample->angl_rad = rad_per_count * corrected;
  return ENC_OK;
}

encoder_t as5048_encoder(as5048_t *sensor)
{
  return (encoder_t){
      .ctx = sensor,
      .init = as5048_init,
      .start = as5048_start,
      .get = as5048_get,
      .stop = as5048_stop,
  };
}
