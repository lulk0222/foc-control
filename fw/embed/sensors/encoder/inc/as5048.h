#pragma once
#include "encoder.h"
#include "spi.h"

typedef enum
{
  AS5048_UNINITIALIZED,
  AS5048_IDLE,
  AS5048_NEED_COMMAND,
  AS5048_WAIT_COMMAND,
  AS5048_NEED_RESPONSE,
  AS5048_WAIT_RESPONSE
} as5048_state_t;

typedef struct
{
  const spi_device_t *spi;
  uint32_t (*now_us)(void);
  uint16_t zero_pos;

  as5048_state_t state;
  uint16_t tx;
  uint16_t rx;
  uint32_t started_us;
} as5048_t;

// Zero-initialize the context and set spi, now_us and optional zero_pos.
encoder_t as5048_encoder(as5048_t *sensor);
