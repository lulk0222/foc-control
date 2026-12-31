#pragma once
#include <stdint.h>

typedef enum
{
  SPI_OK,
  SPI_BUSY,
  SPI_PENDING,
  SPI_ERROR,
  SPI_TIMEOUT
} spi_status_t;

// One device (one CS). The port owns bus arbitration, CS timing and interrupts.
typedef struct
{
  void *ctx;
  spi_status_t (*init)(void *ctx);
  // SPI_OK starts one full-duplex 16-bit frame. Keep both buffers alive
  // until get returns a terminal result or abort completes.
  spi_status_t (*send)(void *ctx, const uint16_t *tx, uint16_t *rx);
  // SPI_PENDING while active. Otherwise consume the result and release the bus.
  spi_status_t (*get)(void *ctx);
  // Synchronously stop access to the buffers and deselect this device.
  spi_status_t (*abort)(void *ctx);
} spi_device_t;
