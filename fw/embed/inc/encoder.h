#pragma once

typedef enum
{
  ENC_OK,
  ENC_BUSY,
  ENC_PENDING,
  ENC_IO_ERROR,
  ENC_TIMEOUT,
  ENC_DATA_ERROR,
  ENC_INVALID
} encoder_status_t;

typedef struct
{
  float angl_rad; // Mechanical angle within one turn, [0, 2π).
} angle_sample_t;

typedef struct
{
  void *ctx;
  encoder_status_t (*init)(void *ctx);
  // Accept one measurement. ENC_BUSY leaves the previous request intact.
  encoder_status_t (*start)(void *ctx);
  // Poll until the result differs from ENC_PENDING. Only ENC_OK writes sample.
  encoder_status_t (*get)(void *ctx, angle_sample_t *sample);
  // Cancel an outstanding measurement. Safe when idle.
  encoder_status_t (*stop)(void *ctx);
} encoder_t;
