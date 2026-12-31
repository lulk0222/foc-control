#pragma once
#include <stdint.h>
#include <stddef.h>

#define FDCAN_SIZE_MSG_RX 8
#define FDCAN_SIZE_MSG_TX 8
#define FDCAN_ADDR_DRV 0xA0
enum
{
  CMD_VELOCITY = 1,
  CMD_ANGLE,
  CMD_TORQUE,
  CMD_CURRENT,
  CMD_SAVE,
  CMD_PID,
  CMD_CALIBRATION
};

enum
{
  PID_CURRENT_D,
  PID_CURRENT_Q,
  PID_VELOCITY,
  PID_POSITION,
  PID_COUNT
};

typedef struct
{
  uint32_t id;
  uint8_t len;
  uint8_t data[FDCAN_SIZE_MSG_TX];
} can_frame_t;

// Both calls belong to the TX task that receives FIFO notifications.
void fdcan_start(void);
int fdcan_send(const uint8_t data[FDCAN_SIZE_MSG_TX]);
