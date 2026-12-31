#pragma once
#include "fdcan.h"
#include "motion.h"
#include <stdbool.h>

// Data for search in flash saved pid coefficient
typedef struct
{
  pid_ctrl_h *pid;
  const char *key;
} pid_entry_t;

// Process one write at a control cycle boundary. The driver strips the node ID.
uint8_t can_process_command(motion_t *m, const can_frame_t *frame);

// Call from the main loop with PWM stopped.
bool save_pid(motion_t *m, uint8_t loop);
bool load_pid(motion_t *m, uint8_t loop);
bool load_std_val_config(motion_t *m, uint8_t loop);

enum
{
  READ_TARGETS = 0xFF,
  SETTINGS_REPLY_SIZE = 24
};
size_t can_read_settings(motion_t *m, uint8_t index, uint8_t running, uint8_t reply[SETTINGS_REPLY_SIZE]);
