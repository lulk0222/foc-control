#pragma once
#include "fdcan.h"
#include "stm32g4xx_hal.h"

typedef enum
{
  FDCAN_RDY = 0,
  FDCAN_ERR,
} fdcan_flag_t;

fdcan_flag_t fd_init(FDCAN_GlobalTypeDef *Instance, FDCAN_HandleTypeDef *fd);
int fdcan_get_tx(FDCAN_TxHeaderTypeDef *tx);
int fdcan_get_rx(FDCAN_RxHeaderTypeDef *rx);
int fdcan_get_msg(FDCAN_HandleTypeDef *fd, uint8_t *buff);
