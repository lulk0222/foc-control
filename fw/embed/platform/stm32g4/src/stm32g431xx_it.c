#include "stm32g4xx_hal.h"
extern FDCAN_HandleTypeDef fdcan;

void FDCAN1_IT0_IRQHandler(void) { HAL_FDCAN_IRQHandler(&fdcan); }
