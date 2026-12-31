#include "fdcan_hw.h"
#include "config.h"
#include "app_tasks.h"
#include "task.h"
#include <string.h>
#include "stm32g4xx_hal_fdcan.h"

static FDCAN_HandleTypeDef *fdcan;
static TaskHandle_t tx_task;
static FDCAN_TxHeaderTypeDef tx_fdcan = {0};
static FDCAN_RxHeaderTypeDef rx_fdcan = {0};

static volatile uint32_t cnt_error_rx;

fdcan_flag_t fd_init(FDCAN_GlobalTypeDef *Instance, FDCAN_HandleTypeDef *fd)
{
  if ((Instance == NULL) || (fd == NULL))
  {
    return FDCAN_ERR;
  }
  // GPIOA : PA11 - RX  PA12 - TX
  BOARD_GPIO_CLOCKS_ENABLE();
  GPIO_InitTypeDef fd_gpio = {.Pin = CAN_RX_PIN,
                              .Mode = GPIO_MODE_AF_PP,
                              .Pull = GPIO_NOPULL,
                              .Speed = GPIO_SPEED_FREQ_VERY_HIGH,
                              .Alternate = CAN_RX_AF};

  fdcan = fd;
  fdcan->Instance = Instance;
#ifdef USE_FDCAN
  fdcan->Init.FrameFormat = FDCAN_FRAME_FD_BRS;
  tx_fdcan.FDFormat = FDCAN_FD_CAN;
  tx_fdcan.BitRateSwitch = FDCAN_BRS_ON;
  rx_fdcan.BitRateSwitch = FDCAN_BRS_ON;
  rx_fdcan.FDFormat = FDCAN_FD_CAN;
  fdcan->Init.DataPrescaler = 5;
  fdcan->Init.DataTimeSeg1 = 13;
  fdcan->Init.DataTimeSeg2 = 3;
  fdcan->Init.DataSyncJumpWidth = 3;

#else
  fdcan->Init.FrameFormat = CAN_FRAME_FORMAT;
  tx_fdcan.FDFormat = FDCAN_CLASSIC_CAN;
  tx_fdcan.BitRateSwitch = FDCAN_BRS_OFF;
  rx_fdcan.BitRateSwitch = FDCAN_BRS_OFF;
  rx_fdcan.FDFormat = FDCAN_CLASSIC_CAN;

#endif

  fdcan->Init.Mode = FDCAN_MODE_NORMAL;
  fdcan->Init.AutoRetransmission = ENABLE;

  fdcan->Init.ClockDivider = FDCAN_CLOCK_DIV1;
  fdcan->Init.NominalPrescaler = CAN_NOMINAL_PRESCALER;
  fdcan->Init.NominalTimeSeg1 = CAN_NOMINAL_SEG1;
  fdcan->Init.NominalTimeSeg2 = 2;
  fdcan->Init.NominalSyncJumpWidth = 2;
  fdcan->Init.ClockDivider = FDCAN_CLOCK_DIV1;
  fdcan->Init.NominalPrescaler = CAN_NOMINAL_PRESCALER;
  fdcan->Init.NominalTimeSeg1 = CAN_NOMINAL_SEG1;
  fdcan->Init.NominalTimeSeg2 = CAN_NOMINAL_SEG2;
  fdcan->Init.NominalSyncJumpWidth = CAN_NOMINAL_SJW;

  fdcan->Init.StdFiltersNbr = 1;
  fdcan->Init.ExtFiltersNbr = 0;

  // TODO:  in first time start randomly set addr and check whether exist
  // another driver with same ID

  // TX Set
  tx_fdcan.Identifier = FDCAN_ADDR_DRV;
  tx_fdcan.IdType = FDCAN_STANDARD_ID;
  tx_fdcan.TxFrameType = FDCAN_DATA_FRAME;
  tx_fdcan.DataLength = FDCAN_DLC_BYTES_8;
  tx_fdcan.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_fdcan.TxEventFifoControl = FDCAN_NO_TX_EVENTS;

  // RX set
  rx_fdcan.IdType = FDCAN_STANDARD_ID;
  rx_fdcan.RxFrameType = FDCAN_DATA_FRAME;
  rx_fdcan.DataLength = FDCAN_DLC_BYTES_8;
  rx_fdcan.ErrorStateIndicator = FDCAN_ESI_ACTIVE;

  // TODO: add timestamp for test of data period
  HAL_GPIO_Init(CAN_RX_PORT, &fd_gpio);
  fd_gpio.Pin = CAN_TX_PIN;
  HAL_GPIO_Init(CAN_TX_PORT, &fd_gpio);

  __HAL_RCC_FDCAN_CLK_ENABLE();
  if (HAL_FDCAN_Init(fdcan) != HAL_OK)
  {
    return FDCAN_ERR;
  }
  return FDCAN_RDY;
}

void fdcan_start(void)
{
  FDCAN_HandleTypeDef *fd = fdcan;
  // Bits 7..0 select the node. Bits 10..8 select the command.
  FDCAN_FilterTypeDef filter = {
      .IdType = FDCAN_STANDARD_ID,
      .FilterIndex = 0,
      .FilterType = FDCAN_FILTER_MASK,
      .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
      .FilterID1 = FDCAN_ADDR_DRV,
      .FilterID2 = 0xFFU,
  };
  tx_task = xTaskGetCurrentTaskHandle();
  if (HAL_FDCAN_ConfigFilter(fd, &filter))
  {
    // TODO: add error processing
    while (1)
    {
      __ASM("nop");
    }
  }
  if (HAL_FDCAN_ConfigGlobalFilter(fd, FDCAN_REJECT, FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE))
  {
    // TODO: add error processing
    while (1)
    {
      __ASM("nop");
    }
  }

  HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);

  if (HAL_FDCAN_ActivateNotification(
          fd, FDCAN_IT_TX_COMPLETE | FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
          FDCAN_TX_BUFFER0 | FDCAN_TX_BUFFER1 | FDCAN_TX_BUFFER2) != HAL_OK)
  {
    while (1)
    {
      __ASM("nop");
    }
  }

  if (HAL_FDCAN_Start(fd) != HAL_OK)
  {
    // TODO: add error processing
    while (1)
    {
      __ASM("nop");
    }
  }
}

int fdcan_get_tx(FDCAN_TxHeaderTypeDef *tx)
{
  if (tx == NULL)
  {
    return 0;
  }
  tx = &tx_fdcan;
  return 1;
}

int fdcan_get_rx(FDCAN_RxHeaderTypeDef *rx)
{
  if (rx == NULL)
  {
    return 0;
  }
  rx = &rx_fdcan;
  return 1;
}

int fdcan_get_msg(FDCAN_HandleTypeDef *fd, uint8_t *buff)
{
  if (fd == NULL)
  {
    return 0;
  }
  if (HAL_FDCAN_GetRxMessage(fd, FDCAN_RX_FIFO0, &rx_fdcan, buff) != HAL_OK)
  {
    return 0;
  }
  return 1;
}

int fdcan_send(const uint8_t data[FDCAN_SIZE_MSG_TX])
{
  if (!data)
    return 0;

  // A notification may describe an earlier completion. Always recheck the FIFO.
  while (HAL_FDCAN_GetTxFifoFreeLevel(fdcan) == 0)
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

  return HAL_FDCAN_AddMessageToTxFifoQ(fdcan, &tx_fdcan, data) == HAL_OK;
}

void HAL_FDCAN_TxBufferCompleteCallback(FDCAN_HandleTypeDef *hfdcan,
                                        uint32_t BufferIndexes)
{
  (void)BufferIndexes;
  if (hfdcan->Instance != CAN_INSTANCE)
    return;

  BaseType_t task_woken = pdFALSE;
  vTaskNotifyGiveFromISR(tx_task, &task_woken);
  portYIELD_FROM_ISR(task_woken);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  if (hfdcan->Instance != CAN_INSTANCE || !(RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE))
    return;

  BaseType_t task_woken = pdFALSE;
  uint8_t data[64];
  while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
  {
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_fdcan, data) != HAL_OK)
    {
      ++cnt_error_rx;
      break;
    }
    if ((rx_fdcan.Identifier & 0xFFU) != FDCAN_ADDR_DRV ||
        rx_fdcan.DataLength > FDCAN_DLC_BYTES_8)
      continue;

    can_frame_t frame = {
        .id = rx_fdcan.Identifier & 0x700U,
        .len = (uint8_t)rx_fdcan.DataLength,
    };
    memcpy(frame.data, data, frame.len);
    if (xQueueSendFromISR(cmd_can, &frame, &task_woken) != pdPASS)
      ++cnt_error_rx;
  }
  portYIELD_FROM_ISR(task_woken);
}
