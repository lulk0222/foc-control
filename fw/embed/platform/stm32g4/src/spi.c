#include "spi_hw.h"
#include "config.h"
#include "FreeRTOS.h"
#include "task.h"

static spi_cs_t encoder_cs = {ENCODER_CS_PORT, ENCODER_CS_PIN};

uint32_t encoder_now_us(void)
{
  return HAL_GetTick() * 1000U; // Millisecond resolution.
}

static struct
{
  SPI_HandleTypeDef handle;
  const spi_cs_t *volatile active;
  volatile spi_status_t result;
  TaskHandle_t volatile waiter;
} spi1;

static const SPI_InitTypeDef spi_as_config = {
    .Mode = SPI_MODE_MASTER,
    .Direction = SPI_DIRECTION_2LINES,
    .DataSize = ENCODER_SPI_WORD_BITS,
    .CLKPolarity = ENCODER_SPI_POLARITY,
    .CLKPhase = ENCODER_SPI_PHASE,
    .NSS = SPI_NSS_SOFT,
    .BaudRatePrescaler = ENCODER_SPI_PRESCALER,
    .FirstBit = ENCODER_SPI_FIRST_BIT,
    .CRCCalculation = SPI_CRCCALCULATION_DISABLE,
};

// At least 1 us: covers AS5048A CS setup, hold and inter-frame timing.
static void spi_cs_delay(void)
{
  for (uint32_t cycles = (SystemCoreClock / 1000000U) * ENCODER_CS_DELAY_US + 1U; cycles > 0U; --cycles)
  {
    __NOP();
  }
}

static spi_status_t spi_init(void *ctx)
{
  const spi_cs_t *cs = ctx;
  if (!cs)
    return SPI_ERROR;
  if (spi1.active)
    return SPI_BUSY;

  BOARD_GPIO_CLOCKS_ENABLE();
  GPIO_InitTypeDef gpio = {
      .Pin = cs->pin,
      .Mode = GPIO_MODE_OUTPUT_PP,
      .Pull = GPIO_NOPULL,
      .Speed = GPIO_SPEED_FREQ_VERY_HIGH,
  };
  HAL_GPIO_WritePin(cs->port, cs->pin, ENCODER_CS_INITIAL_LEVEL);
  HAL_GPIO_Init(cs->port, &gpio);

  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pin = ENCODER_SPI_SCK_PIN;
  gpio.Alternate = ENCODER_SPI_SCK_AF;
  HAL_GPIO_Init(ENCODER_SPI_SCK_PORT, &gpio);
  gpio.Pin = ENCODER_SPI_MISO_PIN;
  gpio.Alternate = ENCODER_SPI_MISO_AF;
  HAL_GPIO_Init(ENCODER_SPI_MISO_PORT, &gpio);
  gpio.Pin = ENCODER_SPI_MOSI_PIN;
  gpio.Alternate = ENCODER_SPI_MOSI_AF;
  HAL_GPIO_Init(ENCODER_SPI_MOSI_PORT, &gpio);

  __HAL_RCC_SPI1_CLK_ENABLE();
  spi1.handle.Instance = ENCODER_SPI_INSTANCE;
  spi1.handle.Init = spi_as_config;
  if (spi_as_config.DataSize != ENCODER_SPI_WORD_BITS)
  {
    return SPI_ERROR;
  }
  if (HAL_SPI_Init(&spi1.handle) != HAL_OK)
    return SPI_ERROR;

  HAL_NVIC_SetPriority(SPI1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(SPI1_IRQn);
  HAL_Delay(ENCODER_STARTUP_DELAY_MS);
  return SPI_OK;
}

static void deselect(const spi_cs_t *cs)
{
  spi_cs_delay();
  HAL_GPIO_WritePin(cs->port, cs->pin, ENCODER_CS_INITIAL_LEVEL);
}

static spi_status_t spi_send(void *ctx, const uint16_t *tx, uint16_t *rx)
{
  const spi_cs_t *cs = ctx;
  if (!cs || !tx || !rx || !spi1.handle.Instance)
    return SPI_ERROR;
  if (spi1.active)
    return SPI_BUSY;

  spi1.waiter = xTaskGetSchedulerState() == taskSCHEDULER_RUNNING ? xTaskGetCurrentTaskHandle() : NULL;
  spi1.active = cs;
  spi1.result = SPI_PENDING;
  spi_cs_delay();
  HAL_GPIO_WritePin(cs->port, cs->pin, ENCODER_CS_ACTIVE_LEVEL);
  spi_cs_delay();
  HAL_StatusTypeDef status = HAL_SPI_TransmitReceive_IT(
      &spi1.handle, (const uint8_t *)tx, (uint8_t *)rx, 1);
  if (status != HAL_OK)
  {
    deselect(cs);
    spi1.active = NULL;
    return status == HAL_BUSY ? SPI_BUSY : SPI_ERROR;
  }
  return SPI_OK;
}

void SPI1_IRQHandler(void) { HAL_SPI_IRQHandler(&spi1.handle); }

static void finish_transfer(SPI_HandleTypeDef *hspi, spi_status_t result)
{
  if (hspi != &spi1.handle || !spi1.active)
    return;
  if (result == SPI_ERROR)
    __HAL_SPI_DISABLE(hspi);
  deselect(spi1.active);
  spi1.result = result;
  if (spi1.waiter)
  {
    BaseType_t task_woken = pdFALSE;
    vTaskNotifyGiveFromISR(spi1.waiter, &task_woken);
    portYIELD_FROM_ISR(task_woken);
  }
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
  finish_transfer(hspi, SPI_OK);
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
  finish_transfer(hspi, SPI_ERROR);
}

static spi_status_t spi_get(void *ctx)
{
  if (!ctx || spi1.active != ctx)
    return SPI_ERROR;

  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  spi_status_t status = spi1.result;
  if (status != SPI_PENDING)
  {
    spi1.active = NULL;
  }
  __set_PRIMASK(primask);
  return status;
}

static spi_status_t spi_abort(void *ctx)
{
  if (!ctx || spi1.active != ctx)
    return SPI_ERROR;

  HAL_NVIC_DisableIRQ(SPI1_IRQn);
  spi_status_t status = SPI_OK;
  if (spi1.result == SPI_PENDING)
  {
    // HAL_SPI_Abort waits for the very interrupt that may have been lost.
    __HAL_RCC_SPI1_FORCE_RESET();
    __HAL_RCC_SPI1_RELEASE_RESET();
    deselect(ctx);
    HAL_NVIC_ClearPendingIRQ(SPI1_IRQn);
    if (HAL_SPI_Init(&spi1.handle) != HAL_OK)
      status = SPI_ERROR;
  }
  spi1.active = NULL;
  HAL_NVIC_EnableIRQ(SPI1_IRQn);
  return status;
}

const spi_device_t encoder_spi = {
    .ctx = &encoder_cs,
    .init = spi_init,
    .send = spi_send,
    .get = spi_get,
    .abort = spi_abort,
};
