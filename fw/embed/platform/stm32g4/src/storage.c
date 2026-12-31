#include "storage_hw.h"
#include "stm32g4xx_hal.h"
#include "fdb_cfg.h"
#include <fal.h>
#include <stdbool.h>
#include <string.h>

extern const uint8_t _config_start[], _config_end[];

#define FLASH_CONFIG_ADDR ((uintptr_t)_config_start)
#define FLASH_CONFIG_SIZE ((uintptr_t)_config_end - FLASH_CONFIG_ADDR)

static bool check_region(long offset, size_t size)
{
  return offset >= 0 && size > 0 && size <= FLASH_CONFIG_SIZE &&
         (uintptr_t)offset <= FLASH_CONFIG_SIZE - size;
}

int flash_read(long offset, uint8_t *buf, size_t size)
{
  if (!buf || !check_region(offset, size))
    return -1;

  memcpy(buf, _config_start + offset, size);
  return (int)size;
}

static int end_operation(bool ok, size_t bytes)
{
  if (HAL_FLASH_Lock() != HAL_OK || !ok)
    return -1;
  return (int)bytes;
}

int flash_write(long offset, const uint8_t *buf, size_t size)
{
  if (!buf || !check_region(offset, size) ||
      offset % sizeof(uint64_t) || size % sizeof(uint64_t))
    return -1;

  const uintptr_t addr = FLASH_CONFIG_ADDR + offset;
  // Check the whole range before programming the first double word.
  for (size_t i = 0; i < size; i += sizeof(uint64_t))
    if (*(const volatile uint64_t *)(addr + i) != UINT64_MAX)
      return -1;

  if (HAL_FLASH_Unlock() != HAL_OK)
    return -1;

  for (size_t i = 0; i < size; i += sizeof(uint64_t))
  {
    uint64_t word;
    memcpy(&word, buf + i, sizeof(word));
    if (word == UINT64_MAX)
      continue;

    if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, addr + i, word) != HAL_OK ||
        *(const volatile uint64_t *)(addr + i) != word)
      return end_operation(false, size);
  }
  return end_operation(true, size);
}

int flash_erase(long offset, size_t size)
{
  if (!check_region(offset, size) || offset % FLASH_PAGE_SIZE || size % FLASH_PAGE_SIZE)
    return -1;

  FLASH_EraseInitTypeDef erase = {
      .TypeErase = FLASH_TYPEERASE_PAGES,
      .Banks = FLASH_BANK_1,
      .Page = (FLASH_CONFIG_ADDR + offset - FLASH_BASE) / FLASH_PAGE_SIZE,
      .NbPages = size / FLASH_PAGE_SIZE,
  };
  uint32_t page_error = UINT32_MAX;
  if (HAL_FLASH_Unlock() != HAL_OK)
    return -1;

  HAL_StatusTypeDef status = HAL_FLASHEx_Erase(&erase, &page_error);
  return end_operation(status == HAL_OK && page_error == UINT32_MAX, size);
}

const struct fal_flash_dev config_store_data = {
    .name = "stm32g431",
    .addr = 0x0801F000,
    .len = FAL_CONFIG_SIZE,
    .blk_size = FLASH_PAGE_SIZE,

    .ops = {
        .init = NULL,
        .read = flash_read,
        .write = flash_write,
        .erase = flash_erase,
    },

    .write_gran = FDB_WRITE_GRAN,
};
