// Run on Linux with bash tests/test_storage.sh.
#include "storage.h"
#include "pid.h"
#include "storage_hw.h"
#include "stm32g4xx_hal.h"
#include <assert.h>
#include <string.h>
#include <sys/mman.h>

__asm__(".global _config_start, _config_end\n"
        "_config_start = 0x0801f000\n"
        "_config_end = 0x08020000\n");

static int unlocked, writes, fail;

HAL_StatusTypeDef HAL_FLASH_Unlock(void)
{
  assert(!unlocked);
  unlocked = 1;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_FLASH_Lock(void)
{
  assert(unlocked);
  unlocked = 0;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_FLASH_Program(uint32_t type, uint32_t addr, uint64_t data)
{
  assert(unlocked && type == FLASH_TYPEPROGRAM_DOUBLEWORD);
  assert(addr >= 0x0801f000 && addr < 0x08020000 && addr % 8 == 0);
  ++writes;
  if (fail)
    return HAL_ERROR;
  memcpy((void *)(uintptr_t)addr, &data, sizeof(data));
  return HAL_OK;
}

HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *erase, uint32_t *error)
{
  assert(unlocked && erase->TypeErase == FLASH_TYPEERASE_PAGES && erase->Banks == FLASH_BANK_1);
  assert(erase->Page >= 62 && erase->Page <= 63 && erase->NbPages <= 64 - erase->Page);
  *error = UINT32_MAX;
  memset((void *)(FLASH_BASE + erase->Page * FLASH_PAGE_SIZE), 0xff, erase->NbPages * FLASH_PAGE_SIZE);
  return HAL_OK;
}

int main(void)
{
  void *base = (void *)0x0801f000;
  assert(mmap(base, 4096, PROT_READ | PROT_WRITE, MAP_ANONYMOUS | MAP_PRIVATE | MAP_FIXED_NOREPLACE, -1, 0) == base);
  uint8_t data[16] = {1, 2, 3, 4, 255, 255, 255, 255, 9}, out[16];
  assert(flash_read(-1, out, 1) == -1 && flash_read(4095, out, 2) == -1);
  assert(flash_read(0, NULL, 1) == -1 && flash_read(1, out, SIZE_MAX) == -1);
  assert(flash_write(1, data, 8) == -1 && flash_write(0, data, 7) == -1);
  assert(flash_write(4088, data, 16) == -1 && flash_write(0, NULL, 8) == -1);
  assert(flash_erase(1, 2048) == -1 && flash_erase(0, 0) == -1 && flash_erase(2048, 4096) == -1);
  assert(flash_erase(0, 4096) == 4096 && !unlocked);
  assert(flash_write(4080, data, 16) == 16 && writes == 2 && !unlocked);
  assert(flash_read(4080, out, 16) == 16 && !memcmp(data, out, 16));
  assert(flash_write(4072, data, 16) == -1 && writes == 2);
  assert(flash_erase(0, 2048) == 2048 && ((uint8_t *)base)[4080] == 1);
  assert(flash_erase(2048, 2048) == 2048 && ((uint8_t *)base)[4080] == 255);
  fail = 1;
  assert(flash_write(0, data, 8) == -1 && writes == 3 && !unlocked);
  fail = 0;

  pid_coef_t p = {0};
  assert(!storage_write("pid", &p, sizeof(p)));
  assert(storage_init());
  assert(!storage_read("pid", &p, sizeof(p)));
  assert(!storage_write("", &p, sizeof(p)));
  assert(!storage_write("pid", NULL, sizeof(p)));
  assert(!storage_write("pid", &p, SIZE_MAX));

  // Keep a second key across repeated sector changes.
  const int8_t sign = -1;
  assert(storage_write("sign", &sign, sizeof(sign)));
  for (int i = 0; i < 1000; ++i)
  {
    p = (pid_coef_t){i, 0.1f, 0.0f};
    assert(storage_write("pid", &p, sizeof(p)));
    if (i % 25 == 24)
      assert(storage_init());
    pid_coef_t saved;
    assert(storage_read("pid", &saved, sizeof(saved)));
    assert(saved.kp == i && saved.ki == 0.1f && saved.kd == 0);
  }
  int8_t saved_sign = 0;
  assert(!storage_read("pid", &saved_sign, sizeof(saved_sign)) && saved_sign == 0);
  assert(storage_read("sign", &saved_sign, sizeof(saved_sign)) && saved_sign == sign);
  assert(!unlocked);
}
