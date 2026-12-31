#pragma once
#include <stddef.h>
#include <stdint.h>

// Byte offsets from CONFIG. Return the byte count or -1 on error.
int flash_read(long offset, uint8_t *buf, size_t size);
int flash_write(long offset, const uint8_t *buf, size_t size);
int flash_erase(long offset, size_t size);
