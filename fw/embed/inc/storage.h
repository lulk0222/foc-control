#pragma once
#include <stdbool.h>
#include <stddef.h>

// Call from the main loop with PWM stopped. Initialization may format CONFIG.
bool storage_init(void);
// Reads require an exact size match. Values are stored as bytes.
bool storage_read(const char *key, void *data, size_t size);
bool storage_write(const char *key, const void *data, size_t size);
