#pragma once

extern const struct fal_flash_dev config_store_data;

#define FAL_PRINTF(...) ((void)0)
#define FAL_PART_HAS_TABLE_CFG
#define FAL_FLASH_DEV_TABLE {&config_store_data}
#define FAL_CONFIG_SIZE 4096U
// The driver addresses CONFIG directly, so the partition starts at offset zero.
#define FAL_PART_TABLE {{FAL_PART_MAGIC_WORD, "settings", "stm32g431", 0, FAL_CONFIG_SIZE, 0}}
