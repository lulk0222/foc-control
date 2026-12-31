#!/bin/sh
set -eu
fw_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_build_dir=$(mktemp -d)
trap 'rm -rf "$test_build_dir"' EXIT HUP INT TERM
"${CC:-cc}" -std=c11 -DSTM32G431xx -Wno-int-to-pointer-cast -Wno-pointer-to-int-cast \
  -I"$fw_dir/embed/platform/stm32g4/inc" -I"$fw_dir/embed/inc" -I"$fw_dir/config" \
  -I"$fw_dir/third_party/STM32CubeG4/Drivers/CMSIS/Core/Include" \
  -I"$fw_dir/third_party/STM32CubeG4/Drivers/CMSIS/Device/ST/STM32G4xx/Include" \
  -I"$fw_dir/third_party/STM32CubeG4/Drivers/STM32G4xx_HAL_Driver/Inc" \
  "$fw_dir/test/test_drv8313_gpio.c" -o "$test_build_dir/test_drv8313_gpio"
"$test_build_dir/test_drv8313_gpio"
