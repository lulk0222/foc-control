#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")/.."
fdb=../third_party/FlashDB
drivers=../third_party/STM32CubeG4/Drivers
out=$(mktemp -d)
trap 'rm -rf "$out"' EXIT

"${CC:-cc}" -O2 -no-pie -DSTM32G431xx -DFDB_USING_NATIVE_ASSERT \
  -Wno-int-to-pointer-cast -Wno-pointer-to-int-cast \
  -Iinc -Iplatform/stm32g4/inc -I"$fdb/inc" -I"$fdb/port/fal/inc" \
  -I"$drivers/CMSIS/Core/Include" -I"$drivers/CMSIS/Device/ST/STM32G4xx/Include" \
  -I"$drivers/STM32G4xx_HAL_Driver/Inc" \
  tests/test_storage.c src/storage.c platform/stm32g4/src/storage.c \
  "$fdb"/src/{fdb,fdb_utils,fdb_kvdb}.c "$fdb"/port/fal/src/{fal,fal_flash,fal_partition}.c \
  -o "$out/test_storage"
"$out/test_storage"
