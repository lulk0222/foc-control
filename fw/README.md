# STM32G431CB firmware

[Build from the repository root](../README.md#build) or run the commands below from `fw/`.
The STM32F446RE bootloader in `bootloader/` is separate from this build.

## Environment

With direnv enabled, the project shell starts automatically. You can also start it manually.

```sh
nix-shell ../shell.nix
```

The shell initializes the FlashDB, STM32CubeG4, and FreeRTOS submodules in `third_party/`.
For a manual checkout, run `git submodule update --init --recursive` from the repository root.

## Board and PID settings

After editing [config.toml](config/config.toml), regenerate the header before building.

```sh
python3 config/gen_config.py config/config.toml config/config.h
```

FlashDB stores PID gains in the last 4 KiB of flash (pages 62 and 63).
Initialization can format pages with invalid headers. If initialization fails, startup stops before PWM starts.

Each loop loads its own saved gains or falls back to the `[pid]` defaults.
Id and Iq share defaults but use separate keys. [CAN reads](embed/CAN.md#read) return the active gains.
[Saving gains](embed/CAN.md#write) requires PWM to be off.

## Build

```sh
cmake --fresh -S embed -B embed/build -G Ninja \
  -DCMAKE_SYSTEM_NAME=Generic \
  -DCMAKE_C_COMPILER=arm-none-eabi-gcc \
  -DCMAKE_CXX_COMPILER=arm-none-eabi-g++ \
  -DCMAKE_ASM_COMPILER=arm-none-eabi-gcc \
  -DCMAKE_TRY_COMPILE_TARGET_TYPE=STATIC_LIBRARY
cmake --build embed/build --parallel
```

`--fresh` resets the CMake cache. For later builds, repeat only the last command.
The build creates `luz.elf`, `luz.hex`, and `luz.bin` in `embed/build/`.

## Flash

**The shaft can move during calibration on every power-up and reset.**
After successful calibration and valid sensor readings, the firmware attempts to enable PWM once.

Connect the probe to SWDIO, SWCLK, GND, and VTref. Power the board.

### J-Link

```sh
cmake --build embed/build --target flash
```

The target builds the firmware and runs [flash.jlink](embed/platform/stm32g4/flash.jlink) with JLinkExe.

### ST-Link

```sh
openocd -f interface/stlink.cfg -f target/stm32g4x.cfg \
  -c "program embed/build/luz.elf verify reset exit"
```

## Check CAN communication

Set `can0` to **500 kbit/s**. The legacy `test/bring_up_can.sh` script sets 1 Mbit/s.
Close the interactive menu before sending individual requests.

```sh
ip -details link show can0
python3 test/can_test_encoder.py calibration
python3 test/can_test_encoder.py pid iq
python3 test/can_test_encoder.py targets
```

These requests return one, two, and three [CAN frames](embed/CAN.md), respectively.
Check for `motor.running=1` before sending setpoints.

Run `python3 test/can_test_encoder.py` to open the menu. An asterisk marks changed gains.
With the input field empty, press `S` to save the selected PID or `S` then `A` within half a second to save all changes.
Press `Esc` to cancel before the first write. A timeout leaves the last write unconfirmed.

## Host tests

```sh
python3 embed/tests/test_can_readback.py
bash embed/tests/test_storage.sh
```
