# FOC Control · alpha-0.1.0

FOC Control aims to provide portable field-oriented control (FOC) for electric motors.
The STM32G431CB firmware supports current, torque, velocity, and position control with 20 kHz SVPWM.

## Dependencies

On x86-64 Linux, install [Nix](https://nixos.org/download/) and [direnv](https://direnv.net/docs/installation.html).
[Enable the direnv shell hook](https://direnv.net/docs/hook.html), then run the commands below from the repository root.
The Nix shell sets up the Arm toolchain, Git submodules, and Python environment.

## Build

```sh
direnv allow
cmake -S fw/embed -B fw/embed/build
cmake --build fw/embed/build --parallel
```

Build outputs in `fw/embed/build/` include `luz.elf`, `luz.hex`, and `luz.bin`.

## Flash with J-Link

**The shaft can move during calibration on every power-up and reset.**

```sh
cmake --build fw/embed/build --target flash
```

[Flash with ST-Link](fw/README.md#st-link) · [Check CAN](fw/README.md#check-can-communication) · [CAN frames](fw/embed/CAN.md) · [Board and PID settings](fw/config/config.toml)

## MCU support

| MCU | FOC port | CORDIC | Classic CAN | CAN FD | FreeRTOS | PID in flash |
|---|---|:---:|:---:|:---:|:---:|:---:|
| STM32G431CB | Implemented | ✓ | ✓ | ○ | ✓ | ✓ |
| STM32G474RE | Candidate | ○ | ○ | ○ | — | — |
| STM32F446RE | Candidate | — | ○ | — | — | — |

✓ Used by the firmware · ○ Available in hardware but unused · — No support in this port

The STM32G431CB port uses a DRV8313 driver, an AS5048 encoder, and FDCAN1 in Classic CAN mode at 500 kbit/s.

## Repository structure

| Directory | Contents |
|---|---|
| [`fw/`](fw/) | Firmware and [block diagram](fw/motor.png) |
| [`fw/config/`](fw/config/) | Board settings and TOML-to-C header generator |
| [`fw/embed/`](fw/embed/) | CMake project, control loops in `src/`, and headers in `inc/` |
| [`fw/embed/platform/`](fw/embed/platform/) | MCU drivers, startup code, and linker scripts |
| [`fw/embed/sensors/`](fw/embed/sensors/) | Sensor drivers, including the AS5048 SPI encoder |
| [`fw/embed/tests/`](fw/embed/tests/) | Firmware tests that run on a host PC |
| [`fw/test/`](fw/test/) | CAN client and board checks |
| [`fw/bootloader/`](fw/bootloader/) | Legacy STM32F446RE bootloader |
| [`fw/third_party/`](fw/third_party/) | STM32CubeG4, FreeRTOS, and FlashDB submodules |
| [`hw/`](hw/) | KiCad schematic and PCB layout |
| [`hw/gerber/`](hw/gerber/) | Gerber files, drill files, and parts list |
| [`hw/jlcpcb/`](hw/jlcpcb/) | JLCPCB fabrication and assembly files |

## TODO

- [x] Run FOC with FreeRTOS on STM32G431CB.
- [ ] Support multiple drive addresses on one CAN bus.
- [ ] Port the bootloader to STM32G431CB.
- [ ] Build the firmware and run tests in CI.
- [ ] Generate `config.h` from `config.toml` during the CMake build.
- [ ] Evaluate porting another motor control protocol.
- [ ] Stop the drive on CAN timeout.

## License

Original firmware code uses the [MIT License](LICENSE). Hardware designs use [CERN-OHL-S 2.0](hw/LICENSE).
Third-party components retain their own licenses.
