# CAN frame format

Classic CAN · 500 kbit/s · standard 11-bit ID · node `0xA0`

```text
         ┌─────────── ID (11 bits) ─────────┬─────────┬───────────────┐
         │ Command [10:8] │ Address [7:0]   │ DLC     │ DATA          │
         ├────────────────┼─────────────────┼─────────┼───────────────┤
Request  │      1–7       │       A0        │ 1,2,4,6 │ Payload       │
Reply    │       0        │       A0        │ 8       │ Zero-padded   │
         └────────────────┴─────────────────┴─────────┴───────────────┘
```

IDs and byte literals are hexadecimal. Multibyte values use little-endian byte order.
`f32` is a 32-bit float. `u16` is an unsigned 16-bit integer.

| PID byte | `00` | `01` | `02` | `03` |
|---|---|---|---|---|
| Loop | Id | Iq | Velocity | Position |

## Read

Every request has DLC 1. Each reply column represents one 8-byte frame with ID `0A0`.
Wait for the full reply before the next request. Unused bytes are zero.

| ID | DATA | Data returned | Frame 1 | Frame 2 | Frame 3 |
|---|---|---|---|---|---|
| `1A0` | `00` | Velocity (rad/s) | `speed` | — | — |
| `2A0` | `00` | Multi-turn position (rad) | `angle` | — | — |
| `4A0` | `00` | Phase currents (A) | `Ia Ib` | `Ic` | — |
| `6A0` | `PID` | Active gains | `06 PID 00 00 Kp` | `Ki Kd` | — |
| `6A0` | `FF` | Setpoints | `06 FF mode FOC target` | `speed_ref Id_ref` | `Iq_ref Kt` |
| `7A0` | `00` | Calibration | `code running peak travel` | — | — |

`PID`, `mode`, `FOC`, `code`, and `running` are one byte each. `peak` is `u16` in mA.
All other named fields are `f32`. The flags `FOC` and `running` indicate active FOC and PWM respectively (`00` off, `01` on).
The turn count resets on restart or after an encoder read error.

### Setpoints

| Mode | `01` Velocity | `02` Position | `03` Torque | `04` Current |
|---|---|---|---|---|
| `target` | rad/s | rad | Iq (A) | Iq (A) |

For torque, multiply `target` by `Kt` (N·m/A) to get N·m.
`speed_ref` is the position loop output in rad/s for mode `02`. `Id_ref` and `Iq_ref` are in amperes.

### Calibration

`travel` is the signed shaft rotation in radians, or `NaN` if a reading is missing.

| Code | Result | Code | Result | Code | Result |
|---|---|---|---|---|---|
| `00` | Not run | `03` | PWM error | `06` | Encoder error or timeout |
| `01` | Passed | `04` | ADC error or timeout | `07` | Travel outside tolerance |
| `02` | Invalid settings | `05` | Overcurrent | `08` | Return position error |

## Write

| ID | DLC | DATA | Value |
|---|---:|---|---|
| `1A0` | 4 | `f32` | Velocity, ±5 rad/s |
| `2A0` | 4 | `f32` | Absolute position, ±2π rad |
| `3A0` | 4 | `f32` | Torque, ±0.255 N·m at Kt = 0.25 N·m/A |
| `4A0` | 4 | `f32` | Iq, ±1.02 A |
| `5A0` | 1 | `01` | Save active mode gains to flash |
| `5A0` | 2 | `01 PID` | Save one loop to flash |
| `6A0` | 6 | `PID mask f32` | One nonnegative gain |

The one-byte mask selects `01` for Kp, `02` for Ki, or `04` for Kd (Id and Iq only).
Gain and setpoint writes have no reply. Setpoints require `running = 1`.
All writes require finite values within the listed limits.

**The last setpoint remains active if CAN communication stops.** A zero setpoint leaves PWM enabled.

### Save reply

Saving requires PWM off. In current and torque modes, `5A0#01` saves both Id and Iq.

| ID | DLC | DATA | Status byte |
|---|---:|---|---|
| `0A0` | 8 | `05 status 00 00 00 00 00 00` | `00` saved · `01` PWM active · `02` invalid mode or write error |

## Examples

| Read | Write |
|---|---|
| `2A0#00` — read position | `2A0#00000000` — set position to 0 rad |
| `6A0#01` — read Iq gains | `6A0#010100004040` — set Iq Kp to 3 |
