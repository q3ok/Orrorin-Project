# Orrorin Robotic Arm Controller

Orrorin is a lightweight G-code-like servo controller for Arduino-based robotic arms (or any project driven by multiple servos).

It was originally tested on **Arduino Nano** with 4 servos, but the design is generic and configurable.

## Features

- Control multiple servos over serial port
- Smooth non-blocking movement between current and requested position
- Home position support
- Gripper shortcuts
- Save/play simple movement sequences
- Plain-text protocol with `ok` responses for host-side integration

## Project structure

- `Orrorin/Orrorin.ino` - Arduino IDE entry file (wrapper)
- `Orrorin/Orrorin_main.cpp` - main logic and command handling
- `Orrorin/Configuration.h` - hardware and protocol configuration
- `Orrorin/Command.h`, `Orrorin/Command.cpp` - command parsing helpers

## Configuration

Edit `Orrorin/Configuration.h`:

- `SERIAL_SPEED` - serial baud rate
- `SERVO_COUNT` - number of controlled servos
- `SERVO_PORT` - pin list (must match `SERVO_COUNT`)
- `SERVO_MIN_POS` / `SERVO_MAX_POS` - per-servo safety limits
- `SERVO_DEFAULT_POS` - startup/home position
- `SERVO_GRIPPER_NO` - index of the gripper servo
- `SERVO_MOTION_TICK_MS` - trapezoid profile update period
- `SERVO_MAX_SPEED_DEG_PER_S` - base max speed
- `SERVO_ACCEL_DEG_PER_S2` - base acceleration/deceleration
- `SERVO_PROFILE_*` - startup/runtime speed profile presets (`safe`, `normal`, `fast`)
- `SERVO_TIME_SYNC_DEFAULT` - enable/disable multi-axis time synchronization at startup

> Servo indexing is **0-based**.

## Serial protocol

- One command per line (`\n` terminated)
- Responses:
  - Success: `ok` (or `ok ...` for data commands)
  - Error: `<COMMAND>: <description>`

## Command reference

### Motion

- `G0 A [B C ...]`
  - Set servo angles in order:
    - servo 0 -> `A`
    - servo 1 -> `B`
    - etc.
  - Extra values beyond configured servo count are ignored.

- `G1 X Y`
  - Set servo `X` to angle `Y` (within configured min/max range).

- `G28`
  - Move all servos to default/home position.

### Control

- `M0`
  - Emergency halt: detaches all servos and stops firmware loop permanently.
  - Device reset/power cycle is required after this command.

- `M10`
  - Open gripper (`SERVO_GRIPPER_NO` -> max position).

- `M11`
  - Close gripper (`SERVO_GRIPPER_NO` -> min position).

- `M201 P`
  - Set motion speed profile at runtime:
    - `0` = safe
    - `1` = normal
    - `2` = fast
  - Returns: `ok PROFILE:<id>`

- `M202`
  - Return current motion profile and internal scaled limits.

- `M203 X`
  - Set multi-axis time synchronization mode:
    - `0` = off (each axis uses its own full profile limits)
    - `1` = on (axes are scaled to finish together)
  - Returns: `ok TIME_SYNC:<0|1>`

- `M204`
  - Return current multi-axis time synchronization mode.

### Status

- `M114`
  - Return current servo positions.

- `M115`
  - Return firmware/protocol version string.

### Sequence

- `S0`
  - Save current pose as next sequence step.

- `S1`
  - Print full saved sequence as `G0 ...` lines.

- `S2`
  - Remove last saved sequence step.

- `S9`
  - Toggle play/pause saved sequence.
  - If sequence is empty, returns an error.

## Quick example

```text
M115
M201 0
M203 1
G28
G1 0 90
G1 1 60
M201 2
M114
S0
G0 100 80 120 30
S0
S9
```

## Notes for host software

- Movement is asynchronous and smoothed in the main loop (`servoTick()`), so angle changes are not instant.
- Motion uses a trapezoidal profile (acceleration / constant speed / deceleration).
- Time sync is open-loop: completion time is estimated from requested positions and profile limits (no encoder feedback required).
- `M114` reports current position, not target position.
- Commands are parsed from text; always send clean, line-terminated input.
- Unknown commands return `<COMMAND>: Unknown command`.

## Safety notes

- Set realistic min/max servo limits in `Configuration.h` before running on hardware.
- Keep power supply and ground wiring correct for all servos.
- Treat `M0` as a hard-stop command.
