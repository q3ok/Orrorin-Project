# AI Assistant Instructions (Orrorin Robotic Arm Controller)

This project is an Arduino-based servo controller (e.g., for a robotic arm), controlled by G-code commands via a serial port.

## Architecture and File Structure
- **Main Logic**: The `Orrorin.ino` file is just a wrapper for the Arduino IDE. All main code is located in `Orrorin_main.cpp`.
- **Configuration**: Always use `Configuration.h` to manage hardware settings (pins, angle limits, number of servos, communication speed).
- **Command Parsing**: The `Command.cpp` and `Command.h` files are responsible for breaking down strings from the serial port into instructions and parameters.

## Key Patterns and Conventions
- **Non-blocking Servo Movement**: **Never** use `delay()` to control movement in the main loop. Instead, use `servoRequestPos(servo, pos)` to set the target. The `servoTick()` function in `Orrorin_main.cpp` smoothly and asynchronously updates servo positions based on `SERVO_REACTION_TIME`.
- **Serial Communication**:
  - Always confirm successful command execution by sending `Serial.println("ok")`.
  - Log errors in the format: `Serial.println("<COMMAND>: <Error description>")` (e.g., `Serial.println("G1: This move is not allowed")`).
- **Sequence Management**: Playing saved moves (`playSaved`) uses `millis()` for non-blocking timing (`savedMovesDelay`). Maintain this pattern when adding new time-based features.

## Development and Adding Features
- To add a new G-code/M-code command, add a new `else if (cmd->getInstruction() == "X...")` block in the `loop()` function in the `Orrorin_main.cpp` file.
- Remember that servos are 0-indexed. The gripper is assigned a constant index `SERVO_GRIPPER_NO` (defined in `Configuration.h`).
