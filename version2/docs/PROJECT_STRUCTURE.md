# Version 2 Project Structure

`version2` is organized as a PlatformIO project for the Nucleo-F411RE car firmware.

## Main Firmware

`src/main.ino` is a short module index. The split files under `src/modules/` keep the original function names, globals, serial protocols, and runtime behavior.

The module files are included in the original dependency order so direct function calls keep working as they did in the single-file sketch.

## Modules

- `00_config_state.hpp`: constants, route tables, global runtime state
- `10_i2c_rtc.hpp`: I2C scan helpers and DS3231 clock polling
- `20_oled_display.hpp`: SSD1306 drawing and display rendering
- `30_status_led.hpp`: board status LED
- `40_motor_motion.hpp`: motor profile and chassis motion helpers
- `50_line_math.hpp`: line-following PID, curve shaping, and sensor pattern table
- `60_ir_input.hpp`: IR sensor I2C/UART input
- `70_navigation_ultrasonic.hpp`: route actions, ultrasonic, obstacle decisions
- `80_lora_vision.hpp`: LoRa reporting and OpenMV frame parsing
- `90_debug_commands.hpp`: serial debug commands
- `91_line_walking.hpp`: line-following mode helpers and the main line controller
- `92_encoder_debug.hpp`: encoder debug output
- `99_app_lifecycle.hpp`: Arduino `setup()` and `loop()`

## Driver Module

`lib/motor_iic/` keeps the original motor driver function names, but the current implementation sends chassis commands over UART. The active chassis pins are `PA12` RX and `PA11` TX, while USB/ST-LINK `Serial` remains the debug UART.

## Auxiliary Firmware

`firmware/openmv/main.py` is uploaded separately to the OpenMV board.

## Legacy Copies

`legacy/original_codes/` keeps the original Arduino IDE layout and the extra test/reference sketches for comparison.
