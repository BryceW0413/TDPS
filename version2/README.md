# TDPS Version 2 PlatformIO Project

This folder contains the Version 2 Nucleo-F411RE line-following car firmware, organized as a PlatformIO project.

## Build

```bash
pio run -e car_main
pio run -e car_main -t upload
pio device monitor -b 115200
```

## Directory Layout

- `src/main.ino`: main firmware index
- `src/modules/`: main firmware split by function area
- `lib/motor_iic/`: motor board driver API; current version sends chassis commands over UART
- `firmware/openmv/main.py`: OpenMV camera script
- `tools/motor_driver_test/motor_driver_test.cpp`: motor-only test source kept in this folder
- `docs/`: structure notes and original README
- `legacy/original_codes/`: original Arduino IDE files and reference/test sketches

## Main Firmware Modules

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

## Runtime Flow

```text
setup()
  -> initialize debug serial, motor UART, I2C, IR, OpenMV, LoRa, ultrasonic pins

loop()
  -> Vision_Poll()
  -> Poll_RTC()
  -> Poll_Debug_Command()
  -> Navigator_Poll_Obstacle_Decision()
  -> LineWalking()
  -> Poll_Arch_LoRa()
  -> Poll_LoRa_Burst()
  -> Motor_UART_Poll()
  -> Display_Render()
  -> Update_Comm_Status_LED()
```

## Pin Notes

- Debug UART stays on `Serial` for USB/ST-LINK monitor output.
- Chassis motor UART uses `PA12` as RX and `PA11` as TX.
- IR remains on the I2C bus by default, so chassis traffic no longer shares the IR I2C bus.
