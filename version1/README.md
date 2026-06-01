# TDPS Car PlatformIO Project

This folder has been reorganized as a PlatformIO project for the Nucleo-F411RE line-following car.

## Build Environments

- `car_main`: main car firmware, copied from the original `11101.ino`

## Directory Layout

- `src/main.ino`: main controller firmware index
- `src/modules/`: main firmware split by function area
- `lib/motor_iic/`: reusable I2C motor driver module
- `tools/motor_driver_test/motor_driver_test.cpp`: motor-only test source kept in the same VS Code folder
- `firmware/openmv/main.py`: OpenMV camera script
- `docs/`: project notes and original README
- `datasheets/`: hardware manuals and vendor reference code
- `legacy/arduino_ide/`: untouched Arduino IDE copies of the original sketches
- `legacy/original_codes/`: the original `codes/` folder, kept for comparison

## Common Commands

```bash
pio run -e car_main
pio run -e car_main -t upload
pio device monitor -b 115200
```

## Main Firmware Modules

- `00_config_state.hpp`: constants, route tables, global runtime state
- `10_i2c_rtc.hpp`: I2C scan helpers and DS3231 clock polling
- `20_oled_display.hpp`: SSD1306 drawing and display rendering
- `30_status_led.hpp`: board status LED
- `40_motor_motion.hpp`: motor profile and chassis motion helpers
- `50_line_math.hpp`: line-following PID and sensor pattern table
- `60_ir_input.hpp`: IR sensor I2C/UART input
- `70_navigation_ultrasonic.hpp`: route actions, ultrasonic, obstacle decisions
- `80_lora_vision.hpp`: LoRa reporting and OpenMV frame parsing
- `90_debug_commands.hpp`: serial debug commands
- `91_line_walking.hpp`: main line-following controller
- `92_encoder_debug.hpp`: encoder debug output
- `99_app_lifecycle.hpp`: Arduino `setup()` and `loop()`

## Hardware Target

- Board: `nucleo_f411re`
- Framework: Arduino STM32
- Upload: ST-LINK
- Serial monitor baud: `115200`
