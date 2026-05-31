# Project Structure

## Main Firmware

`src/main.ino` is now a short module index. The split files under `src/modules/` keep the original function names, global variables, serial protocols, and runtime behavior. They contain these feature areas:

- I2C device scan, RTC polling, and OLED rendering
- Motor profile setup and chassis movement helpers
- 8-channel IR line tracking
- OpenMV node parsing and navigation decisions
- Ultrasonic obstacle and arch detection
- LoRa fixed-frame sending
- Arduino `setup()` and `loop()`

The module files are included in the original dependency order. That keeps direct function calls and globals working exactly as they did in the single-file version.

## Driver Module

`lib/motor_iic/` is a PlatformIO library. Any sketch can call the existing functions directly:

- `IIC_Motor_Init()`
- `Set_motor_type()`
- `control_speed()`
- `control_pwm()`
- `Read_10_Enconder()`
- `Read_ALL_Enconder()`

## Motor Test

`tools/motor_driver_test/motor_driver_test.cpp` keeps the motor-only test source in the same VS Code folder. It is kept out of `src/` so it does not conflict with PlatformIO's Arduino `.ino` preprocessing for the main firmware.

## Auxiliary Firmware

`firmware/openmv/main.py` is the OpenMV script. Upload it to the OpenMV board separately from PlatformIO.

## Legacy Copies

`legacy/arduino_ide/` keeps untouched copies of the old Arduino IDE layout so the original files remain easy to compare.

`legacy/original_codes/` keeps the full original `codes/` folder, including the old VS Code settings and task document.
