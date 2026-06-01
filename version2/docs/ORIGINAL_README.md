# Nucleo-F411RE + OpenMV Node Navigation (Arduino IDE)

This project runs a line-following car with:

- 8-channel IR tracking for line-holding, short loss recovery, and off-track protection
- OpenMV node recognition for route decisions at checkpoints 1..12
- LoRa fixed-mode UART uplink at the two arch markers
- Left/right ultrasonic obstacle detection at node 10
- DS3231 real-time clock and SSD1306 OLED status display

## Key Files

- `111.ino`: main control loop, IR tracking, node navigation, LoRa, RTC, ultrasonic, OLED
- `openmv_main.py`: OpenMV RGB script, geometry-only node detection, event UART output
- `bsp_motor_iic.hpp/.cpp`: motor board I2C driver

## OpenMV UART Protocol

- `$E,START#`
- `$E,FINISH#`
- `$C,HH:MM:SS#`
- `$N,idx,conf#` (`idx` = 1..12)

## Default Pin Mapping (Nucleo-F411RE)

- OpenMV UART:
  - `PA10(D2 RX) <- OpenMV TX`
  - `PA9(D8 TX) -> OpenMV RX`
- LoRa UART:
  - `PA1(A1 RX) <- LoRa TX`
  - `PA0(A0 TX) -> LoRa RX`
- Motor UART:
  - `PA12(RX) <- Motor board TX`
  - `PA11(TX) -> Motor board RX`
- I2C bus:
  - `PB9(D14 SDA)`, `PB8(D15 SCL)`
  - IR + DS3231 + SSD1306 share the same bus; motor board is now moved to UART
- Ultrasonic:
  - Left: `TRIG=PB3(D3)`, `ECHO=PB5(D4)`
  - Up: `TRIG=PB4(D5)`, `ECHO=PB10(D6)`
  - Right: `TRIG=PB6(D10)`, `ECHO=PC7(D9)`

## Main Behavior

- Route default is **Route A** (`ROUTE_MIRROR=false`), Route B by setting `ROUTE_MIRROR=true`.
- `MATCH_MODE=true` (default): if fully off-line for `OFFTRACK_LATCH_MS`, car stops and waits for serial `R`.
- Responsibility split:
  - `IR`: keep the car on the line, recover from short line loss, and stop on unsafe/long loss
  - `OpenMV`: identify nodes and drive route decisions
- Node actions follow:
  - Route A: `S,S,R,S,S,S,R,S,L,OBS,FOLLOW_OBS,ARC`
  - Route B: `S,S,L,S,S,S,L,S,R,OBS,FOLLOW_OBS,ARC`
- LoRa payload format:
  - `HH:MM:SS 017 PS5 MM:SS`
- LoRa fixed-mode UART frame:
  - header `[0x00, 0x01, 10]`
  - payload ASCII text shown above
- Arch trigger:
  - upward ultrasonic average must fall inside `10 cm .. 30 cm`
  - each arch triggers one 3-frame burst
  - total match limit is 2 arch reports
- OLED behavior:
  - start to node 10: English line-follow HUD
  - node 10 onward: radar-like obstacle animation for up to 60 s or until finish

## Debug Switches

- `111.ino`
  - `ENABLE_I2C_SCAN_SERIAL_DEBUG`
  - `ENABLE_ULTRASONIC_SERIAL_DEBUG`
  - `ENABLE_LINE_TRACK_SERIAL_DEBUG`
  - `ENABLE_OPENMV_SERIAL_ECHO`
  - `ENABLE_IR_FRAME_DEBUG_PRINT`
  - `ENABLE_DEBUG_PRINT`
- `openmv_main.py`
  - `ENABLE_DEBUG_DRAW`
  - `ENABLE_USB_DEBUG_PRINT`

## Upload Notes

1. Arduino IDE board package: **STM32 MCU based boards**
2. Board: **Nucleo-64 > Nucleo F411RE**
3. Upload via ST-LINK
4. Serial monitor baud: `115200`
