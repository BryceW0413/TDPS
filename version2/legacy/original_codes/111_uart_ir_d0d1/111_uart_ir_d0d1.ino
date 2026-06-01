// UART-only variant derived from ../111.ino.
// Purpose: keep the current chassis/navigation logic, but switch the 8-way
// line-tracking module to UART communication on D0(PA3)/D1(PA2).
// Note: D0/D1 typically shares USART2 with the ST-LINK virtual COM port on
// Nucleo-F411RE, so USB Serial debug is disabled in this test build.
#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "bsp_motor_iic.hpp"

// =========================
// User Config (Nucleo-F411RE)
// =========================
// Quick rule:
//   Only modify constants marked with [TUNE-*] during field debugging.
//   Keep logic/state-machine code unchanged unless behavior needs redesign.
constexpr unsigned long DEBUG_SERIAL_BAUD = 115200;
constexpr uint16_t LINE_DEBUG_PRINT_MS = 80;  // [TUNE-DBG-1] serial print interval

// 1:520  2:310  3:TT encoder  4:TT DC reduction  5:L-520
constexpr int MOTOR_TYPE = 2;
constexpr int IRR_SPEED = 130;   // [TUNE-BASE-1] base line-follow speed
constexpr int TURN_SIGN = 1;
constexpr int LEFT_WHEEL_TRIM = 0;   // [TUNE-BASE-1A] + faster left, -slower left
constexpr int RIGHT_WHEEL_TRIM = 0;  // [TUNE-BASE-1B] + faster right, -slower right
constexpr int MIN_ABS_WHEEL_CMD = 0;  // set 450~700 if motor cannot start at low command
constexpr bool ENABLE_MOTOR_BRINGUP_TEST = false;
constexpr int16_t MOTOR_BRINGUP_TEST_CMD = 180;
constexpr uint16_t MOTOR_BRINGUP_TEST_MS = 180;
constexpr uint16_t MOTOR_I2C_SEND_INTERVAL_MS = 25;
constexpr bool ENABLE_STARTUP_SOFT_SPEED = true;  // [TUNE-BASE-2]
constexpr uint16_t STARTUP_SOFT_MS = 1000;        // [TUNE-BASE-3]
constexpr int STARTUP_SOFT_SPEED = 50;            // [TUNE-BASE-4]

// IR input mode: 0 = I2C, 1 = UART
constexpr uint8_t IR_INPUT_MODE = 1;

// IR tracking module over I2C
constexpr uint8_t IR_ADDR = 0x12;
constexpr uint8_t IR_I2C_CALIB_REG = 0x01;
constexpr uint8_t IR_I2C_DIGITAL_REG = 0x30;
constexpr bool IR_DO_STARTUP_CALIBRATION = true;
constexpr uint32_t IR_CALIBRATION_MS = 150;

// IR tracking module over UART
// Nucleo-F411RE:
//   D0 = PA3 = RX
//   D1 = PA2 = TX
constexpr unsigned long IR_UART_BAUD = 115200;
// 0: raw byte bitmask, 1: ASCII "01010101", 2: auto detect
// This UART sketch is intended for common 8-way modules that output either
// ASCII "01010101" or "$D,x1:0,...,x8:1#" frames, so avoid raw-byte fallback.
constexpr uint8_t IR_UART_DECODE_MODE = 1;
constexpr bool IR_BIT_INVERT = false;
constexpr uint32_t IR_DATA_TIMEOUT_MS = 300;
constexpr uint8_t IR_I2C_READ_RETRIES = 2;
constexpr uint32_t I2C_BUS_CLOCK_HZ = 400000;
constexpr uint16_t IR_I2C_POLL_INTERVAL_MS = 10;

constexpr bool ENABLE_DEBUG_PRINT = true;  // D0/D1 uses USART2, so disable USB serial debug in this build
constexpr bool ENABLE_OPENMV_SERIAL_ECHO = false;  // echo only OpenMV->MCU frames to USB serial
constexpr bool ENABLE_LINE_TRACK_SERIAL_DEBUG = false;  // keep 8-channel line-tracking runtime logs
constexpr bool ENABLE_I2C_SCAN_SERIAL_DEBUG = false;  // USB serial shares USART2 with D0/D1 in this build
constexpr bool ENABLE_ULTRASONIC_SERIAL_DEBUG = false;  // print ultrasonic distance info on USB serial
constexpr bool ENABLE_IR_FRAME_DEBUG_PRINT = false;
constexpr bool ENABLE_MOTOR_OUTPUT = true;
constexpr bool ENABLE_COMM_STATUS_LED = true;
constexpr bool ENABLE_RTC_I2C = false;
constexpr bool ENABLE_OLED_DISPLAY = false;
constexpr uint32_t COMM_LED_BLINK_MS = 250;
constexpr bool ENABLE_ENCODER_DEBUG = false;
constexpr uint8_t ENCODER_DEBUG_MODE = 2;  // 1: total  2: 10ms offset

// ------------------------------------------------------------
// [TUNE GROUP V2] OpenMV node-navigation + LoRa + obstacle logic
// OpenMV frame format:
//   $E,START#
//   $E,FINISH#
//   $C,HH:MM:SS#
//   $N,idx,conf#
// ------------------------------------------------------------
constexpr bool ENABLE_OPENMV_VISION = true;          // [TUNE-V2-1]
constexpr unsigned long OPENMV_UART_BAUD = 115200;  // [TUNE-V2-2]
constexpr uint8_t OPENMV_MIN_NODE_CONF = 35;         // [TUNE-V2-3]

constexpr bool ROUTE_MIRROR = false;  // false=Route A, true=Route B
constexpr bool MATCH_MODE = false;    // simplified lost-line mode: do not auto-stop on line loss

constexpr int NAV_STRAIGHT_SPEED =100 ;      // [TUNE-V2-4]
constexpr uint16_t NAV_STRAIGHT_HOLD_MS = 100;  // [TUNE-V2-5]
constexpr int NAV_TURN_SPEED = 48;          // [TUNE-V2-6]
constexpr int NAV_TURN_CMD = 1080;           // [TUNE-V2-7]
constexpr uint16_t NAV_TURN_HOLD_MS = 500;  // [TUNE-V2-8]
constexpr int NAV_ARC_SPEED = 48;           // [TUNE-V2-9]
constexpr int NAV_ARC_BIAS_TURN_CMD = 600;  // [TUNE-V2-10]
constexpr int8_t NAV_ARC_DIR_ROUTE_A = -1;  // [TUNE-V2-11]
constexpr int8_t NAV_ARC_DIR_ROUTE_B = 1;   // [TUNE-V2-12]
constexpr bool ENABLE_PRESTART_FORWARD = true;  // [TUNE-V2-13]
constexpr int PRESTART_FORWARD_SPEED = 50;      // [TUNE-V2-14]
constexpr uint16_t PRESTART_LOST_FORWARD_MS = 200;  // [TUNE-V2-14A]
constexpr uint16_t NODE_ACCEPT_MIN_INTERVAL_MS = 850;  // [TUNE-V2-14]
constexpr uint8_t NODE_ACCEPT_MIN_LINE_COUNT = 5;      // [TUNE-V2-15]
constexpr bool NODE_ACCEPT_REQUIRE_INTERSECTION = true;
constexpr bool NODE_ACCEPT_REQUIRE_BOTH_SIDES = true;  // [TUNE-V2-16]
constexpr uint8_t NODE_ACCEPT_MIN_SIDE_COUNT = 2;      // [TUNE-V2-17]

constexpr char TEAM_NUMBER[] = "017";
constexpr char TEAM_NAME[] = "PS5";
constexpr unsigned long LORA_UART_BAUD = 9600;
constexpr uint8_t LORA_FIXED_TARGET_HIGH = 0x00;
constexpr uint8_t LORA_FIXED_TARGET_LOW = 0x01;
constexpr uint8_t LORA_FIXED_CHANNEL = 10;
constexpr uint8_t LORA_MAX_SEND_COUNT = 2;
constexpr uint8_t LORA_BURST_SENDS = 3;
constexpr uint16_t LORA_BURST_GAP_MS = 100;
constexpr bool ENABLE_ARCH_LORA = true;  // keep upper ultrasonic LoRa trigger enabled
constexpr uint16_t ARCH_TRIGGER_MIN_CM = 10;
constexpr uint16_t ARCH_TRIGGER_MAX_CM = 30;
constexpr uint16_t ARCH_RELEASE_CM = 40;
constexpr uint8_t ARCH_STABLE_HITS = 3;
constexpr uint16_t ARCH_SAMPLE_PERIOD_MS = 80;
constexpr uint32_t ARCH_RECHECK_COOLDOWN_MS = 900;
constexpr uint32_t US_LEFT_TRIG_PIN = PB3;   // D3
constexpr uint32_t US_LEFT_ECHO_PIN = PB5;   // D4
constexpr uint32_t US_UP_TRIG_PIN = PB4;     // D5
constexpr uint32_t US_UP_ECHO_PIN = PB10;    // D6
constexpr uint32_t US_RIGHT_TRIG_PIN = PB6;  // D10
constexpr uint32_t US_RIGHT_ECHO_PIN = PC7;  // D9
constexpr unsigned long US_PULSE_TIMEOUT_US = 8000UL;
constexpr uint8_t US_AVG_SAMPLES = 2;
constexpr uint16_t US_SAMPLE_GAP_MS = 8;
constexpr uint16_t OBSTACLE_DETECT_MIN_CM = 30;
constexpr uint16_t OBSTACLE_DETECT_MAX_CM = 60;
constexpr bool ENABLE_OBSTACLE_NAV = true;  // enable node-10 obstacle decision by left/right ultrasonic
constexpr uint16_t OBSTACLE_SETTLE_MS = 250;
constexpr uint16_t OBSTACLE_RECHECK_MS = 250;
constexpr uint16_t OBSTACLE_PENDING_CANCEL_MS = 700;
constexpr uint16_t US_VALID_MIN_CM = 2;
constexpr uint16_t US_VALID_MAX_CM = 300;
constexpr uint16_t ULTRASONIC_DEBUG_PERIOD_MS = 500;
constexpr uint8_t IR_I2C_ADDR = IR_ADDR;
constexpr uint8_t DS3231_I2C_ADDR = 0x68;
constexpr uint8_t SSD1306_I2C_ADDR = 0x3C;
constexpr uint8_t OLED_WIDTH = 128;
constexpr uint8_t OLED_HEIGHT = 64;
constexpr uint16_t OLED_UPDATE_PERIOD_MS = 200;
constexpr uint32_t RADAR_VIEW_DURATION_MS = 60000UL;
constexpr uint8_t OLED_TEXT_SCALE = 2;
constexpr uint8_t OLED_RADAR_BASE_Y = 58;

// Chassis geometry from original project
constexpr float CAR_APB = 188.0f;  // (228 + 148) / 2

// ------------------------------------------------------------
// [TUNE GROUP A] Core line following (straight + normal curves)
// ------------------------------------------------------------
constexpr bool IR_LINE_IS_ZERO = true;  // true: sensor bit 0 means black line
constexpr int LINE_CENTER_BIAS_X100 = 0;  // [TUNE-A-0] + means target shifts right, - shifts left
constexpr float IRTrack_Trun_KP = 150.0f;  // [TUNE-A-1]
constexpr float IRTrack_Trun_KI = 0.0f;    // [TUNE-A-2]
constexpr float IRTrack_Trun_KD = 10.0f;  // [TUNE-A-3]
constexpr int MAX_TURN_CMD = 500;         // [TUNE-A-4]
constexpr int PD_SPEED_DROP_DIV = 14;      // [TUNE-A-5]
constexpr int PD_SPEED_DROP_MAX = 70;      // [TUNE-A-6]
constexpr int CURVE_SLOW_ERR_X100 = 800;   // [TUNE-A-7]
constexpr int CURVE_SPEED_CAP = 96;        // [TUNE-A-8]
constexpr int STRAIGHT_CENTER_LOCK_ERR_X100 = 160;  // [TUNE-A-8A] when center sensors are solid, small error is treated as centered
constexpr int ZERO_CROSS_DAMP_ERR_X100 = 260;      // [TUNE-A-8B] damp steering when error just crosses the center line
constexpr int ZERO_CROSS_TURN_CAP = 100;           // [TUNE-A-8C] cap steering right after crossing center
constexpr float STRAIGHT_SMALL_ERR_GAIN = 1.30f;   // [TUNE-A-8D] boost small offsets so the car recenters earlier
constexpr float STRAIGHT_LARGE_ERR_GAIN = 0.72f;   // [TUNE-A-8E] compress large offsets to avoid violent steering
constexpr int STRAIGHT_SMALL_TURN_CAP = 220;       // [TUNE-A-8F] cap turn when only slight deviation exists
constexpr int STRAIGHT_MEDIUM_TURN_CAP = 320;      // [TUNE-A-8G] cap turn for medium straight-line correction
constexpr int STRAIGHT_DEADBAND_ERR_X100 = 0;   // [TUNE-A-9] table-based tracking does not use straight deadband
constexpr int STRAIGHT_SOFT_ERR_X100 = 0;      // [TUNE-A-10] table-based tracking does not use soft band
constexpr int STRAIGHT_SOFT_TURN_CMD = 0;      // [TUNE-A-11] table-based tracking does not use soft band
constexpr int STRAIGHT_SOFT_MIN_TURN_CMD = 0;   // [TUNE-A-11A] table-based tracking does not use soft band
constexpr int CURVE_TURN_CMD_MIN = 850;          // [TUNE-A-14] minimum turn authority once curve is detected
constexpr int TRACK_TURN_SLEW_STEP = 45;         // [TUNE-A-15] limit straight-line turn command step to reduce oscillation
constexpr int CURVE_TURN_SLEW_STEP = 180;        // [TUNE-A-16] allow faster turn build-up once clearly in a curve

// ------------------------------------------------------------
// [TUNE GROUP B] Lost-line recovery
// ------------------------------------------------------------
constexpr int CORNER_SPEED = 38;            // [TUNE-B-1] minimum speed floor while tracking
constexpr int LOST_TURN_CMD = 800;          // [TUNE-B-2] turn strength after line loss
constexpr int LOST_SPEED = 10;       // [TUNE-B-3] keep original forward speed after line loss
constexpr int LOST_UNIFORM_SPEED = 10;  // [TUNE-B-4] keep original speed for all-black/all-white loss
constexpr int LOST_UNIFORM_TURN_CMD = 900;  // [TUNE-B-5] turn strength for all-black/all-white loss

constexpr uint8_t IR_NUM = 8;
uint8_t IR_Data_number[IR_NUM] = {0, 0, 0, 0, 0, 0, 0, 0};
HardwareSerial IRSerial(PA3, PA2);  // D0(RX), D1(TX), shared with ST-LINK VCP on Nucleo-F411RE
HardwareSerial VisionSerial(PA10, PA9);  // OpenMV UART, shared with IR UART mode
HardwareSerial LoraSerial(PA1, PA0);     // A1(RX), A0(TX)

enum NavAction : uint8_t {
  NAV_STRAIGHT = 0,
  NAV_LEFT = 1,
  NAV_RIGHT = 2,
  NAV_OBS = 3,
  NAV_FOLLOW_OBS = 4,
  NAV_ARC = 5
};

constexpr uint8_t NAV_NODE_COUNT = 12;
constexpr uint8_t NAV_NODE_START_INDEX = 1;
const NavAction ROUTE_A_ACTIONS[NAV_NODE_COUNT] = {
    // Node 1..12:
    // S, S, R, S, S, S, R, S, L, OBS, FOLLOW_OBS, ARC
    NAV_STRAIGHT, NAV_STRAIGHT, NAV_RIGHT, NAV_STRAIGHT,
    NAV_STRAIGHT, NAV_STRAIGHT, NAV_RIGHT, NAV_STRAIGHT,
    NAV_LEFT, NAV_OBS, NAV_FOLLOW_OBS, NAV_ARC};
const NavAction ROUTE_B_ACTIONS[NAV_NODE_COUNT] = {
    // Mirror profile:
    // S, S, L, S, S, S, L, S, R, OBS, FOLLOW_OBS, ARC
    NAV_STRAIGHT, NAV_STRAIGHT, NAV_LEFT, NAV_STRAIGHT,
    NAV_STRAIGHT, NAV_STRAIGHT, NAV_LEFT, NAV_STRAIGHT,
    NAV_RIGHT, NAV_OBS, NAV_FOLLOW_OBS, NAV_ARC};

enum DisplayMode : uint8_t {
  DISPLAY_LINE_HUD = 0,
  DISPLAY_RADAR_VIEW = 1,
};

enum TrackMode : uint8_t {
  TRACK_MODE_TRACK = 0,
  TRACK_MODE_LOST = 1,
  TRACK_MODE_NAV = 2,
  TRACK_MODE_FINISH = 3,
  TRACK_MODE_OFFTRACK = 4,
  TRACK_MODE_OBS_WAIT = 5,
  TRACK_MODE_WAIT_IR = 6,
  TRACK_MODE_PRESTART = 7,
  TRACK_MODE_ARC = 8
};

enum ObstacleSense : uint8_t {
  OBSTACLE_INVALID = 0,
  OBSTACLE_CLEAR = 1,
  OBSTACLE_HIT = 2
};

bool gVisionEnabled = false;
char gLastVisionEvent[20] = "NONE";
int gLastVisionConf = 0;
uint8_t gLastVisionNodeIdx = 0;
char gCurrentClockHHMMSS[9] = "00:00:00";
char gRtcClockHHMMSS[9] = "00:00:00";
bool gRtcDetected = false;
bool gOledDetected = false;

bool gRaceStarted = false;
uint32_t gRaceStartMs = 0;
bool gRaceFinished = false;

uint8_t gNavLastHandledNode = NAV_NODE_START_INDEX - 1;
uint32_t gLastNodeAcceptedMs = 0;
uint32_t gNavOverrideUntilMs = 0;
int16_t gNavOverrideSpeed = 0;
int16_t gNavOverrideTurn = 0;
uint8_t gNavOverrideMode = 0;  // debug mode tag
bool gNavArcModeActive = false;
int8_t gObstacleDecisionDir = 0;  // -1:left +1:right
bool gObstacleDecisionPending = false;
uint32_t gObstacleRecheckAtMs = 0;
uint32_t gObstaclePendingStartMs = 0;
int8_t gObstacleDisplaySide = 0;  // -1:left obstacle +1:right obstacle

DisplayMode gDisplayMode = DISPLAY_LINE_HUD;
uint32_t gRadarViewStartMs = 0;
char gLineHudState[12] = "STOP";
int16_t gLastAppliedSpeedCmd = 0;
int16_t gLastAppliedTurnCmd = 0;
uint8_t gLastTrackMode = 0;

bool gLoraBurstActive = false;
uint8_t gLoraBurstRemaining = 0;
uint32_t gLoraBurstNextSendMs = 0;
char gLoraBurstPayload[48] = {0};

bool gOfftrackLatched = false;
uint32_t gNoLineStartMs = 0;
bool gNoLineTiming = false;

uint8_t gLoraSentCount = 0;
bool gArchArmed = true;
uint8_t gArchLowHits = 0;
uint8_t gArchHighHits = 0;
uint32_t gArchCooldownUntilMs = 0;
uint8_t gCurrentLineCount = 0;
uint8_t gCurrentLeftSideCount = 0;
uint8_t gCurrentRightSideCount = 0;

int pid_output_IRR = 0;
bool hasValidIrData = false;
uint8_t lastIrRawByte = 0xFF;
uint32_t lastIrDataMs = 0;
uint32_t irI2cReadOkCount = 0;
uint32_t irI2cReadFailCount = 0;
uint32_t irUartReadOkCount = 0;
uint32_t irUartReadFailCount = 0;
uint32_t irUartByteCount = 0;
uint32_t irFrameParseFailCount = 0;
uint32_t gControlStartMs = 0;
uint32_t gLastRtcPollMs = 0;
uint8_t gOledBuffer[OLED_WIDTH * OLED_HEIGHT / 8] = {0};
int16_t gLastMotorCmdM1 = 0;
int16_t gLastMotorCmdM2 = 0;
int16_t gLastMotorCmdM3 = 0;
int16_t gLastMotorCmdM4 = 0;
uint32_t gLastMotorSendMs = 0;
uint32_t gLastIrPollMs = 0;

int16_t Apply_Min_Wheel_Cmd(int value) {
  if (value == 0 || MIN_ABS_WHEEL_CMD <= 0) {
    return static_cast<int16_t>(value);
  }
  const int absV = abs(value);
  if (absV >= MIN_ABS_WHEEL_CMD) {
    return static_cast<int16_t>(value);
  }
  return static_cast<int16_t>(value > 0 ? MIN_ABS_WHEEL_CMD : -MIN_ABS_WHEEL_CMD);
}

bool I2C_Ping(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

void Print_I2C_Scan_Result() {
  if (!(ENABLE_DEBUG_PRINT || ENABLE_I2C_SCAN_SERIAL_DEBUG)) {
    return;
  }
  uint8_t found = 0;
  Serial.println("I2C scan start...");
  for (uint8_t addr = 1; addr < 0x78; addr++) {
    if (I2C_Ping(addr)) {
      found++;
      Serial.print("  found 0x");
      if (addr < 0x10) {
        Serial.print('0');
      }
      Serial.println(addr, HEX);
    }
  }
  Serial.print("I2C devices found: ");
  Serial.println(found);
}

void Print_I2C_Ping_Status() {
  if (!(ENABLE_DEBUG_PRINT || ENABLE_I2C_SCAN_SERIAL_DEBUG)) {
    return;
  }

  const bool motorI2CAckNow = I2C_Ping(Motor_model_ADDR);
  Serial.print("Motor I2C ping 0x");
  if (Motor_model_ADDR < 0x10) {
    Serial.print('0');
  }
  Serial.print(Motor_model_ADDR, HEX);
  Serial.print(": ");
  Serial.println(motorI2CAckNow ? "OK" : "FAIL");

  if (IR_INPUT_MODE == 0) {
    const bool irI2CAckNow = I2C_Ping(IR_I2C_ADDR);
    Serial.print("IR I2C ping 0x");
    if (IR_I2C_ADDR < 0x10) {
      Serial.print('0');
    }
    Serial.print(IR_I2C_ADDR, HEX);
    Serial.print(": ");
    Serial.println(irI2CAckNow ? "OK" : "FAIL");
  }

  const bool rtcAckNow = I2C_Ping(DS3231_I2C_ADDR);
  Serial.print("DS3231 I2C ping 0x");
  Serial.print(DS3231_I2C_ADDR, HEX);
  Serial.print(": ");
  Serial.println(rtcAckNow ? "OK" : "FAIL");

  const bool oledAckNow = I2C_Ping(SSD1306_I2C_ADDR);
  Serial.print("OLED I2C ping 0x");
  Serial.print(SSD1306_I2C_ADDR, HEX);
  Serial.print(": ");
  Serial.println(oledAckNow ? "OK" : "FAIL");
}

bool I2C_Read_Registers(uint8_t addr, uint8_t regAddr, uint8_t *outData, size_t len) {
  if (outData == nullptr || len == 0) {
    return false;
  }

  Wire.beginTransmission(addr);
  Wire.write(regAddr);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  const size_t requested = Wire.requestFrom(static_cast<int>(addr), static_cast<int>(len));
  if (requested != len) {
    return false;
  }

  for (size_t i = 0; i < len && Wire.available(); i++) {
    outData[i] = static_cast<uint8_t>(Wire.read());
  }
  return true;
}

uint8_t BCD_To_Dec(uint8_t value) {
  return static_cast<uint8_t>(((value >> 4) * 10) + (value & 0x0F));
}

bool RTC_Read_Time_String(char *outClock, size_t outSize) {
  if (outClock == nullptr || outSize < 9) {
    return false;
  }

  uint8_t raw[3] = {0};
  if (!I2C_Read_Registers(DS3231_I2C_ADDR, 0x00, raw, sizeof(raw))) {
    return false;
  }

  const uint8_t ss = BCD_To_Dec(raw[0] & 0x7F);
  const uint8_t mm = BCD_To_Dec(raw[1] & 0x7F);
  const uint8_t hh = BCD_To_Dec(raw[2] & 0x3F);
  if (ss > 59 || mm > 59 || hh > 23) {
    return false;
  }

  snprintf(outClock, outSize, "%02u:%02u:%02u", hh, mm, ss);
  return true;
}

void Poll_RTC(uint32_t nowMs) {
  if (!ENABLE_RTC_I2C) {
    return;
  }
  if (gLastRtcPollMs != 0 && (nowMs - gLastRtcPollMs) < 500) {
    return;
  }
  gLastRtcPollMs = nowMs;

  char rtcClock[9] = {0};
  if (RTC_Read_Time_String(rtcClock, sizeof(rtcClock))) {
    gRtcDetected = true;
    strncpy(gRtcClockHHMMSS, rtcClock, sizeof(gRtcClockHHMMSS) - 1);
    gRtcClockHHMMSS[sizeof(gRtcClockHHMMSS) - 1] = '\0';
  }
}

bool OLED_Write_Block(uint8_t control, const uint8_t *data, size_t len) {
  if (data == nullptr || len == 0) {
    return false;
  }

  Wire.beginTransmission(SSD1306_I2C_ADDR);
  Wire.write(control);
  for (size_t i = 0; i < len; i++) {
    Wire.write(data[i]);
  }
  return (Wire.endTransmission() == 0);
}

bool OLED_Write_Command(uint8_t command) {
  return OLED_Write_Block(0x00, &command, 1);
}

bool OLED_Write_Data_Chunk(const uint8_t *data, size_t len) {
  return OLED_Write_Block(0x40, data, len);
}

void OLED_ClearBuffer() {
  memset(gOledBuffer, 0, sizeof(gOledBuffer));
}

void OLED_DrawPixel(int16_t x, int16_t y, bool on = true) {
  if (x < 0 || y < 0 || x >= OLED_WIDTH || y >= OLED_HEIGHT) {
    return;
  }

  const uint16_t index = static_cast<uint16_t>(x + ((y / 8) * OLED_WIDTH));
  const uint8_t bitMask = static_cast<uint8_t>(1U << (y & 0x07));
  if (on) {
    gOledBuffer[index] |= bitMask;
  } else {
    gOledBuffer[index] &= static_cast<uint8_t>(~bitMask);
  }
}

void OLED_DrawLine(int16_t x0, int16_t y0, int16_t x1, int16_t y1) {
  int16_t dx = abs(x1 - x0);
  const int16_t sx = (x0 < x1) ? 1 : -1;
  int16_t dy = -abs(y1 - y0);
  const int16_t sy = (y0 < y1) ? 1 : -1;
  int16_t err = dx + dy;

  while (true) {
    OLED_DrawPixel(x0, y0, true);
    if (x0 == x1 && y0 == y1) {
      break;
    }
    const int16_t e2 = static_cast<int16_t>(2 * err);
    if (e2 >= dy) {
      err += dy;
      x0 += sx;
    }
    if (e2 <= dx) {
      err += dx;
      y0 += sy;
    }
  }
}

const uint8_t *OLED_Font5x7(char c) {
  static const uint8_t kSpace[5] = {0x00, 0x00, 0x00, 0x00, 0x00};
  static const uint8_t kColon[5] = {0x00, 0x36, 0x36, 0x00, 0x00};
  static const uint8_t kDash[5] = {0x08, 0x08, 0x08, 0x08, 0x08};
  static const uint8_t k0[5] = {0x3E, 0x51, 0x49, 0x45, 0x3E};
  static const uint8_t k1[5] = {0x00, 0x42, 0x7F, 0x40, 0x00};
  static const uint8_t k2[5] = {0x62, 0x51, 0x49, 0x49, 0x46};
  static const uint8_t k3[5] = {0x22, 0x41, 0x49, 0x49, 0x36};
  static const uint8_t k4[5] = {0x18, 0x14, 0x12, 0x7F, 0x10};
  static const uint8_t k5[5] = {0x2F, 0x49, 0x49, 0x49, 0x31};
  static const uint8_t k6[5] = {0x3E, 0x49, 0x49, 0x49, 0x32};
  static const uint8_t k7[5] = {0x01, 0x71, 0x09, 0x05, 0x03};
  static const uint8_t k8[5] = {0x36, 0x49, 0x49, 0x49, 0x36};
  static const uint8_t k9[5] = {0x26, 0x49, 0x49, 0x49, 0x3E};
  static const uint8_t kA[5] = {0x7E, 0x11, 0x11, 0x11, 0x7E};
  static const uint8_t kB[5] = {0x7F, 0x49, 0x49, 0x49, 0x36};
  static const uint8_t kC[5] = {0x3E, 0x41, 0x41, 0x41, 0x22};
  static const uint8_t kD[5] = {0x7F, 0x41, 0x41, 0x22, 0x1C};
  static const uint8_t kE[5] = {0x7F, 0x49, 0x49, 0x49, 0x41};
  static const uint8_t kF[5] = {0x7F, 0x09, 0x09, 0x09, 0x01};
  static const uint8_t kG[5] = {0x3E, 0x41, 0x49, 0x49, 0x7A};
  static const uint8_t kH[5] = {0x7F, 0x08, 0x08, 0x08, 0x7F};
  static const uint8_t kI[5] = {0x00, 0x41, 0x7F, 0x41, 0x00};
  static const uint8_t kJ[5] = {0x20, 0x40, 0x41, 0x3F, 0x01};
  static const uint8_t kK[5] = {0x7F, 0x08, 0x14, 0x22, 0x41};
  static const uint8_t kL[5] = {0x7F, 0x40, 0x40, 0x40, 0x40};
  static const uint8_t kM[5] = {0x7F, 0x02, 0x0C, 0x02, 0x7F};
  static const uint8_t kN[5] = {0x7F, 0x04, 0x08, 0x10, 0x7F};
  static const uint8_t kO[5] = {0x3E, 0x41, 0x41, 0x41, 0x3E};
  static const uint8_t kP[5] = {0x7F, 0x09, 0x09, 0x09, 0x06};
  static const uint8_t kQ[5] = {0x3E, 0x41, 0x51, 0x21, 0x5E};
  static const uint8_t kR[5] = {0x7F, 0x09, 0x19, 0x29, 0x46};
  static const uint8_t kS[5] = {0x46, 0x49, 0x49, 0x49, 0x31};
  static const uint8_t kT[5] = {0x01, 0x01, 0x7F, 0x01, 0x01};
  static const uint8_t kU[5] = {0x3F, 0x40, 0x40, 0x40, 0x3F};
  static const uint8_t kV[5] = {0x1F, 0x20, 0x40, 0x20, 0x1F};
  static const uint8_t kW[5] = {0x7F, 0x20, 0x18, 0x20, 0x7F};
  static const uint8_t kX[5] = {0x63, 0x14, 0x08, 0x14, 0x63};
  static const uint8_t kY[5] = {0x03, 0x04, 0x78, 0x04, 0x03};
  static const uint8_t kZ[5] = {0x61, 0x51, 0x49, 0x45, 0x43};

  if (c >= 'a' && c <= 'z') {
    c = static_cast<char>(c - 32);
  }

  switch (c) {
    case '0': return k0;
    case '1': return k1;
    case '2': return k2;
    case '3': return k3;
    case '4': return k4;
    case '5': return k5;
    case '6': return k6;
    case '7': return k7;
    case '8': return k8;
    case '9': return k9;
    case 'A': return kA;
    case 'B': return kB;
    case 'C': return kC;
    case 'D': return kD;
    case 'E': return kE;
    case 'F': return kF;
    case 'G': return kG;
    case 'H': return kH;
    case 'I': return kI;
    case 'J': return kJ;
    case 'K': return kK;
    case 'L': return kL;
    case 'M': return kM;
    case 'N': return kN;
    case 'O': return kO;
    case 'P': return kP;
    case 'Q': return kQ;
    case 'R': return kR;
    case 'S': return kS;
    case 'T': return kT;
    case 'U': return kU;
    case 'V': return kV;
    case 'W': return kW;
    case 'X': return kX;
    case 'Y': return kY;
    case 'Z': return kZ;
    case ':': return kColon;
    case '-': return kDash;
    case ' ': return kSpace;
    default: return kSpace;
  }
}

void OLED_DrawChar(int16_t x, int16_t y, char c, uint8_t scale = 1) {
  const uint8_t *glyph = OLED_Font5x7(c);
  for (uint8_t col = 0; col < 5; col++) {
    for (uint8_t row = 0; row < 7; row++) {
      if ((glyph[col] >> row) & 0x01) {
        for (uint8_t dx = 0; dx < scale; dx++) {
          for (uint8_t dy = 0; dy < scale; dy++) {
            OLED_DrawPixel(x + (col * scale) + dx, y + (row * scale) + dy, true);
          }
        }
      }
    }
  }
}

void OLED_DrawString(int16_t x, int16_t y, const char *text, uint8_t scale = 1) {
  if (text == nullptr) {
    return;
  }
  while (*text != '\0') {
    OLED_DrawChar(x, y, *text, scale);
    x += static_cast<int16_t>(6 * scale);
    text++;
  }
}

bool OLED_Init() {
  if (!ENABLE_OLED_DISPLAY) {
    return false;
  }
  if (!I2C_Ping(SSD1306_I2C_ADDR)) {
    return false;
  }

  const uint8_t initSeq[] = {
      0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40,
      0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x12,
      0x81, 0x7F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6,
      0xAF};

  for (size_t i = 0; i < sizeof(initSeq); i++) {
    if (!OLED_Write_Command(initSeq[i])) {
      return false;
    }
  }

  OLED_ClearBuffer();
  return true;
}

void OLED_Update() {
  if (!gOledDetected) {
    return;
  }

  for (uint8_t page = 0; page < 8; page++) {
    OLED_Write_Command(static_cast<uint8_t>(0xB0 + page));
    OLED_Write_Command(0x00);
    OLED_Write_Command(0x10);

    for (uint8_t col = 0; col < OLED_WIDTH; col += 16) {
      OLED_Write_Data_Chunk(&gOledBuffer[(page * OLED_WIDTH) + col], 16);
    }
  }
}

void Display_Set_Line_Hud_State(const char *stateText) {
  if (stateText == nullptr) {
    return;
  }
  strncpy(gLineHudState, stateText, sizeof(gLineHudState) - 1);
  gLineHudState[sizeof(gLineHudState) - 1] = '\0';
}

void Display_Render_Line_Hud() {
  OLED_DrawString(0, 0, "LINE SENSE", 1);
  OLED_DrawString(0, 14,
                  (gLastTrackMode == TRACK_MODE_LOST) ? "LOST" :
                  ((gLastTrackMode == TRACK_MODE_FINISH || gLastTrackMode == TRACK_MODE_OFFTRACK ||
                    gLastTrackMode == TRACK_MODE_WAIT_IR || gLastTrackMode == TRACK_MODE_OBS_WAIT)
                       ? "STOP"
                       : "TRACK"),
                  2);
  OLED_DrawString(0, 42, gLineHudState, 2);
}

void Display_Render_Radar(uint32_t nowMs) {
  OLED_DrawString(0, 0, "RADAR", 2);

  if (gObstacleDisplaySide == 0) {
    OLED_DrawString(0, 22, "SCANNING", 1);
    const bool sweepRight = ((nowMs / 600UL) % 2UL) == 0UL;
    const int16_t centerX = OLED_WIDTH / 2;
    const int16_t baseY = OLED_RADAR_BASE_Y;
    const int16_t dx = sweepRight ? 26 : -26;
    OLED_DrawLine(centerX, baseY, centerX + dx, baseY - 12);
    return;
  }

  OLED_DrawString(0, 18, gObstacleDisplaySide < 0 ? "OBSTACLE LEFT" : "OBSTACLE RIGHT", 1);

  const float progress = constrain(static_cast<float>(nowMs - gRadarViewStartMs) /
                                       static_cast<float>(RADAR_VIEW_DURATION_MS),
                                   0.0f, 1.0f);
  const float angleDeg = 30.0f * (1.0f - progress);
  const float angleRad = angleDeg * 0.01745329252f;
  const float length = 42.0f;
  const int16_t centerX = OLED_WIDTH / 2;
  const int16_t baseY = OLED_RADAR_BASE_Y;
  const int16_t dir = (gObstacleDisplaySide < 0) ? -1 : 1;
  const int16_t endX = static_cast<int16_t>(centerX + dir * static_cast<int16_t>(roundf(cosf(angleRad) * length)));
  const int16_t endY = static_cast<int16_t>(baseY - static_cast<int16_t>(roundf(sinf(angleRad) * length)));

  OLED_DrawLine(centerX, baseY, endX, endY);

  if (((nowMs / 250UL) % 2UL) == 0UL) {
    for (int8_t dx = -1; dx <= 1; dx++) {
      for (int8_t dy = -1; dy <= 1; dy++) {
        OLED_DrawPixel(endX + dx, endY + dy, true);
      }
    }
  }
}

void Display_Render(uint32_t nowMs) {
  if (!ENABLE_OLED_DISPLAY) {
    return;
  }
  if (!gOledDetected) {
    return;
  }

  static uint32_t lastUpdateMs = 0;
  if ((nowMs - lastUpdateMs) < OLED_UPDATE_PERIOD_MS) {
    return;
  }
  lastUpdateMs = nowMs;

  if (gRaceFinished) {
    gDisplayMode = DISPLAY_LINE_HUD;
    Display_Set_Line_Hud_State("STOP");
  } else if (gDisplayMode == DISPLAY_RADAR_VIEW &&
             (nowMs - gRadarViewStartMs) >= RADAR_VIEW_DURATION_MS) {
    gDisplayMode = DISPLAY_LINE_HUD;
  }

  OLED_ClearBuffer();
  if (gDisplayMode == DISPLAY_RADAR_VIEW) {
    Display_Render_Radar(nowMs);
  } else {
    Display_Render_Line_Hud();
  }
  OLED_Update();
}

void Update_Comm_Status_LED(uint32_t nowMs) {
  if (!ENABLE_COMM_STATUS_LED) {
    return;
  }
#ifdef LED_BUILTIN
  static uint32_t lastToggleMs = 0;
  static bool ledLevel = false;
  if (hasValidIrData) {
    digitalWrite(LED_BUILTIN, HIGH);
    return;
  }
  if (nowMs - lastToggleMs >= COMM_LED_BLINK_MS) {
    lastToggleMs = nowMs;
    ledLevel = !ledLevel;
    digitalWrite(LED_BUILTIN, ledLevel ? HIGH : LOW);
  }
#endif
}

void Set_Motor_Profile(int motorType) {
  if (motorType == 1) {
    Set_motor_type(1);
    delay(100);
    Set_Pluse_Phase(30);
    delay(100);
    Set_Pluse_line(11);
    delay(100);
    Set_Wheel_dis(67.00f);
    delay(100);
    Set_motor_deadzone(1600);
    delay(100);
  } else if (motorType == 2) {
    Set_motor_type(2);
    delay(100);
    Set_Pluse_Phase(20);
    delay(100);
    Set_Pluse_line(13);
    delay(100);
    Set_Wheel_dis(48.00f);
    delay(100);
    Set_motor_deadzone(1300);
    delay(100);
  } else if (motorType == 3) {
    Set_motor_type(3);
    delay(100);
    Set_Pluse_Phase(45);
    delay(100);
    Set_Pluse_line(13);
    delay(100);
    Set_Wheel_dis(68.00f);
    delay(100);
    Set_motor_deadzone(1250);
    delay(100);
  } else if (motorType == 4) {
    Set_motor_type(4);
    delay(100);
    Set_Pluse_Phase(48);
    delay(100);
    Set_motor_deadzone(1000);
    delay(100);
  } else if (motorType == 5) {
    Set_motor_type(1);
    delay(100);
    Set_Pluse_Phase(40);
    delay(100);
    Set_Pluse_line(11);
    delay(100);
    Set_Wheel_dis(67.00f);
    delay(100);
    Set_motor_deadzone(1600);
    delay(100);
  }
}

void car_control_speed(int16_t m1, int16_t m2, int16_t m3, int16_t m4) {
  if (!ENABLE_MOTOR_OUTPUT) {
    return;
  }
  const uint32_t now = millis();
  const bool sameAsLast = (m1 == gLastMotorCmdM1) && (m2 == gLastMotorCmdM2) &&
                          (m3 == gLastMotorCmdM3) && (m4 == gLastMotorCmdM4);
  const bool isStop = (m1 == 0 && m2 == 0 && m3 == 0 && m4 == 0);
  const bool lastWasStop =
      (gLastMotorCmdM1 == 0 && gLastMotorCmdM2 == 0 &&
       gLastMotorCmdM3 == 0 && gLastMotorCmdM4 == 0);

  if ((now - gLastMotorSendMs) < MOTOR_I2C_SEND_INTERVAL_MS &&
      !(isStop && !lastWasStop)) {
    return;
  }

  if (sameAsLast) {
    return;
  }

  control_speed(m1, m2, m3, m4);
  gLastMotorCmdM1 = m1;
  gLastMotorCmdM2 = m2;
  gLastMotorCmdM3 = m3;
  gLastMotorCmdM4 = m4;
  gLastMotorSendMs = now;
}

void Motion_Car_Control(int16_t V_x, int16_t V_y, int16_t V_z) {
  (void)V_y;
  const float speed_fb = static_cast<float>(V_x);
  const float speed_spin = (static_cast<float>(V_z) / 1000.0f) * CAR_APB;

  if (V_x == 0 && V_y == 0 && V_z == 0) {
    car_control_speed(0, 0, 0, 0);
    return;
  }

  int speed_L1_setup = static_cast<int>(speed_fb + speed_spin);
  int speed_L2_setup = static_cast<int>(speed_fb + speed_spin);
  int speed_R1_setup = static_cast<int>(speed_fb - speed_spin);
  int speed_R2_setup = static_cast<int>(speed_fb - speed_spin);

  speed_L1_setup += LEFT_WHEEL_TRIM;
  speed_L2_setup += LEFT_WHEEL_TRIM;
  speed_R1_setup += RIGHT_WHEEL_TRIM;
  speed_R2_setup += RIGHT_WHEEL_TRIM;

  speed_L1_setup = constrain(speed_L1_setup, -1000, 1000);
  speed_L2_setup = constrain(speed_L2_setup, -1000, 1000);
  speed_R1_setup = constrain(speed_R1_setup, -1000, 1000);
  speed_R2_setup = constrain(speed_R2_setup, -1000, 1000);

  speed_L1_setup = Apply_Min_Wheel_Cmd(speed_L1_setup);
  speed_L2_setup = Apply_Min_Wheel_Cmd(speed_L2_setup);
  speed_R1_setup = Apply_Min_Wheel_Cmd(speed_R1_setup);
  speed_R2_setup = Apply_Min_Wheel_Cmd(speed_R2_setup);

  car_control_speed(speed_L1_setup, speed_L2_setup, speed_R1_setup, speed_R2_setup);
}

float g_ir_pid_error_last = 0.0f;
float g_ir_pid_integral = 0.0f;

void PID_IR_Reset() {
  g_ir_pid_error_last = 0.0f;
  g_ir_pid_integral = 0.0f;
}

void PID_IR_Prime(float actual_value) {
  g_ir_pid_error_last = actual_value;
  g_ir_pid_integral = 0.0f;
}

float PID_IR_Calc(float actual_value) {
  const float error = actual_value;
  g_ir_pid_integral += error;

  const float IRTrackTurn = error * IRTrack_Trun_KP +
                            IRTrack_Trun_KI * g_ir_pid_integral +
                            (error - g_ir_pid_error_last) * IRTrack_Trun_KD;
  g_ir_pid_error_last = error;
  return IRTrackTurn;
}

float Build_Track_PID_Input(bool refMatched, int8_t err, int16_t errX100, bool curveMode) {
  float pidInput = refMatched ? static_cast<float>(err)
                              : (static_cast<float>(errX100) / 100.0f);
  if (curveMode) {
    return pidInput;
  }

  if (refMatched) {
    const float absErr = fabsf(pidInput);
    if (absErr <= 2.0f) {
      pidInput *= STRAIGHT_SMALL_ERR_GAIN;
    } else if (absErr >= 8.0f) {
      pidInput *= STRAIGHT_LARGE_ERR_GAIN;
    } else if (absErr >= 5.0f) {
      pidInput *= 0.85f;
    }
    return pidInput;
  }

  const int16_t absErrX100 = abs(errX100);
  if (absErrX100 <= 250) {
    pidInput *= STRAIGHT_SMALL_ERR_GAIN;
  } else if (absErrX100 >= 700) {
    pidInput *= STRAIGHT_LARGE_ERR_GAIN;
  } else if (absErrX100 >= 450) {
    pidInput *= 0.85f;
  }
  return pidInput;
}

bool Reference_Line_Error(uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4,
                          uint8_t x5, uint8_t x6, uint8_t x7, uint8_t x8,
                          int8_t *outErr) {
  if (outErr == nullptr) {
    return false;
  }

  // Reference project pattern table:
  // sensor bit 0 means line detected, 1 means white background.
  if (x1 == 0 && x2 == 0 && x3 == 0 && x4 == 0 && x5 == 0 && x6 == 1 && x7 == 1 && x8 == 1) {
    *outErr = -15;
    return true;
  }
  if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 0 && x6 == 0 && x7 == 0 &&
      x8 == 0) {
    *outErr = 15;
    return true;
  }
  if (x1 == 0 && x2 == 0 && x7 == 0 && x8 == 0) {
    *outErr = 0;
    return true;
  }
  if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 1 && x6 == 1 && x7 == 1 &&
      x8 == 1) {
    *outErr = -1;
    return true;
  }
  if (x1 == 1 && x2 == 1 && x3 == 0 && x4 == 0 && x5 == 1 && x6 == 1 && x7 == 1 &&
      x8 == 1) {
    *outErr = -2;
    return true;
  }
  if (x1 == 1 && x2 == 0 && x3 == 0 && x4 == 1 && x5 == 1 && x6 == 1 && x7 == 1 &&
      x8 == 1) {
    *outErr = -8;
    return true;
  }
  if (x1 == 0 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 1 && x7 == 1 &&
      x8 == 1) {
    *outErr = -10;
    return true;
  }
  if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 0 && x6 == 1 && x7 == 1 &&
      x8 == 1) {
    *outErr = 0;
    return true;
  }
  if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 0 && x6 == 0 && x7 == 1 &&
      x8 == 1) {
    *outErr = 2;
    return true;
  }
  if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 0 && x7 == 0 &&
      x8 == 1) {
    *outErr = 8;
    return true;
  }
  if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 1 && x7 == 1 &&
      x8 == 0) {
    *outErr = 10;
    return true;
  }
  if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 0 && x6 == 1 && x7 == 1 &&
      x8 == 1) {
    *outErr = 0;
    return true;
  }

  return false;
}

uint8_t Sensor_IsOnLine(uint8_t sensorBit) {
  if (IR_LINE_IS_ZERO) {
    return (sensorBit == 0) ? 1 : 0;
  }
  return (sensorBit != 0) ? 1 : 0;
}

int16_t Compute_Fallback_Line_Error_X100(uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4,
                                         uint8_t x5, uint8_t x6, uint8_t x7, uint8_t x8) {
  const uint8_t bits[IR_NUM] = {x1, x2, x3, x4, x5, x6, x7, x8};
  const int16_t weights[IR_NUM] = {-700, -500, -300, -100, 100, 300, 500, 700};

  int32_t weightedSum = 0;
  uint8_t lineCount = 0;

  const uint8_t centerCoreCount = Sensor_IsOnLine(x4) + Sensor_IsOnLine(x5);
  const uint8_t centerWideCount =
      Sensor_IsOnLine(x3) + Sensor_IsOnLine(x4) + Sensor_IsOnLine(x5) + Sensor_IsOnLine(x6);

  for (uint8_t i = 0; i < IR_NUM; i++) {
    if (!Sensor_IsOnLine(bits[i])) {
      continue;
    }
    weightedSum += weights[i];
    lineCount++;
  }

  if (lineCount == 0) {
    return 0;
  }

  int16_t errX100 = static_cast<int16_t>(weightedSum / lineCount);
  errX100 = static_cast<int16_t>(errX100 + LINE_CENTER_BIAS_X100);

  if (centerCoreCount == 2 && abs(errX100) <= 180) {
    return 0;
  }
  if (centerCoreCount >= 1 && centerWideCount >= 2) {
    errX100 = static_cast<int16_t>((errX100 * 2) / 3);
  }

  return errX100;
}

int16_t Limit_Track_Turn_Slew(int16_t targetTurnCmd,
                              int16_t maxStep,
                              bool allowZeroCrossBrake) {
  if (maxStep <= 0) {
    return targetTurnCmd;
  }

  const bool lastWasTrackLike =
      (gLastTrackMode == TRACK_MODE_TRACK || gLastTrackMode == TRACK_MODE_ARC);
  if (!lastWasTrackLike) {
    return targetTurnCmd;
  }

  const bool signChanged =
      ((gLastAppliedTurnCmd < 0 && targetTurnCmd > 0) ||
       (gLastAppliedTurnCmd > 0 && targetTurnCmd < 0));
  if (allowZeroCrossBrake && signChanged) {
    return 0;
  }

  if (targetTurnCmd > gLastAppliedTurnCmd + maxStep) {
    return static_cast<int16_t>(gLastAppliedTurnCmd + maxStep);
  }
  if (targetTurnCmd < gLastAppliedTurnCmd - maxStep) {
    return static_cast<int16_t>(gLastAppliedTurnCmd - maxStep);
  }
  return targetTurnCmd;
}

bool IRI2C_WriteByte(uint8_t regAddr, uint8_t value) {
  Wire.beginTransmission(IR_I2C_ADDR);
  Wire.write(regAddr);
  Wire.write(value);
  return (Wire.endTransmission() == 0);
}

bool IRI2C_ReadByte(uint8_t regAddr, uint8_t *outValue) {
  if (outValue == nullptr) {
    return false;
  }
  for (uint8_t attempt = 0; attempt < IR_I2C_READ_RETRIES; attempt++) {
    Wire.beginTransmission(IR_I2C_ADDR);
    Wire.write(regAddr);
    const uint8_t txStatus = static_cast<uint8_t>(Wire.endTransmission(false));
    if (txStatus == 0) {
      const uint8_t received =
          static_cast<uint8_t>(Wire.requestFrom(static_cast<int>(IR_I2C_ADDR), 1));
      if (received == 1 && Wire.available()) {
        *outValue = static_cast<uint8_t>(Wire.read());
        return true;
      }
    }

    // Fallback for modules that prefer a STOP between register select and read.
    Wire.beginTransmission(IR_I2C_ADDR);
    Wire.write(regAddr);
    if (Wire.endTransmission(true) == 0) {
      const uint8_t received =
          static_cast<uint8_t>(Wire.requestFrom(static_cast<int>(IR_I2C_ADDR), 1));
      if (received == 1 && Wire.available()) {
        *outValue = static_cast<uint8_t>(Wire.read());
        return true;
      }
    }

    delayMicroseconds(250);
  }
  return false;
}

void Apply_IR_Bits(uint8_t raw) {
  lastIrRawByte = raw;
  for (uint8_t i = 0; i < IR_NUM; i++) {
    uint8_t bit = static_cast<uint8_t>((raw >> (7 - i)) & 0x01);
    if (IR_BIT_INVERT) {
      bit ^= 0x01;
    }
    IR_Data_number[i] = bit;
  }
  hasValidIrData = true;
  lastIrDataMs = millis();
  if (IR_INPUT_MODE == 0) {
    irI2cReadOkCount++;
  } else {
    irUartReadOkCount++;
  }
}

bool Read_IR_I2C_Data() {
  uint8_t raw = 0xFF;
  if (!IRI2C_ReadByte(IR_I2C_DIGITAL_REG, &raw)) {
    irI2cReadFailCount++;
    return false;
  }
  Apply_IR_Bits(raw);
  return true;
}

bool Parse_IR_D_Frame(const char *frame, uint8_t *outRaw) {
  if (frame == nullptr || outRaw == nullptr) {
    return false;
  }

  int x1, x2, x3, x4, x5, x6, x7, x8;
  const int matched = sscanf(
      frame,
      "$D,x1:%d,x2:%d,x3:%d,x4:%d,x5:%d,x6:%d,x7:%d,x8:%d#",
      &x1, &x2, &x3, &x4, &x5, &x6, &x7, &x8);
  if (matched != 8) {
    return false;
  }

  const int vals[IR_NUM] = {x1, x2, x3, x4, x5, x6, x7, x8};
  uint8_t raw = 0;
  for (uint8_t i = 0; i < IR_NUM; i++) {
    if (vals[i] != 0 && vals[i] != 1) {
      return false;
    }
    raw |= static_cast<uint8_t>((vals[i] & 0x01) << (7 - i));
  }
  *outRaw = raw;
  return true;
}

// Compatible with both:
// 1) one raw byte bitmask per frame
// 2) ASCII "01011010" style frames
// 3) Text frame "$D,x1:0,...,x8:1#"
bool Read_IR_UART_Data() {
  bool gotNewData = false;
  static uint8_t asciiBits[IR_NUM] = {0};
  static uint8_t asciiCount = 0;
  static bool inFrame = false;
  static char frameBuf[96] = {0};
  static uint8_t frameLen = 0;

  while (IRSerial.available() > 0) {
    const uint8_t ch = static_cast<uint8_t>(IRSerial.read());
    irUartByteCount++;

    if (ch == '$') {
      inFrame = true;
      frameLen = 0;
      frameBuf[frameLen++] = static_cast<char>(ch);
      continue;
    }

    if (inFrame) {
      if (frameLen < sizeof(frameBuf) - 1) {
        frameBuf[frameLen++] = static_cast<char>(ch);
      } else {
        inFrame = false;
        frameLen = 0;
        irFrameParseFailCount++;
        continue;
      }

      if (ch == '#') {
        frameBuf[frameLen] = '\0';
        inFrame = false;
        uint8_t raw = 0;
        if (Parse_IR_D_Frame(frameBuf, &raw)) {
          if (ENABLE_IR_FRAME_DEBUG_PRINT && ENABLE_DEBUG_PRINT) {
            Serial.print("RAW:");
            Serial.println(frameBuf);
          }
          Apply_IR_Bits(raw);
          gotNewData = true;
        } else {
          irFrameParseFailCount++;
        }
        frameLen = 0;
      }
      continue;
    }

    const bool isAsciiBit = (ch == '0' || ch == '1');
    const bool useAscii =
        (IR_UART_DECODE_MODE == 1) || (IR_UART_DECODE_MODE == 2 && isAsciiBit);

    if (useAscii && isAsciiBit) {
      if (asciiCount < IR_NUM) {
        asciiBits[asciiCount++] = static_cast<uint8_t>(ch - '0');
      } else {
        asciiCount = 0;
      }
      if (asciiCount == IR_NUM) {
        uint8_t raw = 0;
        for (uint8_t i = 0; i < IR_NUM; i++) {
          raw |= static_cast<uint8_t>((asciiBits[i] & 0x01) << (7 - i));
        }
        Apply_IR_Bits(raw);
        gotNewData = true;
        asciiCount = 0;
      }
      continue;
    }

    if (useAscii && (ch == '\r' || ch == '\n' || ch == ' ' || ch == '\t')) {
      continue;
    }

    if (IR_UART_DECODE_MODE == 1) {
      continue;
    }

    asciiCount = 0;
    Apply_IR_Bits(ch);
    gotNewData = true;
  }

  if (!gotNewData) {
    irUartReadFailCount++;
  }
  return gotNewData;
}

const NavAction *Get_Active_Route_Actions() {
  return ROUTE_MIRROR ? ROUTE_B_ACTIONS : ROUTE_A_ACTIONS;
}

int8_t Get_Arc_Dir() {
  return ROUTE_MIRROR ? NAV_ARC_DIR_ROUTE_B : NAV_ARC_DIR_ROUTE_A;
}

float Read_Ultrasonic_Cm_Once(uint32_t trigPin, uint32_t echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  const unsigned long pulseUs = pulseIn(echoPin, HIGH, US_PULSE_TIMEOUT_US);
  if (pulseUs == 0) {
    return -1.0f;
  }
  return static_cast<float>(pulseUs) * 0.0343f * 0.5f;
}

bool Is_Valid_Cm(float cm) {
  return cm >= static_cast<float>(US_VALID_MIN_CM) &&
         cm <= static_cast<float>(US_VALID_MAX_CM);
}

float Read_Ultrasonic_Average_Cm(uint32_t trigPin, uint32_t echoPin) {
  float sum = 0.0f;
  uint8_t validCount = 0;

  for (uint8_t i = 0; i < US_AVG_SAMPLES; i++) {
    const float cm = Read_Ultrasonic_Cm_Once(trigPin, echoPin);
    if (Is_Valid_Cm(cm)) {
      sum += cm;
      validCount++;
    }
    if (i + 1 < US_AVG_SAMPLES) {
      delay(US_SAMPLE_GAP_MS);
    }
  }

  if (validCount == 0) {
    return -1.0f;
  }
  return sum / static_cast<float>(validCount);
}

void Serial_Print_Ultrasonic_Value(float cm) {
  if (Is_Valid_Cm(cm)) {
    Serial.print(cm, 2);
  } else {
    Serial.print("-1.00");
  }
}

void Debug_Report_Ultrasonic(uint32_t nowMs) {
  if (!ENABLE_ULTRASONIC_SERIAL_DEBUG) {
    return;
  }

  static uint32_t lastPrintMs = 0;
  if ((nowMs - lastPrintMs) < ULTRASONIC_DEBUG_PERIOD_MS) {
    return;
  }
  lastPrintMs = nowMs;

  const float leftCm = Read_Ultrasonic_Average_Cm(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
  const float upCm = Read_Ultrasonic_Average_Cm(US_UP_TRIG_PIN, US_UP_ECHO_PIN);
  const float rightCm = Read_Ultrasonic_Average_Cm(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);

  Serial.print("US AVG  L=");
  Serial_Print_Ultrasonic_Value(leftCm);
  Serial.print(" cm  U=");
  Serial_Print_Ultrasonic_Value(upCm);
  Serial.print(" cm  R=");
  Serial_Print_Ultrasonic_Value(rightCm);
  Serial.println(" cm");
}

void Nav_Set_Override(uint32_t nowMs,
                      uint16_t holdMs,
                      int16_t speed,
                      int16_t turn,
                      uint8_t modeTag) {
  gNavOverrideUntilMs = nowMs + holdMs;
  gNavOverrideSpeed = speed;
  gNavOverrideTurn = turn;
  gNavOverrideMode = modeTag;
}

void Navigator_Reset() {
  gRaceStarted = false;
  gRaceStartMs = 0;
  gRaceFinished = false;

  gNavLastHandledNode = NAV_NODE_START_INDEX - 1;
  gLastNodeAcceptedMs = 0;
  gNavOverrideUntilMs = 0;
  gNavOverrideSpeed = 0;
  gNavOverrideTurn = 0;
  gNavOverrideMode = 0;
  gNavArcModeActive = false;
  gObstacleDecisionDir = 0;
  gObstacleDecisionPending = false;
  gObstacleRecheckAtMs = 0;
  gObstaclePendingStartMs = 0;
  gObstacleDisplaySide = 0;

  gOfftrackLatched = false;
  gNoLineStartMs = 0;
  gNoLineTiming = false;

  gDisplayMode = DISPLAY_LINE_HUD;
  gRadarViewStartMs = 0;
  strncpy(gLineHudState, "STOP", sizeof(gLineHudState) - 1);
  gLineHudState[sizeof(gLineHudState) - 1] = '\0';
  gLastAppliedSpeedCmd = 0;
  gLastAppliedTurnCmd = 0;
  gLastTrackMode = TRACK_MODE_WAIT_IR;

  gLoraBurstActive = false;
  gLoraBurstRemaining = 0;
  gLoraBurstNextSendMs = 0;
  gLoraBurstPayload[0] = '\0';
  gLoraSentCount = 0;
  gArchArmed = true;
  gArchLowHits = 0;
  gArchHighHits = 0;
  gArchCooldownUntilMs = 0;
}

ObstacleSense Classify_Obstacle_Side(float cm) {
  if (!Is_Valid_Cm(cm)) {
    return OBSTACLE_INVALID;
  }
  if (cm >= static_cast<float>(OBSTACLE_DETECT_MIN_CM) &&
      cm <= static_cast<float>(OBSTACLE_DETECT_MAX_CM)) {
    return OBSTACLE_HIT;
  }
  return OBSTACLE_CLEAR;
}

int8_t Decide_Obstacle_Dir() {
  const float leftCm = Read_Ultrasonic_Average_Cm(US_LEFT_TRIG_PIN, US_LEFT_ECHO_PIN);
  const float rightCm = Read_Ultrasonic_Average_Cm(US_RIGHT_TRIG_PIN, US_RIGHT_ECHO_PIN);
  const ObstacleSense leftState = Classify_Obstacle_Side(leftCm);
  const ObstacleSense rightState = Classify_Obstacle_Side(rightCm);

  if (leftState == OBSTACLE_HIT && rightState == OBSTACLE_CLEAR) {
    gObstacleDisplaySide = -1;
    return 1;  // obstacle on left => turn right
  }
  if (rightState == OBSTACLE_HIT && leftState == OBSTACLE_CLEAR) {
    gObstacleDisplaySide = 1;
    return -1;  // obstacle on right => turn left
  }

  if (leftState == OBSTACLE_CLEAR && rightState == OBSTACLE_CLEAR) {
    gObstacleDisplaySide = 0;
    return -1;  // default left when both sides are clear
  }

  gObstacleDisplaySide = 0;
  return 0;
}

void Nav_Apply_Dir_Turn(uint32_t nowMs, int8_t dir) {
  Nav_Set_Override(nowMs, NAV_TURN_HOLD_MS, NAV_TURN_SPEED,
                   static_cast<int16_t>(dir * NAV_TURN_CMD), TRACK_MODE_NAV);
}

void Navigator_Handle_Node_Action(uint8_t nodeIdx, uint32_t nowMs) {
  if (nodeIdx == 0 || nodeIdx > NAV_NODE_COUNT) {
    return;
  }

  const NavAction action = Get_Active_Route_Actions()[nodeIdx - 1];
  if (action == NAV_STRAIGHT) {
    Nav_Set_Override(nowMs, NAV_STRAIGHT_HOLD_MS, NAV_STRAIGHT_SPEED, 0, TRACK_MODE_NAV);
    return;
  }

  if (action == NAV_LEFT) {
    Nav_Apply_Dir_Turn(nowMs, -1);
    return;
  }

  if (action == NAV_RIGHT) {
    Nav_Apply_Dir_Turn(nowMs, 1);
    return;
  }

  if (action == NAV_OBS) {
    if (!ENABLE_OBSTACLE_NAV) {
      Nav_Set_Override(nowMs, NAV_STRAIGHT_HOLD_MS, NAV_STRAIGHT_SPEED, 0, TRACK_MODE_NAV);
      return;
    }
    gObstacleDecisionDir = 0;
    gObstacleDisplaySide = 0;
    gObstacleDecisionPending = true;
    gObstaclePendingStartMs = nowMs;
    gObstacleRecheckAtMs = nowMs + OBSTACLE_SETTLE_MS;
    gNavOverrideUntilMs = 0;
    gNavOverrideSpeed = 0;
    gNavOverrideTurn = 0;
    gNavOverrideMode = TRACK_MODE_OBS_WAIT;
    gDisplayMode = DISPLAY_RADAR_VIEW;
    gRadarViewStartMs = nowMs;
    return;
  }

  if (action == NAV_FOLLOW_OBS) {
    if (!ENABLE_OBSTACLE_NAV) {
      Nav_Set_Override(nowMs, NAV_STRAIGHT_HOLD_MS, NAV_STRAIGHT_SPEED, 0, TRACK_MODE_NAV);
      return;
    }
    if (gObstacleDecisionDir == 0) {
      gObstacleDecisionPending = true;
      gObstaclePendingStartMs = nowMs;
      gObstacleRecheckAtMs = nowMs + OBSTACLE_RECHECK_MS;
      return;
    }
    gObstacleDecisionPending = false;
    gObstaclePendingStartMs = 0;
    Nav_Apply_Dir_Turn(nowMs, gObstacleDecisionDir);
    return;
  }

  if (action == NAV_ARC) {
    gNavArcModeActive = true;
    Nav_Set_Override(nowMs, NAV_STRAIGHT_HOLD_MS, NAV_STRAIGHT_SPEED, 0, TRACK_MODE_ARC);
    return;
  }
}

void Navigator_Poll_Obstacle_Decision(uint32_t nowMs) {
  if (!ENABLE_OBSTACLE_NAV) {
    gObstacleDecisionPending = false;
    gObstaclePendingStartMs = 0;
    gObstacleDecisionDir = 0;
    return;
  }
  if (!gObstacleDecisionPending) {
    return;
  }
  if (gObstaclePendingStartMs != 0 &&
      (nowMs - gObstaclePendingStartMs) >= OBSTACLE_PENDING_CANCEL_MS) {
    gObstacleDecisionPending = false;
    gObstaclePendingStartMs = 0;
    gObstacleDecisionDir = 0;
    gDisplayMode = DISPLAY_LINE_HUD;
    if (ENABLE_DEBUG_PRINT || ENABLE_LINE_TRACK_SERIAL_DEBUG) {
      Serial.println("Obstacle decision timeout, continue line follow.");
    }
    return;
  }
  if (nowMs < gObstacleRecheckAtMs) {
    return;
  }

  const int8_t dir = Decide_Obstacle_Dir();
  if (dir == 0) {
    gObstacleRecheckAtMs = nowMs + OBSTACLE_RECHECK_MS;
    return;
  }

  gObstacleDecisionDir = dir;
  gObstacleDecisionPending = false;
  gObstaclePendingStartMs = 0;
  Nav_Apply_Dir_Turn(nowMs, dir);
}

void Format_MMSS(uint32_t elapsedMs, char *out, size_t outSize) {
  if (out == nullptr || outSize < 6) {
    return;
  }
  const uint32_t totalSec = elapsedMs / 1000UL;
  const uint32_t mm = totalSec / 60UL;
  const uint32_t ss = totalSec % 60UL;
  snprintf(out, outSize, "%02lu:%02lu", static_cast<unsigned long>(mm),
           static_cast<unsigned long>(ss));
}

void Build_LoRa_Payload(uint32_t nowMs, char *outPayload, size_t outSize) {
  if (outPayload == nullptr || outSize < 8) {
    return;
  }

  char elapsedMMSS[8] = {0};
  const uint32_t elapsedMs = nowMs - gControlStartMs;
  Format_MMSS(elapsedMs, elapsedMMSS, sizeof(elapsedMMSS));

  const char *clockSource = gRtcDetected ? gRtcClockHHMMSS : gCurrentClockHHMMSS;
  snprintf(outPayload, outSize, "%s %s %s %s", clockSource, TEAM_NUMBER, TEAM_NAME,
           elapsedMMSS);
}

void LoRa_Send_Fixed_Frame(const char *payload) {
  if (payload == nullptr) {
    return;
  }

  const uint8_t header[3] = {LORA_FIXED_TARGET_HIGH, LORA_FIXED_TARGET_LOW, LORA_FIXED_CHANNEL};
  LoraSerial.write(header, sizeof(header));
  LoraSerial.write(reinterpret_cast<const uint8_t *>(payload), strlen(payload));
}

void LoRa_Start_Burst(uint32_t nowMs) {
  Build_LoRa_Payload(nowMs, gLoraBurstPayload, sizeof(gLoraBurstPayload));
  LoRa_Send_Fixed_Frame(gLoraBurstPayload);
  gLoraBurstRemaining = (LORA_BURST_SENDS > 0) ? static_cast<uint8_t>(LORA_BURST_SENDS - 1) : 0;
  gLoraBurstNextSendMs = nowMs + LORA_BURST_GAP_MS;
  gLoraBurstActive = (gLoraBurstRemaining > 0);
  if (ENABLE_DEBUG_PRINT) {
    Serial.print("LoRa fixed TX CH=");
    Serial.print(LORA_FIXED_CHANNEL);
    Serial.print(" target=0x");
    Serial.print(LORA_FIXED_TARGET_HIGH, HEX);
    Serial.print(LORA_FIXED_TARGET_LOW, HEX);
    Serial.print(" payload=");
    Serial.println(gLoraBurstPayload);
  }
}

void Poll_LoRa_Burst(uint32_t nowMs) {
  if (!gLoraBurstActive) {
    return;
  }
  if (nowMs < gLoraBurstNextSendMs) {
    return;
  }

  LoRa_Send_Fixed_Frame(gLoraBurstPayload);
  if (gLoraBurstRemaining > 0) {
    gLoraBurstRemaining--;
  }
  if (gLoraBurstRemaining == 0) {
    gLoraBurstActive = false;
    return;
  }
  gLoraBurstNextSendMs = nowMs + LORA_BURST_GAP_MS;
}

void Poll_Arch_LoRa(uint32_t nowMs) {
  static uint32_t lastSampleMs = 0;
  if (!ENABLE_ARCH_LORA) {
    return;
  }
  if (gLoraSentCount >= LORA_MAX_SEND_COUNT || gRaceFinished || !gRaceStarted) {
    return;
  }
  if (nowMs < gArchCooldownUntilMs) {
    return;
  }
  if ((nowMs - lastSampleMs) < ARCH_SAMPLE_PERIOD_MS) {
    return;
  }
  lastSampleMs = nowMs;

  const float upCm = Read_Ultrasonic_Average_Cm(US_UP_TRIG_PIN, US_UP_ECHO_PIN);
  const bool inTriggerWindow =
      Is_Valid_Cm(upCm) &&
      upCm >= static_cast<float>(ARCH_TRIGGER_MIN_CM) &&
      upCm <= static_cast<float>(ARCH_TRIGGER_MAX_CM);
  const bool released = !Is_Valid_Cm(upCm) || upCm > static_cast<float>(ARCH_RELEASE_CM);

  if (gArchArmed) {
    if (inTriggerWindow) {
      gArchLowHits++;
      if (gArchLowHits >= ARCH_STABLE_HITS) {
        LoRa_Start_Burst(nowMs);
        gLoraSentCount++;
        gArchArmed = false;
        gArchLowHits = 0;
        gArchHighHits = 0;
        gArchCooldownUntilMs = nowMs + ARCH_RECHECK_COOLDOWN_MS;
      }
    } else {
      gArchLowHits = 0;
    }
    return;
  }

  if (released) {
    gArchHighHits++;
    if (gArchHighHits >= ARCH_STABLE_HITS) {
      gArchArmed = true;
      gArchHighHits = 0;
    }
  } else {
    gArchHighHits = 0;
  }
}

void Vision_Handle_Event(const char *eventName, uint32_t nowMs) {
  if (eventName == nullptr) {
    return;
  }

  strncpy(gLastVisionEvent, eventName, sizeof(gLastVisionEvent) - 1);
  gLastVisionEvent[sizeof(gLastVisionEvent) - 1] = '\0';
  gLastVisionConf = 99;

  if (strcmp(eventName, "START") == 0) {
    if (!gRaceStarted) {
      gRaceStarted = true;
      gRaceStartMs = nowMs;
    }
    gDisplayMode = DISPLAY_LINE_HUD;
    return;
  }

  if (strcmp(eventName, "FINISH") == 0) {
    gRaceFinished = true;
    gNavArcModeActive = false;
    gNavOverrideUntilMs = 0;
    gObstacleDecisionPending = false;
    gLoraBurstActive = false;
    gLoraBurstRemaining = 0;
    gDisplayMode = DISPLAY_LINE_HUD;
    strncpy(gLineHudState, "STOP", sizeof(gLineHudState) - 1);
    gLineHudState[sizeof(gLineHudState) - 1] = '\0';
    return;
  }

  if (strcmp(eventName, "RESET") == 0) {
    Navigator_Reset();
    return;
  }
}

void Vision_Handle_Clock(const char *clockStr) {
  if (clockStr == nullptr) {
    return;
  }
  if (strlen(clockStr) != 8) {
    return;
  }
  strncpy(gCurrentClockHHMMSS, clockStr, sizeof(gCurrentClockHHMMSS) - 1);
  gCurrentClockHHMMSS[sizeof(gCurrentClockHHMMSS) - 1] = '\0';
}

void Vision_Handle_Node(int idx, int conf, uint32_t nowMs) {
  if (idx < NAV_NODE_START_INDEX || idx > NAV_NODE_COUNT || conf < OPENMV_MIN_NODE_CONF) {
    return;
  }

  if (!gRaceStarted) {
    gRaceStarted = true;
    gRaceStartMs = nowMs;
  }

  if (NODE_ACCEPT_REQUIRE_INTERSECTION && gCurrentLineCount < NODE_ACCEPT_MIN_LINE_COUNT) {
    return;
  }
  if (NODE_ACCEPT_REQUIRE_BOTH_SIDES &&
      (gCurrentLeftSideCount < NODE_ACCEPT_MIN_SIDE_COUNT ||
       gCurrentRightSideCount < NODE_ACCEPT_MIN_SIDE_COUNT)) {
    return;
  }
  if ((nowMs - gLastNodeAcceptedMs) < NODE_ACCEPT_MIN_INTERVAL_MS) {
    return;
  }

  const uint8_t nodeIdx = static_cast<uint8_t>(idx);
  const uint8_t expected = static_cast<uint8_t>(gNavLastHandledNode + 1);
  if (nodeIdx != expected) {
    return;
  }

  gLastVisionNodeIdx = nodeIdx;
  gLastVisionConf = conf;
  strncpy(gLastVisionEvent, "NODE", sizeof(gLastVisionEvent) - 1);
  gLastVisionEvent[sizeof(gLastVisionEvent) - 1] = '\0';

  gLastNodeAcceptedMs = nowMs;
  gNavLastHandledNode = nodeIdx;
  Navigator_Handle_Node_Action(nodeIdx, nowMs);
}

void Vision_Poll(uint32_t nowMs) {
  if (!gVisionEnabled) {
    return;
  }

  static bool inFrame = false;
  static char frameBuf[64] = {0};
  static uint8_t frameLen = 0;

  while (VisionSerial.available() > 0) {
    const uint8_t ch = static_cast<uint8_t>(VisionSerial.read());

    if (ch == '$') {
      inFrame = true;
      frameLen = 0;
      frameBuf[frameLen++] = static_cast<char>(ch);
      continue;
    }

    if (!inFrame) {
      continue;
    }

    if (frameLen < sizeof(frameBuf) - 1) {
      frameBuf[frameLen++] = static_cast<char>(ch);
    } else {
      inFrame = false;
      frameLen = 0;
      continue;
    }

    if (ch == '#') {
      frameBuf[frameLen] = '\0';
      inFrame = false;
      frameLen = 0;

      if (ENABLE_OPENMV_SERIAL_ECHO) {
        Serial.println(frameBuf);
      }

      if (strncmp(frameBuf, "$E,", 3) == 0) {
        char eventName[20] = {0};
        if (sscanf(frameBuf, "$E,%19[^#]#", eventName) == 1) {
          Vision_Handle_Event(eventName, nowMs);
        }
        continue;
      }

      if (strncmp(frameBuf, "$C,", 3) == 0) {
        char clockText[9] = {0};
        if (sscanf(frameBuf, "$C,%8[^#]#", clockText) == 1) {
          Vision_Handle_Clock(clockText);
        }
        continue;
      }

      if (strncmp(frameBuf, "$N,", 3) == 0) {
        int idx = 0;
        int conf = 0;
        if (sscanf(frameBuf, "$N,%d,%d#", &idx, &conf) == 2) {
          Vision_Handle_Node(idx, conf, nowMs);
        }
        continue;
      }
    }
  }
}

void Apply_Navigator_Override(uint32_t nowMs,
                              int16_t *speedCmd,
                              int16_t *turnCmd,
                              uint8_t *lineMode) {
  if (speedCmd == nullptr || turnCmd == nullptr || lineMode == nullptr) {
    return;
  }

  if (gRaceFinished || gOfftrackLatched) {
    *speedCmd = 0;
    *turnCmd = 0;
    *lineMode = gRaceFinished ? TRACK_MODE_FINISH : TRACK_MODE_OFFTRACK;
    PID_IR_Reset();
    return;
  }

  if (gObstacleDecisionPending) {
    *speedCmd = 0;
    *turnCmd = 0;
    *lineMode = TRACK_MODE_OBS_WAIT;
    PID_IR_Reset();
    return;
  }

  if (nowMs < gNavOverrideUntilMs) {
    *speedCmd = gNavOverrideSpeed;
    *turnCmd = gNavOverrideTurn;
    *lineMode = gNavOverrideMode;
    PID_IR_Reset();
    return;
  }

  if (gNavArcModeActive) {
    if (*speedCmd > NAV_ARC_SPEED) {
      *speedCmd = NAV_ARC_SPEED;
    }
    const int mergedTurn = static_cast<int>(*turnCmd) +
                           static_cast<int>(Get_Arc_Dir() * NAV_ARC_BIAS_TURN_CMD);
    *turnCmd = static_cast<int16_t>(constrain(mergedTurn, -MAX_TURN_CMD, MAX_TURN_CMD));
    *lineMode = TRACK_MODE_ARC;
  }
}

void Poll_Debug_Command() {
  if (!(ENABLE_DEBUG_PRINT || ENABLE_I2C_SCAN_SERIAL_DEBUG)) {
    return;
  }
  while (Serial.available() > 0) {
    const int c = Serial.read();
    if (c == 'R' || c == 'r') {
      gOfftrackLatched = false;
      gNoLineStartMs = 0;
      gNoLineTiming = false;
      PID_IR_Reset();
      if (ENABLE_DEBUG_PRINT) {
        Serial.println("Manual resume: off-track latch cleared.");
      }
    } else if (c == 'I' || c == 'i') {
      Serial.println("Manual I2C scan requested.");
      Print_I2C_Scan_Result();
      Print_I2C_Ping_Status();
    }
  }
}

int8_t Resolve_Lost_Recover_Dir(int8_t lastSeenLineDir,
                                int16_t lastErrX100,
                                int16_t lastTurnCmd) {
  if (lastSeenLineDir < 0) {
    return -1;
  }
  if (lastSeenLineDir > 0) {
    return 1;
  }
  if (lastErrX100 < 0) {
    return -1;
  }
  if (lastErrX100 > 0) {
    return 1;
  }
  if (lastTurnCmd < 0) {
    return -1;
  }
  if (lastTurnCmd > 0) {
    return 1;
  }
  return 1;
}

void LineWalking() {
  static int8_t lostRecoverDir = 1;
  static int8_t lastSeenLineDir = 0;
  static int8_t lastErr = 0;
  static int16_t lastTrackErrX100 = 0;

  const uint32_t now = millis();

  const uint8_t x1 = IR_Data_number[0];
  const uint8_t x2 = IR_Data_number[1];
  const uint8_t x3 = IR_Data_number[2];
  const uint8_t x4 = IR_Data_number[3];
  const uint8_t x5 = IR_Data_number[4];
  const uint8_t x6 = IR_Data_number[5];
  const uint8_t x7 = IR_Data_number[6];
  const uint8_t x8 = IR_Data_number[7];
  const bool rawAllZero = (lastIrRawByte == 0x00);
  const bool rawAllOne = (lastIrRawByte == 0xFF);

  uint8_t lineCount = 0;
  lineCount = Sensor_IsOnLine(x1) + Sensor_IsOnLine(x2) + Sensor_IsOnLine(x3) + Sensor_IsOnLine(x4) +
              Sensor_IsOnLine(x5) + Sensor_IsOnLine(x6) + Sensor_IsOnLine(x7) + Sensor_IsOnLine(x8);

  const uint8_t leftSideCount = Sensor_IsOnLine(x1) + Sensor_IsOnLine(x2) +
                                Sensor_IsOnLine(x3) + Sensor_IsOnLine(x4);
  const uint8_t rightSideCount = Sensor_IsOnLine(x5) + Sensor_IsOnLine(x6) +
                                 Sensor_IsOnLine(x7) + Sensor_IsOnLine(x8);
  const uint8_t centerCount = Sensor_IsOnLine(x3) + Sensor_IsOnLine(x4) +
                              Sensor_IsOnLine(x5) + Sensor_IsOnLine(x6);
  gCurrentLineCount = lineCount;
  gCurrentLeftSideCount = leftSideCount;
  gCurrentRightSideCount = rightSideCount;

  const bool uniformSaturated = rawAllZero || rawAllOne;
  const bool lineReliable = (lineCount > 0) && !uniformSaturated;

  int8_t err = lastErr;
  int16_t errX100 = static_cast<int16_t>(lastErr) * 100;
  bool refMatched = false;
  if (lineReliable) {
    int8_t refErr = 0;
    refMatched = Reference_Line_Error(x1, x2, x3, x4, x5, x6, x7, x8, &refErr);
    if (refMatched) {
      err = refErr;
      errX100 = static_cast<int16_t>(err) * 100;
    } else {
      errX100 = Compute_Fallback_Line_Error_X100(x1, x2, x3, x4, x5, x6, x7, x8);
      const int16_t roundedErr =
          (errX100 >= 0) ? static_cast<int16_t>((errX100 + 50) / 100)
                         : static_cast<int16_t>((errX100 - 50) / 100);
      err = static_cast<int8_t>(constrain(roundedErr, -15, 15));
    }
    if (leftSideCount > rightSideCount) {
      lastSeenLineDir = -1;
    } else if (rightSideCount > leftSideCount) {
      lastSeenLineDir = 1;
    } else if (errX100 < 0) {
      lastSeenLineDir = -1;
    } else if (errX100 > 0) {
      lastSeenLineDir = 1;
    }
    lastErr = err;
  }

  int16_t speedCmd = IRR_SPEED;
  int16_t turnCmd = 0;
  uint8_t lineMode = TRACK_MODE_TRACK;

  if (!lineReliable) {
    lineMode = TRACK_MODE_LOST;

    const bool allowPrestartLostForward =
        ENABLE_PRESTART_FORWARD && !gRaceStarted &&
        ((now - gControlStartMs) < PRESTART_LOST_FORWARD_MS);
    if (allowPrestartLostForward) {
      speedCmd = PRESTART_FORWARD_SPEED;
      turnCmd = 0;
      lineMode = TRACK_MODE_PRESTART;
      PID_IR_Reset();
    } else {
      lostRecoverDir =
          Resolve_Lost_Recover_Dir(lastSeenLineDir, static_cast<int16_t>(lastErr) * 100, gLastAppliedTurnCmd);
      speedCmd = uniformSaturated ? LOST_UNIFORM_SPEED : LOST_SPEED;
      turnCmd = static_cast<int16_t>(
          lostRecoverDir * (uniformSaturated ? LOST_UNIFORM_TURN_CMD : LOST_TURN_CMD));
      PID_IR_Reset();
    }
  } else {
    gNoLineTiming = false;
    const bool centerLocked = (centerCount >= 2 && leftSideCount <= 2 && rightSideCount <= 2);
    if (centerLocked && abs(errX100) <= STRAIGHT_CENTER_LOCK_ERR_X100) {
      errX100 = 0;
      err = 0;
    }

    const int16_t absErrX100 = abs(errX100);
    const bool curveMode =
        (absErrX100 >= CURVE_SLOW_ERR_X100) ||
        (centerCount == 0 && (leftSideCount >= 2 || rightSideCount >= 2)) ||
        ((x1 == 0 && x2 == 0 && x3 == 0 && x4 == 0 && x5 == 0) ||
         (x4 == 0 && x5 == 0 && x6 == 0 && x7 == 0 && x8 == 0));
    const int16_t speedDrop =
        curveMode ? (IRR_SPEED - CURVE_SPEED_CAP)
                  : constrain(absErrX100 / PD_SPEED_DROP_DIV, 0, PD_SPEED_DROP_MAX);
    speedCmd = static_cast<int16_t>(IRR_SPEED - speedDrop);
    speedCmd = constrain(speedCmd, CORNER_SPEED, IRR_SPEED);

    const float pidInput = Build_Track_PID_Input(refMatched, err, errX100, curveMode);
    const float pidTurn = PID_IR_Calc(pidInput);
    int16_t turnLimit = MAX_TURN_CMD;
    if (curveMode) {
      turnLimit = max(turnLimit, static_cast<int16_t>(CURVE_TURN_CMD_MIN));
    } else if (absErrX100 <= 250) {
      if (turnLimit > STRAIGHT_SMALL_TURN_CAP) {
        turnLimit = STRAIGHT_SMALL_TURN_CAP;
      }
    } else if (absErrX100 <= 600) {
      if (turnLimit > STRAIGHT_MEDIUM_TURN_CAP) {
        turnLimit = STRAIGHT_MEDIUM_TURN_CAP;
      }
    }
    turnCmd = static_cast<int16_t>(constrain(static_cast<int>(pidTurn), -turnLimit, turnLimit));
    if (!curveMode && centerCount >= 2 && absErrX100 <= 200) {
      turnCmd = static_cast<int16_t>((turnCmd * 2) / 3);
    }
    const bool zeroCrossDamp =
        !curveMode &&
        (absErrX100 <= ZERO_CROSS_DAMP_ERR_X100) &&
        ((lastTrackErrX100 < 0 && errX100 > 0) || (lastTrackErrX100 > 0 && errX100 < 0));
    if (zeroCrossDamp) {
      turnCmd = constrain(turnCmd, -ZERO_CROSS_TURN_CAP, ZERO_CROSS_TURN_CAP);
    }
    turnCmd = Limit_Track_Turn_Slew(turnCmd,
                                    curveMode ? CURVE_TURN_SLEW_STEP : TRACK_TURN_SLEW_STEP,
                                    zeroCrossDamp);
    lastTrackErrX100 = errX100;
  }

  Navigator_Poll_Obstacle_Decision(now);
  Apply_Navigator_Override(now, &speedCmd, &turnCmd, &lineMode);

  int16_t appliedSpeedCmd = speedCmd;
  if (ENABLE_STARTUP_SOFT_SPEED && (now - gControlStartMs) < STARTUP_SOFT_MS) {
    appliedSpeedCmd = constrain(appliedSpeedCmd, -STARTUP_SOFT_SPEED, STARTUP_SOFT_SPEED);
  }

  pid_output_IRR = turnCmd;
  Motion_Car_Control(appliedSpeedCmd, 0, TURN_SIGN * pid_output_IRR);

  gLastAppliedSpeedCmd = appliedSpeedCmd;
  gLastAppliedTurnCmd = turnCmd;
  gLastTrackMode = lineMode;

  if (lineMode == TRACK_MODE_FINISH || lineMode == TRACK_MODE_OFFTRACK ||
      lineMode == TRACK_MODE_WAIT_IR) {
    Display_Set_Line_Hud_State("STOP");
  } else if (lineMode == TRACK_MODE_OBS_WAIT) {
    Display_Set_Line_Hud_State("STOP");
  } else if (lineMode == TRACK_MODE_LOST) {
    Display_Set_Line_Hud_State("LOST");
  } else if (turnCmd <= -220) {
    Display_Set_Line_Hud_State("LEFT");
  } else if (turnCmd >= 220) {
    Display_Set_Line_Hud_State("RIGHT");
  } else {
    Display_Set_Line_Hud_State("STRAIGHT");
  }

  if (ENABLE_DEBUG_PRINT || ENABLE_LINE_TRACK_SERIAL_DEBUG) {
    static uint32_t lastPrintMs = 0;
    if (now - lastPrintMs >= LINE_DEBUG_PRINT_MS) {
      lastPrintMs = now;
      Serial.print("IR:");
      Serial.print(static_cast<int>(x1));
      Serial.print(static_cast<int>(x2));
      Serial.print(static_cast<int>(x3));
      Serial.print(static_cast<int>(x4));
      Serial.print(static_cast<int>(x5));
      Serial.print(static_cast<int>(x6));
      Serial.print(static_cast<int>(x7));
      Serial.print(static_cast<int>(x8));
      Serial.print(" raw:0x");
      if (lastIrRawByte < 0x10) {
        Serial.print('0');
      }
      Serial.print(lastIrRawByte, HEX);
      Serial.print(" mode:");
      switch (lineMode) {
        case TRACK_MODE_TRACK: Serial.print("TRACK"); break;
        case TRACK_MODE_LOST: Serial.print("LOST"); break;
        case TRACK_MODE_NAV: Serial.print("NAV"); break;
        case TRACK_MODE_FINISH: Serial.print("FINISH"); break;
        case TRACK_MODE_OFFTRACK: Serial.print("OFF"); break;
        case TRACK_MODE_OBS_WAIT: Serial.print("OBS"); break;
        case TRACK_MODE_WAIT_IR: Serial.print("WAIT"); break;
        case TRACK_MODE_PRESTART: Serial.print("PRE"); break;
        case TRACK_MODE_ARC: Serial.print("ARC"); break;
        default: Serial.print("?"); break;
      }
      Serial.print(" n:");
      Serial.print(lineCount);
      Serial.print(" rel:");
      Serial.print(lineReliable ? 1 : 0);
      Serial.print(" sat:");
      Serial.print(uniformSaturated ? 1 : 0);
      Serial.print(" ls/rs:");
      Serial.print(leftSideCount);
      Serial.print("/");
      Serial.print(rightSideCount);
      Serial.print(" err:");
      if (refMatched) {
        Serial.print(static_cast<int>(err));
      } else {
        Serial.print(static_cast<float>(errX100) / 100.0f, 2);
      }
      Serial.print(" src:");
      Serial.print(refMatched ? "REF" : "FB");
      Serial.print(" v:");
      Serial.print(appliedSpeedCmd);
      if (gVisionEnabled) {
        Serial.print(" ve:");
        Serial.print(gLastVisionEvent);
        Serial.print("@");
        Serial.print(gLastVisionConf);
        Serial.print(" nidx:");
        Serial.print(gLastVisionNodeIdx);
        Serial.print(" rtc:");
        Serial.print(gRtcClockHHMMSS);
      }
      Serial.print(" rs:");
      Serial.print(gRaceStarted ? 1 : 0);
      Serial.print(" lf:");
      Serial.print(gLoraSentCount);
      Serial.print(" pid:");
      Serial.println(pid_output_IRR);
    }
  }
}

void Print_Encoder_Debug() {
  if (!ENABLE_ENCODER_DEBUG || !ENABLE_DEBUG_PRINT) {
    return;
  }

  static uint32_t lastMs = 0;
  const uint32_t now = millis();
  if (now - lastMs < 100) {
    return;
  }
  lastMs = now;

  if (ENCODER_DEBUG_MODE == 1) {
    Read_ALL_Enconder();
    Serial.print("ALL M1:");
    Serial.print(Encoder_Now[0]);
    Serial.print(" M2:");
    Serial.print(Encoder_Now[1]);
    Serial.print(" M3:");
    Serial.print(Encoder_Now[2]);
    Serial.print(" M4:");
    Serial.println(Encoder_Now[3]);
  } else {
    Read_10_Enconder();
    Serial.print("10ms M1:");
    Serial.print(Encoder_Offset[0]);
    Serial.print(" M2:");
    Serial.print(Encoder_Offset[1]);
    Serial.print(" M3:");
    Serial.print(Encoder_Offset[2]);
    Serial.print(" M4:");
    Serial.println(Encoder_Offset[3]);
  }
}

void setup() {
#ifdef LED_BUILTIN
  if (ENABLE_COMM_STATUS_LED) {
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, LOW);
  }
#endif

  if (ENABLE_DEBUG_PRINT || ENABLE_OPENMV_SERIAL_ECHO || ENABLE_LINE_TRACK_SERIAL_DEBUG ||
      ENABLE_I2C_SCAN_SERIAL_DEBUG || ENABLE_ULTRASONIC_SERIAL_DEBUG) {
    Serial.begin(DEBUG_SERIAL_BAUD);
    delay(200);
  }

  if (IR_INPUT_MODE == 1) {
    IRSerial.begin(IR_UART_BAUD);
  }
  if (ENABLE_OPENMV_VISION && IR_INPUT_MODE == 0) {
    VisionSerial.begin(OPENMV_UART_BAUD);
    gVisionEnabled = true;
  } else {
    gVisionEnabled = false;
  }
  LoraSerial.begin(LORA_UART_BAUD);

  pinMode(US_LEFT_TRIG_PIN, OUTPUT);
  pinMode(US_LEFT_ECHO_PIN, INPUT);
  pinMode(US_RIGHT_TRIG_PIN, OUTPUT);
  pinMode(US_RIGHT_ECHO_PIN, INPUT);
  pinMode(US_UP_TRIG_PIN, OUTPUT);
  pinMode(US_UP_ECHO_PIN, INPUT);
  digitalWrite(US_LEFT_TRIG_PIN, LOW);
  digitalWrite(US_RIGHT_TRIG_PIN, LOW);
  digitalWrite(US_UP_TRIG_PIN, LOW);

  IIC_Motor_Init();
  Wire.setClock(I2C_BUS_CLOCK_HZ);
  Print_I2C_Scan_Result();
  Print_I2C_Ping_Status();

  bool motorI2CAck = I2C_Ping(Motor_model_ADDR);
  if (!motorI2CAck) {
    const uint8_t motorAddrCandidates[] = {0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27,
                                           0x28, 0x29, 0x2A, 0x2B, 0x2C, 0x2D, 0x2E, 0x2F};
    for (uint8_t i = 0; i < sizeof(motorAddrCandidates); i++) {
      const uint8_t addr = motorAddrCandidates[i];
      if (addr == IR_I2C_ADDR) {
        if (ENABLE_DEBUG_PRINT) {
          Serial.println("IR sensor detected.");
        }
        continue;
      }
      if (I2C_Ping(addr)) {
        Set_Motor_I2C_Addr(addr);
        motorI2CAck = true;
        break;
      }
    }
  }

  if (ENABLE_DEBUG_PRINT || ENABLE_I2C_SCAN_SERIAL_DEBUG) {
    Serial.print("Motor I2C ping 0x");
    if (Motor_model_ADDR < 0x10) {
      Serial.print('0');
    }
    Serial.print(Motor_model_ADDR, HEX);
    Serial.print(": ");
    Serial.println(motorI2CAck ? "OK" : "FAIL");
    if (!motorI2CAck) {
      Serial.println("Motor board not found on I2C bus. Check motor board power and SDA/SCL wiring.");
    }
  }
  if (IR_INPUT_MODE == 0 && ENABLE_DEBUG_PRINT) {
    const bool irI2CAck = I2C_Ping(IR_I2C_ADDR);
    Serial.print("IR I2C ping 0x");
    if (IR_I2C_ADDR < 0x10) {
      Serial.print('0');
    }
    Serial.print(IR_I2C_ADDR, HEX);
    Serial.print(": ");
    Serial.println(irI2CAck ? "OK" : "FAIL");
  }
  if (IR_INPUT_MODE == 0 && ENABLE_I2C_SCAN_SERIAL_DEBUG && !ENABLE_DEBUG_PRINT) {
    const bool irI2CAck = I2C_Ping(IR_I2C_ADDR);
    Serial.print("IR I2C ping 0x");
    if (IR_I2C_ADDR < 0x10) {
      Serial.print('0');
    }
    Serial.print(IR_I2C_ADDR, HEX);
    Serial.print(": ");
    Serial.println(irI2CAck ? "OK" : "FAIL");
  }
  Set_Motor_Profile(MOTOR_TYPE);
  gRtcDetected = false;
  if (ENABLE_RTC_I2C) {
    gRtcDetected = I2C_Ping(DS3231_I2C_ADDR);
    if (gRtcDetected) {
      Poll_RTC(millis());
    }
  }
  gOledDetected = false;
  if (ENABLE_OLED_DISPLAY) {
    gOledDetected = OLED_Init();
    if (gOledDetected) {
      OLED_ClearBuffer();
      OLED_Update();
    }
  }

  if (IR_INPUT_MODE == 0 && IR_DO_STARTUP_CALIBRATION) {
    if (ENABLE_DEBUG_PRINT) {
      Serial.println("IR I2C calibration start: move sensors across black/white...");
    }
    const bool startOk = IRI2C_WriteByte(IR_I2C_CALIB_REG, 1);
    delay(IR_CALIBRATION_MS);
    const bool stopOk = IRI2C_WriteByte(IR_I2C_CALIB_REG, 0);
    delay(50);
    if (ENABLE_DEBUG_PRINT) {
      Serial.print("IR calibration cmd: start=");
      Serial.print(startOk ? "OK" : "FAIL");
      Serial.print(" stop=");
      Serial.println(stopOk ? "OK" : "FAIL");
    }
  }

  if (ENABLE_MOTOR_BRINGUP_TEST && ENABLE_MOTOR_OUTPUT) {
    if (ENABLE_DEBUG_PRINT) {
      Serial.print("Motor bring-up test cmd=");
      Serial.print(MOTOR_BRINGUP_TEST_CMD);
      Serial.print(" for ");
      Serial.print(MOTOR_BRINGUP_TEST_MS);
      Serial.println("ms");
    }
    car_control_speed(MOTOR_BRINGUP_TEST_CMD, MOTOR_BRINGUP_TEST_CMD,
                      MOTOR_BRINGUP_TEST_CMD, MOTOR_BRINGUP_TEST_CMD);
    delay(MOTOR_BRINGUP_TEST_MS);
    car_control_speed(0, 0, 0, 0);
    delay(150);
  }

  hasValidIrData = false;
  lastIrDataMs = 0;
  irI2cReadOkCount = 0;
  irI2cReadFailCount = 0;
  irUartReadOkCount = 0;
  irUartReadFailCount = 0;
  irUartByteCount = 0;
  irFrameParseFailCount = 0;
  Navigator_Reset();
  strncpy(gLastVisionEvent, "NONE", sizeof(gLastVisionEvent) - 1);
  gLastVisionEvent[sizeof(gLastVisionEvent) - 1] = '\0';
  gLastVisionConf = 0;
  gLastVisionNodeIdx = 0;
  strncpy(gCurrentClockHHMMSS, "00:00:00", sizeof(gCurrentClockHHMMSS) - 1);
  gCurrentClockHHMMSS[sizeof(gCurrentClockHHMMSS) - 1] = '\0';

  if (ENABLE_DEBUG_PRINT) {
    if (IR_INPUT_MODE == 0) {
      Serial.println("Nucleo-F411RE line tracking started (IR over I2C).");
      Serial.print("IR I2C addr: 0x");
      if (IR_I2C_ADDR < 0x10) {
        Serial.print('0');
      }
      Serial.println(IR_I2C_ADDR, HEX);
    } else {
      Serial.println("Nucleo-F411RE line tracking started (IR over UART).");
      Serial.print("IR UART pins RX/TX: D0(PA3)/D1(PA2), baud=");
      Serial.println(IR_UART_BAUD);
      Serial.print("IR UART decode mode: ");
      if (IR_UART_DECODE_MODE == 0) {
        Serial.println("RAW_BYTE");
      } else if (IR_UART_DECODE_MODE == 1) {
        Serial.println("ASCII_8BIT");
      } else {
        Serial.println("AUTO");
      }
    }
    Serial.print("IR bit invert: ");
    Serial.println(IR_BIT_INVERT ? "ON" : "OFF");
    Serial.print("Debug print every(ms): ");
    Serial.println(LINE_DEBUG_PRINT_MS);
    Serial.print("Line polarity (0=black): ");
    Serial.println(IR_LINE_IS_ZERO ? "YES" : "NO");
    Serial.print("PD Kp/Kd: ");
    Serial.print(IRTrack_Trun_KP, 1);
    Serial.print("/");
    Serial.println(IRTrack_Trun_KD, 1);
    Serial.print("Curve cap err/speed: ");
    Serial.print(CURVE_SLOW_ERR_X100);
    Serial.print("/");
    Serial.println(CURVE_SPEED_CAP);
    Serial.print("Startup soft speed: ");
    if (ENABLE_STARTUP_SOFT_SPEED) {
      Serial.print(STARTUP_SOFT_MS);
      Serial.print("ms/");
      Serial.println(STARTUP_SOFT_SPEED);
    } else {
      Serial.println("OFF");
    }
    Serial.print("Lost recover speed/cmd: ");
    Serial.print(LOST_SPEED);
    Serial.print("/");
    Serial.println(LOST_TURN_CMD);
    Serial.print("Lost uniform speed/cmd: ");
    Serial.print(LOST_UNIFORM_SPEED);
    Serial.print("/");
    Serial.println(LOST_UNIFORM_TURN_CMD);
    Serial.print("OpenMV vision: ");
    if (gVisionEnabled) {
      Serial.print("ON baud=");
      Serial.println(OPENMV_UART_BAUD);
    } else if (ENABLE_OPENMV_VISION && IR_INPUT_MODE == 1) {
      Serial.println("DISABLED (pin conflict with IR UART mode)");
    } else {
      Serial.println("OFF");
    }
    Serial.print("Route profile: ");
    Serial.println(ROUTE_MIRROR ? "B (mirror)" : "A");
    Serial.print("Match mode: ");
    Serial.println(MATCH_MODE ? "ON" : "OFF");
    Serial.print("Node straight/turn/arc speed: ");
    Serial.print(NAV_STRAIGHT_SPEED);
    Serial.print("/");
    Serial.print(NAV_TURN_SPEED);
    Serial.print("/");
    Serial.println(NAV_ARC_SPEED);
    Serial.print("LoRa baud/maxSend: ");
    Serial.print(LORA_UART_BAUD);
    Serial.print("/");
    Serial.println(LORA_MAX_SEND_COUNT);
    Serial.print("Arch trigger/release(cm): ");
    Serial.print(ARCH_TRIGGER_MIN_CM);
    Serial.print("-");
    Serial.print(ARCH_TRIGGER_MAX_CM);
    Serial.print("/");
    Serial.println(ARCH_RELEASE_CM);
    Serial.print("Obstacle detect window(cm): ");
    Serial.print(OBSTACLE_DETECT_MIN_CM);
    Serial.print("-");
    Serial.println(OBSTACLE_DETECT_MAX_CM);
    Serial.print("RTC/OLED: ");
    Serial.print(gRtcDetected ? "RTC_OK" : "RTC_FAIL");
    Serial.print(" / ");
    Serial.println(gOledDetected ? "OLED_OK" : "OLED_FAIL");
  }

  gControlStartMs = millis();
}

void loop() {
  const uint32_t now = millis();

  if (IR_INPUT_MODE == 0) {
    if ((now - gLastIrPollMs) >= IR_I2C_POLL_INTERVAL_MS) {
      gLastIrPollMs = now;
      Read_IR_I2C_Data();
    }
  } else {
    Read_IR_UART_Data();
  }
  Vision_Poll(now);
  Poll_Debug_Command();
  Poll_RTC(now);
  Poll_Arch_LoRa(now);
  Poll_LoRa_Burst(now);
  Debug_Report_Ultrasonic(now);
  Update_Comm_Status_LED(now);

  if (!hasValidIrData) {
    Motion_Car_Control(gLastAppliedSpeedCmd, 0, TURN_SIGN * gLastAppliedTurnCmd);
    gLastTrackMode = TRACK_MODE_WAIT_IR;
    Display_Set_Line_Hud_State("WAIT");
    Display_Render(now);
    if (ENABLE_DEBUG_PRINT || ENABLE_LINE_TRACK_SERIAL_DEBUG) {
      static uint32_t lastWaitMs = 0;
      if (now - lastWaitMs > 500) {
        lastWaitMs = now;
        if (IR_INPUT_MODE == 0) {
          Serial.print("Waiting valid IR I2C data... ok=");
          Serial.print(irI2cReadOkCount);
          Serial.print(" fail=");
          Serial.println(irI2cReadFailCount);
        } else {
          Serial.print("Waiting valid IR UART data... ok=");
          Serial.print(irUartReadOkCount);
          Serial.print(" fail=");
          Serial.print(irUartReadFailCount);
          Serial.print(" bytes=");
          Serial.print(irUartByteCount);
          Serial.print(" frameFail=");
          Serial.println(irFrameParseFailCount);
        }
      }
    }
    return;
  }

  if (now - lastIrDataMs > IR_DATA_TIMEOUT_MS) {
    if (ENABLE_DEBUG_PRINT || ENABLE_LINE_TRACK_SERIAL_DEBUG) {
      static uint32_t lastWarnMs = 0;
      if (now - lastWarnMs > 500) {
        lastWarnMs = now;
        if (IR_INPUT_MODE == 0) {
          Serial.println("IR I2C data timeout, keep running with last valid line.");
        } else {
          Serial.println("IR UART data timeout, keep running with last valid line.");
        }
      }
    }
  }

  LineWalking();
  Display_Render(now);
  Print_Encoder_Debug();
}
