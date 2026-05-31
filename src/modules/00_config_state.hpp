#pragma once

// Configuration, route tables, global runtime state, and small shared helpers.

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
constexpr uint16_t MOTOR_I2C_SEND_INTERVAL_MS = 35;
constexpr bool ENABLE_STARTUP_SOFT_SPEED = true;  // [TUNE-BASE-2]
constexpr uint16_t STARTUP_SOFT_MS = 1000;        // [TUNE-BASE-3]
constexpr int STARTUP_SOFT_SPEED = 50;            // [TUNE-BASE-4]

// IR input mode: 0 = I2C, 1 = UART
constexpr uint8_t IR_INPUT_MODE = 0;

// IR tracking module over I2C
constexpr uint8_t IR_ADDR = 0x12;
constexpr uint8_t IR_I2C_CALIB_REG = 0x01;
constexpr uint8_t IR_I2C_DIGITAL_REG = 0x30;
constexpr bool IR_DO_STARTUP_CALIBRATION = true;
constexpr uint32_t IR_CALIBRATION_MS = 150;

// IR tracking module over UART
// Nucleo-F411RE:
//   D2 = PA10 = RX
//   D8 = PA9  = TX
constexpr unsigned long IR_UART_BAUD = 115200;
// 0: raw byte bitmask, 1: ASCII "01010101", 2: auto detect
constexpr uint8_t IR_UART_DECODE_MODE = 0;
constexpr bool IR_BIT_INVERT = false;
constexpr uint32_t IR_DATA_TIMEOUT_MS = 50000;
constexpr uint8_t IR_I2C_READ_RETRIES = 2;
constexpr uint32_t I2C_BUS_CLOCK_HZ = 400000;
constexpr uint16_t IR_I2C_POLL_INTERVAL_MS = 8;

constexpr bool ENABLE_DEBUG_PRINT = false;  // keep OpenMV/LoRa runtime UARTs, mute USB debug logs
constexpr bool ENABLE_OPENMV_SERIAL_ECHO = false;  // echo only OpenMV->MCU frames to USB serial
constexpr bool ENABLE_LINE_TRACK_SERIAL_DEBUG = false;  // keep 8-channel line-tracking runtime logs
constexpr bool ENABLE_I2C_SCAN_SERIAL_DEBUG = true;  // print I2C device scan/address info on USB serial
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
constexpr unsigned long US_PULSE_TIMEOUT_US = 25000UL;
constexpr uint8_t US_AVG_SAMPLES = 3;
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
HardwareSerial IRSerial(PA10, PA9);  // D2(RX), D8(TX)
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
