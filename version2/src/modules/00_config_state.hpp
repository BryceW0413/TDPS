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
constexpr int IRR_SPEED = 160;   // [TUNE-BASE-1] slightly lower straight speed to reduce oscillation
constexpr int TURN_SIGN = 1;
constexpr int VZ_PER_ERR = 400;      // softer straight-line steering to avoid left-right whipping
constexpr int VZ_SEARCH_LEFT = -3000;
constexpr int VZ_SEARCH_RIGHT = 3000;
constexpr uint16_t TURN_HOLD = 30;   // shorter turn hold to avoid overshoot after curves
constexpr int VZ_TURN_LEFT = -1600;
constexpr int VZ_TURN_RIGHT = 1800;
constexpr int LEFT_WHEEL_TRIM = 0;   // [TUNE-BASE-1A] + faster left, -slower left
constexpr int RIGHT_WHEEL_TRIM = 0;  // [TUNE-BASE-1B] + faster right, -slower right
constexpr int MIN_ABS_WHEEL_CMD = 0;  // set 450~700 if motor cannot start at low command
constexpr bool ENABLE_MOTOR_BRINGUP_TEST = false;
constexpr int16_t MOTOR_BRINGUP_TEST_CMD = 180;
constexpr uint16_t MOTOR_BRINGUP_TEST_MS = 180;
constexpr bool MOTOR_CHASSIS_USE_UART = true;
constexpr uint16_t MOTOR_CMD_SEND_INTERVAL_MS = 40;  // throttle chassis commands so the motor board is not flooded
constexpr uint16_t MOTOR_I2C_SEND_INTERVAL_MS = MOTOR_CMD_SEND_INTERVAL_MS;  // legacy name kept for old call sites
constexpr bool ENABLE_STARTUP_SOFT_SPEED = false;  // [TUNE-BASE-2]
constexpr uint16_t STARTUP_SOFT_MS = 1000;        // [TUNE-BASE-3]
constexpr int STARTUP_SOFT_SPEED = 50;            // [TUNE-BASE-4]
constexpr int SPEED_CMD_ACCEL_STEP = 8;          // [TUNE-BASE-5] smooth speed increases to avoid surging
constexpr int SPEED_CMD_DECEL_STEP = 12;         // [TUNE-BASE-6] allow slightly faster slowdowns than speedups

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
constexpr uint32_t IR_DATA_TIMEOUT_MS = 800;
constexpr uint8_t IR_I2C_READ_RETRIES = 2;
constexpr bool IR_I2C_USE_REPEATED_START = false;
constexpr uint32_t I2C_BUS_CLOCK_HZ = 100000;  // match the stable standalone IR test sketch
constexpr uint16_t IR_I2C_POLL_INTERVAL_MS = 15;  // keep IR fresher now that chassis traffic is off the I2C bus

constexpr bool ENABLE_DEBUG_PRINT = true;  // keep OpenMV/LoRa runtime UARTs, mute USB debug logs
constexpr bool ENABLE_OPENMV_SERIAL_ECHO = false;  // echo only OpenMV->MCU frames to USB serial
constexpr bool ENABLE_LINE_TRACK_SERIAL_DEBUG = false;  // keep 8-channel line-tracking runtime logs
constexpr bool ENABLE_IR_STATUS_SERIAL_DEBUG = true;  // print lightweight IR raw/ok/fail status
constexpr uint16_t IR_STATUS_PRINT_MS = 200;
constexpr bool ENABLE_I2C_SCAN_SERIAL_DEBUG = true;  // print I2C device scan/address info on USB serial
constexpr bool ENABLE_STARTUP_I2C_FULL_SCAN = false;  // full scan can stall startup if SDA/SCL is held low
constexpr bool ENABLE_ULTRASONIC_SERIAL_DEBUG = false;  // print ultrasonic distance info on USB serial
constexpr bool ENABLE_IR_FRAME_DEBUG_PRINT = false;
constexpr bool ENABLE_MOTOR_OUTPUT = true;
constexpr bool ENABLE_COMM_STATUS_LED = true;
constexpr bool ENABLE_RTC_I2C = false;
constexpr bool ENABLE_OLED_DISPLAY = false;
constexpr uint32_t COMM_LED_BLINK_MS = 250;
constexpr bool ENABLE_ENCODER_DEBUG = false;
constexpr uint8_t ENCODER_DEBUG_MODE = 2;  // 1: total  2: 10ms offset

// Chassis motor board over UART:
//   PA12 = RX  (connect to motor board TX)
//   PA11 = TX  (connect to motor board RX)
// This keeps Serial reserved for USB/ST-LINK debug logs.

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

constexpr int NAV_STRAIGHT_SPEED = 116;      // [TUNE-V2-4]
constexpr uint16_t NAV_STRAIGHT_HOLD_MS = 100;  // [TUNE-V2-5]
constexpr int NAV_TURN_SPEED = 102;         // [TUNE-V2-6] keep a small forward arc during navigation turns
constexpr int NAV_TURN_CMD = 1080;           // [TUNE-V2-7]
constexpr uint16_t NAV_TURN_HOLD_MS = 500;  // [TUNE-V2-8]
constexpr int NAV_TURN_MIN_INNER_WHEEL_CMD = 12;  // [TUNE-V2-8A] keep inner wheel slightly forward during nav turns
constexpr int NAV_ARC_SPEED = 96;           // [TUNE-V2-9]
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
constexpr float IRTrack_Trun_KP = 46.0f;  // [TUNE-A-1] stronger proportional pull for faster recentering
constexpr float IRTrack_Trun_KI = 0.0f;    // [TUNE-A-2]
constexpr float IRTrack_Trun_KD = 20.0f;  // [TUNE-A-3] reduce damping so the car recenters more decisively
constexpr float RIGHT_DEVIATION_TURN_GAIN = 1.18f;  // [TUNE-A-3A] compensate slower correction when right-side sensors dominate
constexpr int MAX_TURN_CMD = 500;         // [TUNE-A-4]
constexpr int SPEED_DROP_START_ERR_X100 = 100;  // [TUNE-A-5] no obvious slowdown near center
constexpr int SPEED_DROP_MID_ERR_X100 = 260;    // [TUNE-A-6] start slowing more once correction becomes visible
constexpr int SPEED_DROP_HIGH_ERR_X100 = 500;   // [TUNE-A-6A] strong slowdown for clear offset
constexpr int SPEED_DROP_MAX_ERR_X100 = 900;    // [TUNE-A-6B] clamp before curve mode takes over
constexpr int SPEED_DROP_MID_CMD = 10;          // [TUNE-A-6C]
constexpr int SPEED_DROP_HIGH_CMD = 30;         // [TUNE-A-6D]
constexpr int PD_SPEED_DROP_MAX = 50;           // [TUNE-A-6E]
constexpr int CURVE_SLOW_ERR_X100 = 1100;  // [TUNE-A-7] require a stronger offset before entering curve mode
constexpr int CURVE_SPEED_CAP = 114;       // [TUNE-A-8] curves run only a little slower than straight
constexpr int CURVE_EXIT_ERR_X100 = 360;   // [TUNE-A-8K] only leave curve mode after error returns close to center
constexpr uint8_t CURVE_ENTER_SIDE_MIN_COUNT = 3;   // [TUNE-A-8L] true curves should load one side clearly
constexpr uint8_t CURVE_ENTER_CENTER_MAX_COUNT = 1; // [TUNE-A-8M] center sensors mostly lost before treating as a curve
constexpr uint8_t CURVE_ENTER_MAX_LINE_COUNT = 4;   // [TUNE-A-8N] avoid confusing wide straight/arrow patterns with curves
constexpr uint8_t CURVE_ENTER_CONFIRM_FRAMES = 2;   // [TUNE-A-8O] curve mode needs a short confirmation window
constexpr uint8_t CURVE_EXIT_CENTER_MIN_COUNT = 2;  // [TUNE-A-8P] center sensors must recover before exiting curve mode
constexpr uint8_t CURVE_EXIT_CONFIRM_FRAMES = 2;    // [TUNE-A-8Q] exit curve mode only after stable center recovery
constexpr int STRAIGHT_CENTER_LOCK_ERR_X100 = 70;   // [TUNE-A-8A] allow small offsets to start correcting earlier
constexpr int ZERO_CROSS_DAMP_ERR_X100 = 260;      // [TUNE-A-8B] keep damping, but do not suppress useful small corrections
constexpr int ZERO_CROSS_TURN_CAP = 45;            // [TUNE-A-8C] finer steering right after crossing center
constexpr float STRAIGHT_SMALL_ERR_GAIN = 1.95f;   // [TUNE-A-8D] stronger response to slight center offset
constexpr float STRAIGHT_LARGE_ERR_GAIN = 0.78f;   // [TUNE-A-8E] keep large-error correction responsive without snapping
constexpr int STRAIGHT_SMALL_TURN_CAP = 135;       // [TUNE-A-8F] smaller straight-line correction amplitude
constexpr int STRAIGHT_MEDIUM_TURN_CAP = 220;      // [TUNE-A-8G] medium straight-line correction cap
constexpr int CENTER_FINE_ERR_X100 = 220;          // [TUNE-A-8H] keep center corrections small and continuous
constexpr int CENTER_FINE_TURN_CAP = 95;           // [TUNE-A-8I] give center recovery a bit more authority
constexpr int CENTER_FINE_SPEED_DROP_MAX = 10;     // [TUNE-A-8J]
constexpr int STRAIGHT_DEADBAND_ERR_X100 = 0;   // [TUNE-A-9] table-based tracking does not use straight deadband
constexpr int STRAIGHT_SOFT_ERR_X100 = 0;      // [TUNE-A-10] table-based tracking does not use soft band
constexpr int STRAIGHT_SOFT_TURN_CMD = 0;      // [TUNE-A-11] table-based tracking does not use soft band
constexpr int STRAIGHT_SOFT_MIN_TURN_CMD = 0;   // [TUNE-A-11A] table-based tracking does not use soft band
constexpr int CURVE_TURN_CMD_MIN = 620;          // [TUNE-A-14] reduce over-aggressive turning when leaving curves
constexpr int CURVE_EXIT_SPEED_CAP = 118;        // [TUNE-A-14A] short transition speed after a curve before full straight speed
constexpr int CURVE_EXIT_TURN_CAP = 55;          // [TUNE-A-14B] keep exit correction small to avoid whipping to the other side
constexpr int TRACK_TURN_SLEW_STEP = 60;         // [TUNE-A-15] let straight-line corrections build faster
constexpr int TRACK_TURN_SLEW_STEP_FAST = 92;    // [TUNE-A-15A] let big offsets build steering much faster
constexpr int CURVE_TURN_SLEW_STEP = 140;        // [TUNE-A-16] still allow curves, but reduce carry-over into straight
constexpr int TRACK_MIN_INNER_WHEEL_CMD_FINE = 24;    // [TUNE-A-16A] near center, keep both sides rolling forward
constexpr int TRACK_MIN_INNER_WHEEL_CMD_MEDIUM = 12;  // [TUNE-A-16B] medium offset still keeps a slight forward crawl
constexpr int TRACK_MIN_INNER_WHEEL_CMD_LARGE = 4;    // [TUNE-A-16C] large offset may slow inner wheel a lot, but not reverse
constexpr int ARC_MIN_INNER_WHEEL_CMD = 8;            // [TUNE-A-16D] arc mode keeps a small forward component

// ------------------------------------------------------------
// [TUNE GROUP B] Lost-line recovery
// ------------------------------------------------------------
constexpr int CORNER_SPEED = 38;            // [TUNE-B-1] minimum speed floor while tracking
constexpr int LOST_TURN_CMD = 400;          // [TUNE-B-2] smaller turn after line loss
constexpr int LOST_SPEED = 34;              // [TUNE-B-3] small forward crawl during line-loss recovery
constexpr int LOST_UNIFORM_SPEED = 34;      // [TUNE-B-4] small forward crawl for all-black/all-white loss
constexpr int LOST_UNIFORM_TURN_CMD = 340;  // [TUNE-B-5] smaller turn for all-black/all-white loss
constexpr uint16_t LOST_HOLD_LAST_CMD_MS = 60;  // [TUNE-B-6] very short previous-frame hold before active lost recovery
constexpr int LOST_HOLD_SPEED_CMD = 34;          // [TUNE-B-7] small forward speed while briefly coasting through a line miss
constexpr float LOST_HOLD_TURN_SCALE = 0.2f;   // [TUNE-B-8] keep only a small part of the last steering command
constexpr int LOST_HOLD_TURN_CAP = 65;          // [TUNE-B-9] clamp lost-hold steering to a gentle correction
constexpr int LOST_HOLD_MIN_INNER_WHEEL_CMD = 14;  // [TUNE-B-10] keep the inner wheel rolling forward during lost-hold
constexpr int LOST_MIN_INNER_WHEEL_CMD = 12;       // [TUNE-B-11] keep the inner wheel rolling forward during active lost recovery
constexpr int LOST_TURN_CMD_CAP = 360;             // [TUNE-B-12] cap stale last-turn recovery to avoid death wobble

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

enum LineFollowMode : uint8_t {
  MODE_LEFT = 0,
  MODE_RIGHT = 1
};

constexpr LineFollowMode START_MODE = MODE_LEFT;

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
uint32_t gLostHoldUntilMs = 0;
int16_t gLostHoldSpeedCmd = 0;
int16_t gLostHoldTurnCmd = 0;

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
LineFollowMode gLineMode = START_MODE;
int16_t gLastVz = (START_MODE == MODE_RIGHT) ? VZ_SEARCH_RIGHT : VZ_SEARCH_LEFT;
uint32_t gTurnUntilFrame = 0;
uint32_t gIrFrameCount = 0;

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
