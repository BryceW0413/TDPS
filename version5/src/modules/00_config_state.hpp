#pragma once

constexpr unsigned long DEBUG_SERIAL_BAUD = 115200;
constexpr bool ENABLE_DEBUG_PRINT = true;
constexpr bool ENABLE_I2C_SCAN_SERIAL_DEBUG = false;
constexpr bool ENABLE_LINE_TRACK_SERIAL_DEBUG = true;
constexpr bool ENABLE_OPENMV_SERIAL_ECHO = true;
constexpr bool ENABLE_ULTRASONIC_SERIAL_DEBUG = true;
constexpr bool ENABLE_COMM_STATUS_LED = true;
constexpr bool ENABLE_RTC_I2C = true;
constexpr bool RTC_AUTO_INIT_FROM_BUILD_TIME = true;
constexpr bool RTC_FORCE_SET_ON_BOOT = false;
constexpr uint16_t DEBUG_PRINT_MS = 100;
constexpr uint32_t COMM_LED_BLINK_MS = 250;

constexpr int MOTOR_TYPE = 2;
constexpr int TURN_SIGN = 1;
constexpr float CAR_APB = 188.0f;
constexpr int LEFT_WHEEL_TRIM = 0;
constexpr int RIGHT_WHEEL_TRIM = 0;
constexpr int MIN_ABS_WHEEL_CMD = 0;
constexpr uint16_t MOTOR_I2C_SEND_INTERVAL_MS = 25;

constexpr uint8_t IR_I2C_ADDR = 0x12;
constexpr uint8_t IR_I2C_CALIB_REG = 0x01;
constexpr uint8_t IR_I2C_DIGITAL_REG = 0x30;
constexpr bool IR_LINE_IS_ZERO = true;
constexpr bool IR_BIT_INVERT = false;
constexpr bool IR_DO_STARTUP_CALIBRATION = false;
constexpr uint16_t IR_CALIBRATION_MS = 150;
constexpr uint8_t IR_I2C_READ_RETRIES = 2;
constexpr uint16_t IR_I2C_POLL_INTERVAL_MS = 10;
constexpr uint32_t IR_DATA_TIMEOUT_MS = 300;
constexpr uint32_t I2C_BUS_CLOCK_HZ = 100000;

// version3 line-follow + lost-line constants
constexpr float IRTrack_Trun_KP = 450.0f;
constexpr float IRTrack_Trun_KI = 0.0f;
constexpr float IRTrack_Trun_KD = 0.0f;
constexpr int IRR_SPEED = 120;
constexpr int TRACK_TURN_CMD_LIMIT = 1600;
constexpr int LOST_HOLD_SPEED = 60;
constexpr uint16_t LOST_HOLD_MS = 15;
constexpr int LOST_SEARCH_SPEED_STAGE1 = 55;
constexpr int LOST_SEARCH_TURN_STAGE1 = 400;
constexpr int LOST_SEARCH_SPEED_STAGE2 = 35;
constexpr int LOST_SEARCH_TURN_STAGE2 = 550;
constexpr int LOST_SEARCH_SPEED_STAGE3 = 25;
constexpr int LOST_SEARCH_TURN_STAGE3 = 700;
constexpr uint16_t LOST_STAGE2_MS = 320;
constexpr uint16_t LOST_STAGE3_MS = 720;
constexpr uint16_t LOST_STOP_TIMEOUT_MS = 5000;

constexpr unsigned long OPENMV_UART_BAUD = 115200;
constexpr uint8_t OPENMV_MIN_NODE_CONF = 35;
constexpr uint16_t NODE_ACCEPT_MIN_INTERVAL_MS = 850;
constexpr uint8_t NODE_ACCEPT_MIN_LINE_COUNT = 5;
constexpr uint8_t NODE_ACCEPT_MIN_SIDE_COUNT = 2;
constexpr bool OPENMV_NODE_DIRECT_ACTION_MODE = true;
constexpr uint16_t VISION_FINISH_DELAY_MS = 2000;

constexpr int NAV_STRAIGHT_SPEED = 200;
constexpr uint16_t NAV_STRAIGHT_HOLD_MS = 500;
constexpr int NAV_TURN_SPEED = 80;
constexpr int NAV_TURN_CMD = 2450;
constexpr uint16_t NAV_TURN_HOLD_MS = 500;
constexpr uint16_t NODE10_STOP_MS = 350;
constexpr uint16_t NODE10_BUTTON_SAMPLE_MS = 5;
constexpr uint8_t NODE10_BUTTON_SAMPLES = 5;

constexpr char TEAM_NUMBER[] = "017";
constexpr char TEAM_NAME[] = "Play On 5";
constexpr unsigned long LORA_UART_BAUD = 115200;
constexpr uint8_t LORA_FIXED_TARGET_HIGH = 0x00;
constexpr uint8_t LORA_FIXED_TARGET_LOW = 0x01;
constexpr uint8_t LORA_FIXED_CHANNEL = 10;
constexpr bool APPEND_PAYLOAD_LF = true;
constexpr uint8_t LORA_MAX_SEND_COUNT = 2;
constexpr uint8_t LORA_BURST_SENDS = 3;
constexpr uint16_t LORA_BURST_GAP_MS = 100;
constexpr bool ENABLE_ARCH_LORA = true;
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
constexpr uint32_t NODE10_BUTTON_PIN = PA8;  // D7
constexpr unsigned long US_PULSE_TIMEOUT_US = 8000UL;
constexpr uint8_t US_AVG_SAMPLES = 2;
constexpr uint16_t US_SAMPLE_GAP_MS = 8;
constexpr uint16_t OBSTACLE_DETECT_MIN_CM = 30;
constexpr uint16_t OBSTACLE_DETECT_MAX_CM = 60;
constexpr uint16_t US_VALID_MIN_CM = 2;
constexpr uint16_t US_VALID_MAX_CM = 300;
constexpr uint16_t ULTRASONIC_DEBUG_PERIOD_MS = 500;

constexpr uint8_t DS3231_I2C_ADDR = 0x68;
constexpr uint8_t IR_NUM = 8;
constexpr uint8_t NAV_NODE_COUNT = 12;

enum NavAction : uint8_t {
  NAV_STRAIGHT = 0,
  NAV_LEFT = 1,
  NAV_RIGHT = 2,
  NAV_NODE10_WAIT = 3,
  NAV_FOLLOW_NODE10_DIR = 4,
  NAV_ARC_TO_RED = 5
};

enum TrackMode : uint8_t {
  TRACK_MODE_TRACK = 0,
  TRACK_MODE_LOST = 1,
  TRACK_MODE_NAV = 2,
  TRACK_MODE_WAIT_IR = 3,
  TRACK_MODE_NODE10_WAIT = 4,
  TRACK_MODE_FINISH = 5,
};

const NavAction ROUTE_ACTIONS[NAV_NODE_COUNT] = {
    NAV_STRAIGHT, NAV_STRAIGHT, NAV_RIGHT, NAV_STRAIGHT,
    NAV_STRAIGHT, NAV_RIGHT, NAV_STRAIGHT, NAV_LEFT,
    NAV_LEFT, NAV_NODE10_WAIT, NAV_FOLLOW_NODE10_DIR, NAV_ARC_TO_RED};

const char *NavAction_To_Text(NavAction action) {
  switch (action) {
    case NAV_STRAIGHT:
      return "STRAIGHT";
    case NAV_LEFT:
      return "LEFT";
    case NAV_RIGHT:
      return "RIGHT";
    case NAV_NODE10_WAIT:
      return "NODE10_WAIT";
    case NAV_FOLLOW_NODE10_DIR:
      return "FOLLOW_NODE10";
    case NAV_ARC_TO_RED:
      return "ARC_TO_RED";
    default:
      return "UNKNOWN";
  }
}

uint8_t IR_Data_number[IR_NUM] = {1, 1, 1, 1, 1, 1, 1, 1};
HardwareSerial VisionSerial(PA10, PA9);  // D2 RX <- OpenMV TX, D8 TX -> OpenMV RX
HardwareSerial LoraSerial(PA12, PA11);  // D36 RX <- LoRa TX, D37 TX -> LoRa RX

int pid_output_IRR = 0;
uint8_t trun_flag = 0;
bool hasValidIrData = false;
uint8_t lastIrRawByte = 0xFF;
uint32_t lastIrDataMs = 0;
uint32_t lastIrPollMs = 0;
uint32_t irI2cReadOkCount = 0;
uint32_t irI2cReadFailCount = 0;

int8_t gPidIrErrorLast = 0;
float gPidIrIntegral = 0.0f;
bool gLostLineActive = false;
uint32_t gLostLineStartMs = 0;
int8_t gLastLineErr = 0;
int16_t gLastLineTurnCmd = 0;
uint8_t gLastTrackedRaw = 0xFF;
int8_t gLastLostSearchDir = 1;  // -1 left, +1 right

bool gVisionEnabled = false;
char gLastVisionEvent[20] = "NONE";
int gLastVisionConf = 0;
uint8_t gLastVisionNodeIdx = 0;
char gCurrentClockHHMMSS[9] = "00:00:00";
char gRtcClockHHMMSS[9] = "00:00:00";
bool gRtcDetected = false;
bool gRtcInitializedThisBoot = false;

bool gRaceStarted = false;
bool gRaceFinished = false;
bool gFinishPending = false;
uint32_t gControlStartMs = 0;
uint32_t gRaceStartMs = 0;
uint32_t gLastRtcPollMs = 0;
uint32_t gFinishPendingStartMs = 0;

uint8_t gNavLastHandledNode = 0;
uint32_t gLastNodeAcceptedMs = 0;
uint32_t gNavOverrideUntilMs = 0;
int16_t gNavOverrideSpeed = 0;
int16_t gNavOverrideTurn = 0;
uint8_t gNavOverrideMode = TRACK_MODE_TRACK;
int8_t gNode10BranchDir = 0;  // -1 left, +1 right
bool gNode10DecisionPending = false;
uint32_t gNode10DecisionAtMs = 0;
int8_t gObstacleDisplaySide = 0;  // -1 left obstacle, +1 right obstacle

uint8_t gLastTrackMode = TRACK_MODE_WAIT_IR;

uint8_t gCurrentLineCount = 0;
uint8_t gCurrentLeftSideCount = 0;
uint8_t gCurrentRightSideCount = 0;

bool gLoraBurstActive = false;
uint8_t gLoraBurstRemaining = 0;
uint32_t gLoraBurstNextSendMs = 0;
char gLoraBurstPayload[56] = {0};
uint8_t gLoraSentCount = 0;
bool gArchArmed = true;
uint8_t gArchLowHits = 0;
uint8_t gArchHighHits = 0;
uint32_t gArchCooldownUntilMs = 0;

int16_t gLastMotorCmdM1 = 0;
int16_t gLastMotorCmdM2 = 0;
int16_t gLastMotorCmdM3 = 0;
int16_t gLastMotorCmdM4 = 0;
uint32_t gLastMotorSendMs = 0;
