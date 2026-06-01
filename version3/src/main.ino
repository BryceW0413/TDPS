#include <Arduino.h>
#include <Wire.h>
#include "bsp_motor_iic.hpp"

// Standalone adaptation of D:\STM32\EightWayTrack
// Core patrol logic follows APP/app_irtracking.c
// Hardware adaptation for this workspace:
// 1) Nucleo-F411RE main control board.
// 2) 8-way line sensor is read by I2C register 0x30.
// 3) Motor driver stays on the same I2C driver used by 111.ino.

constexpr unsigned long DEBUG_SERIAL_BAUD = 115200;
constexpr bool ENABLE_DEBUG_PRINT = true;
constexpr bool ENABLE_I2C_SCAN_SERIAL_DEBUG = true;
constexpr bool ENABLE_LINE_TRACK_SERIAL_DEBUG = true;
constexpr uint16_t DEBUG_PRINT_MS = 100;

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

// Reference parameters from APP/app_irtracking.c
constexpr float IRTrack_Trun_KP = 450.0f;
constexpr float IRTrack_Trun_KI = 0.0f;
constexpr float IRTrack_Trun_KD = 0.0f;
constexpr int IRR_SPEED = 200;

// Lost-line recovery: keep the last motion briefly, then search harder
// toward the side where the line was last seen.
constexpr int LOST_HOLD_SPEED = 80;
constexpr uint16_t LOST_HOLD_MS = 40;
constexpr int LOST_SEARCH_SPEED_STAGE1 = 55;
constexpr int LOST_SEARCH_TURN_STAGE1 = 650;
constexpr int LOST_SEARCH_SPEED_STAGE2 = 35;
constexpr int LOST_SEARCH_TURN_STAGE2 = 900;
constexpr int LOST_SEARCH_SPEED_STAGE3 = 25;
constexpr int LOST_SEARCH_TURN_STAGE3 = 1150;
constexpr uint16_t LOST_STAGE2_MS = 250;
constexpr uint16_t LOST_STAGE3_MS = 650;
constexpr uint16_t LOST_STOP_TIMEOUT_MS = 1500;

constexpr uint8_t IR_NUM = 8;
uint8_t IR_Data_number[IR_NUM] = {1, 1, 1, 1, 1, 1, 1, 1};

int pid_output_IRR = 0;
uint8_t trun_flag = 0;
bool hasValidIrData = false;
uint8_t lastIrRawByte = 0xFF;
uint32_t lastIrDataMs = 0;
uint32_t lastIrPollMs = 0;
uint32_t irI2cReadOkCount = 0;
uint32_t irI2cReadFailCount = 0;

bool gLostLineActive = false;
uint32_t gLostLineStartMs = 0;
int8_t gLastLineErr = 0;
int16_t gLastLineTurnCmd = 0;

int16_t gLastMotorCmdM1 = 0;
int16_t gLastMotorCmdM2 = 0;
int16_t gLastMotorCmdM3 = 0;
int16_t gLastMotorCmdM4 = 0;
uint32_t gLastMotorSendMs = 0;

int16_t Apply_Min_Wheel_Cmd(int value) {
  if (value == 0 || MIN_ABS_WHEEL_CMD <= 0) {
    return static_cast<int16_t>(value);
  }
  const int absValue = abs(value);
  if (absValue >= MIN_ABS_WHEEL_CMD) {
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

bool Resolve_Motor_I2C_Address() {
  bool motorI2CAck = I2C_Ping(Motor_model_ADDR);
  if (!motorI2CAck) {
    const uint8_t motorAddrCandidates[] = {
        0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26, 0x27,
        0x28, 0x29, 0x2A, 0x2B, 0x2C, 0x2D, 0x2E, 0x2F};
    for (uint8_t i = 0; i < sizeof(motorAddrCandidates); i++) {
      const uint8_t addr = motorAddrCandidates[i];
      if (addr == IR_I2C_ADDR) {
        continue;
      }
      if (I2C_Ping(addr)) {
        Set_Motor_I2C_Addr(addr);
        motorI2CAck = true;
        break;
      }
    }
  }
  return motorI2CAck;
}

void Set_Motor_Profile(int motorType) {
  // Keep the reference motor settings from D:\STM32\EightWayTrack\BSP\Motor\app_motor.c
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
    Set_motor_deadzone(1900);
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
    if (Wire.endTransmission(false) == 0) {
      const uint8_t received =
          static_cast<uint8_t>(Wire.requestFrom(static_cast<int>(IR_I2C_ADDR), 1));
      if (received == 1 && Wire.available()) {
        *outValue = static_cast<uint8_t>(Wire.read());
        return true;
      }
    }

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
  irI2cReadOkCount++;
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

int8_t gPidIrErrorLast = 0;
float gPidIrIntegral = 0.0f;

void PID_IR_Reset(void) {
  gPidIrErrorLast = 0;
  gPidIrIntegral = 0.0f;
}

float PID_IR_Calc(int8_t actual_value) {
  float IRTrackTurn = 0.0f;
  int8_t error = actual_value;

  gPidIrIntegral += error;

  IRTrackTurn = error * IRTrack_Trun_KP +
                IRTrack_Trun_KI * gPidIrIntegral +
                (error - gPidIrErrorLast) * IRTrack_Trun_KD;
  gPidIrErrorLast = error;
  return IRTrackTurn;
}

void Debug_Print_LineState(int8_t err) {
  if (!(ENABLE_DEBUG_PRINT || ENABLE_LINE_TRACK_SERIAL_DEBUG)) {
    return;
  }

  static uint32_t lastPrintMs = 0;
  const uint32_t now = millis();
  if (now - lastPrintMs < DEBUG_PRINT_MS) {
    return;
  }
  lastPrintMs = now;

  Serial.print("IR:");
  for (uint8_t i = 0; i < IR_NUM; i++) {
    Serial.print(static_cast<int>(IR_Data_number[i]));
  }
  Serial.print(" raw:0x");
  if (lastIrRawByte < 0x10) {
    Serial.print('0');
  }
  Serial.print(lastIrRawByte, HEX);
  Serial.print(" err:");
  Serial.print(static_cast<int>(err));
  Serial.print(" pid:");
  Serial.print(pid_output_IRR);
  Serial.print(" turnFlag:");
  Serial.print(static_cast<int>(trun_flag));
  Serial.print(" ok/fail:");
  Serial.print(irI2cReadOkCount);
  Serial.print("/");
  Serial.println(irI2cReadFailCount);
}

bool Is_All_White_Line(uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4,
                       uint8_t x5, uint8_t x6, uint8_t x7, uint8_t x8) {
  return x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 &&
         x5 == 1 && x6 == 1 && x7 == 1 && x8 == 1;
}

void Debug_Print_LostLine(uint16_t lostMs, int16_t speedCmd, int16_t turnCmd) {
  if (!(ENABLE_DEBUG_PRINT || ENABLE_LINE_TRACK_SERIAL_DEBUG)) {
    return;
  }

  static uint32_t lastPrintMs = 0;
  const uint32_t now = millis();
  if (now - lastPrintMs < DEBUG_PRINT_MS) {
    return;
  }
  lastPrintMs = now;

  Serial.print("IR:11111111 raw:0x");
  if (lastIrRawByte < 0x10) {
    Serial.print('0');
  }
  Serial.print(lastIrRawByte, HEX);
  Serial.print(" LOST ms:");
  Serial.print(lostMs);
  Serial.print(" lastErr:");
  Serial.print(static_cast<int>(gLastLineErr));
  Serial.print(" speed:");
  Serial.print(speedCmd);
  Serial.print(" turn:");
  Serial.print(turnCmd);
  Serial.print(" ok/fail:");
  Serial.print(irI2cReadOkCount);
  Serial.print("/");
  Serial.println(irI2cReadFailCount);
}

void Handle_Lost_Line() {
  const uint32_t now = millis();
  if (!gLostLineActive) {
    gLostLineActive = true;
    gLostLineStartMs = now;
  }

  const uint16_t lostMs = static_cast<uint16_t>(now - gLostLineStartMs);
  int16_t speedCmd = LOST_SEARCH_SPEED_STAGE1;
  int16_t turnCmd = 0;

  if (lostMs <= LOST_HOLD_MS) {
    speedCmd = LOST_HOLD_SPEED;
    turnCmd = gLastLineTurnCmd;
  } else if (lostMs >= LOST_STOP_TIMEOUT_MS) {
    speedCmd = 0;
    turnCmd = 0;
  } else {
    const int8_t searchDir = (gLastLineErr < 0) ? -1 : 1;
    int16_t turnMagnitude = LOST_SEARCH_TURN_STAGE1;
    speedCmd = LOST_SEARCH_SPEED_STAGE1;
    if (lostMs >= LOST_STAGE3_MS) {
      turnMagnitude = LOST_SEARCH_TURN_STAGE3;
      speedCmd = LOST_SEARCH_SPEED_STAGE3;
    } else if (lostMs >= LOST_STAGE2_MS) {
      turnMagnitude = LOST_SEARCH_TURN_STAGE2;
      speedCmd = LOST_SEARCH_SPEED_STAGE2;
    }
    turnCmd = static_cast<int16_t>(searchDir * turnMagnitude);
  }

  Motion_Car_Control(speedCmd, 0, TURN_SIGN * turnCmd);
  Debug_Print_LostLine(lostMs, speedCmd, turnCmd);
}

// x1-x8 count from left to right, preserving the reference priority table.
void LineWalking() {
  static int8_t err = 0;

  const uint8_t x1 = IR_Data_number[0];
  const uint8_t x2 = IR_Data_number[1];
  const uint8_t x3 = IR_Data_number[2];
  const uint8_t x4 = IR_Data_number[3];
  const uint8_t x5 = IR_Data_number[4];
  const uint8_t x6 = IR_Data_number[5];
  const uint8_t x7 = IR_Data_number[6];
  const uint8_t x8 = IR_Data_number[7];

  if (Is_All_White_Line(x1, x2, x3, x4, x5, x6, x7, x8)) {
    PID_IR_Reset();
    Handle_Lost_Line();
    return;
  }

  if (gLostLineActive) {
    gLostLineActive = false;
    PID_IR_Reset();
  }

  if (x1 == 0 && x2 == 0 && x3 == 0 && x4 == 0 && x5 == 0 && x6 == 1 && x7 == 1 && x8 == 1) {
    err = -15;
    delay(100);
  } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 0 && x6 == 0 && x7 == 0 &&
             x8 == 0) {
    err = 15;
    delay(100);
  } else if (x1 == 0 && x2 == 0 && x7 == 0 && x8 == 0) {
    err = 0;
    if (trun_flag == 1) {
      trun_flag = 0;
    }
  } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 1 && x6 == 1 && x7 == 1 &&
             x8 == 1) {
    err = -1;
  } else if (x1 == 1 && x2 == 1 && x3 == 0 && x4 == 0 && x5 == 1 && x6 == 1 && x7 == 1 &&
             x8 == 1) {
    err = -2;
  } else if (x1 == 1 && x2 == 0 && x3 == 0 && x4 == 1 && x5 == 1 && x6 == 1 && x7 == 1 &&
             x8 == 1) {
    err = -8;
  } else if (x1 == 0 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 1 && x7 == 1 &&
             x8 == 1) {
    err = -10;
  } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 0 && x6 == 1 && x7 == 1 &&
             x8 == 1) {
    err = 1;
  } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 0 && x6 == 0 && x7 == 1 &&
             x8 == 1) {
    err = 2;
  } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 0 && x7 == 0 &&
             x8 == 1) {
    err = 8;
  } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 1 && x5 == 1 && x6 == 1 && x7 == 1 &&
             x8 == 0) {
    err = 10;
  } else if (x1 == 1 && x2 == 1 && x3 == 1 && x4 == 0 && x5 == 0 && x6 == 1 && x7 == 1 &&
             x8 == 1) {
    err = 0;
  }

  pid_output_IRR = static_cast<int>(PID_IR_Calc(err));
  gLastLineErr = err;
  gLastLineTurnCmd = static_cast<int16_t>(pid_output_IRR);
  Motion_Car_Control(IRR_SPEED, 0, TURN_SIGN * pid_output_IRR);
  Debug_Print_LineState(err);
}

void setup() {
  if (ENABLE_DEBUG_PRINT || ENABLE_I2C_SCAN_SERIAL_DEBUG || ENABLE_LINE_TRACK_SERIAL_DEBUG) {
    Serial.begin(DEBUG_SERIAL_BAUD);
    delay(200);
  }

  IIC_Motor_Init();
  Wire.setClock(I2C_BUS_CLOCK_HZ);
  Print_I2C_Scan_Result();

  const bool motorFound = Resolve_Motor_I2C_Address();
  if (ENABLE_DEBUG_PRINT || ENABLE_I2C_SCAN_SERIAL_DEBUG) {
    Serial.print("Motor I2C ping 0x");
    if (Motor_model_ADDR < 0x10) {
      Serial.print('0');
    }
    Serial.print(Motor_model_ADDR, HEX);
    Serial.print(": ");
    Serial.println(motorFound ? "OK" : "FAIL");

    Serial.print("IR I2C ping 0x");
    if (IR_I2C_ADDR < 0x10) {
      Serial.print('0');
    }
    Serial.print(IR_I2C_ADDR, HEX);
    Serial.print(": ");
    Serial.println(I2C_Ping(IR_I2C_ADDR) ? "OK" : "FAIL");
  }

  Set_Motor_Profile(MOTOR_TYPE);

  if (IR_DO_STARTUP_CALIBRATION) {
    IRI2C_WriteByte(IR_I2C_CALIB_REG, 1);
    delay(IR_CALIBRATION_MS);
    IRI2C_WriteByte(IR_I2C_CALIB_REG, 0);
    delay(50);
  }

  if (ENABLE_DEBUG_PRINT) {
    Serial.println("EightWayTrack reference adaptation started.");
    Serial.println("Board: Nucleo-F411RE");
    Serial.println("Line sensor: I2C digital register 0x30");
    Serial.println("Motor driver: same I2C motor board as 111.ino");
    Serial.print("Ref PID Kp/Ki/Kd: ");
    Serial.print(IRTrack_Trun_KP, 1);
    Serial.print("/");
    Serial.print(IRTrack_Trun_KI, 1);
    Serial.print("/");
    Serial.println(IRTrack_Trun_KD, 1);
    Serial.print("Ref speed: ");
    Serial.println(IRR_SPEED);
  }
}

void loop() {
  const uint32_t now = millis();

  if ((now - lastIrPollMs) >= IR_I2C_POLL_INTERVAL_MS) {
    lastIrPollMs = now;
    Read_IR_I2C_Data();
  }

  if (!hasValidIrData) {
    Motion_Car_Control(0, 0, 0);
    if (ENABLE_DEBUG_PRINT) {
      static uint32_t lastWaitMs = 0;
      if (now - lastWaitMs >= 500) {
        lastWaitMs = now;
        Serial.print("Waiting valid IR I2C data... ok=");
        Serial.print(irI2cReadOkCount);
        Serial.print(" fail=");
        Serial.println(irI2cReadFailCount);
      }
    }
    return;
  }

  if ((now - lastIrDataMs) > IR_DATA_TIMEOUT_MS) {
    Motion_Car_Control(0, 0, 0);
    hasValidIrData = false;
    if (ENABLE_DEBUG_PRINT) {
      static uint32_t lastWarnMs = 0;
      if (now - lastWarnMs >= 500) {
        lastWarnMs = now;
        Serial.println("IR I2C data timeout, motor stopped for protection.");
      }
    }
    return;
  }

  LineWalking();
}
