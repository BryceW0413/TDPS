#include <Arduino.h>
#include <Wire.h>
#include <stdio.h>
#include "bsp_motor_iic.hpp"

// Standalone adaptation of E:\Line_following-master
// Core line-follow logic and speed/turn parameters follow the reference project.
// Hardware adaptation:
// 1) Motor driver stays on I2C using the local bsp_motor_iic driver.
// 2) 8-way line sensor is read from the I2C digital register 0x30.
// 3) Main control board is Nucleo-F411RE and UART pin mapping is kept consistent
//    with 111.ino:
//      - shared IR/OpenMV UART: D2 = PA10 (RX), D8 = PA9 (TX)
//      - LoRa UART:             A1 = PA1  (RX), A0 = PA0 (TX)
//    This standalone file is I2C line-follow only, so these UARTs are intentionally
//    reserved and not started here.

constexpr unsigned long DEBUG_SERIAL_BAUD = 115200;
constexpr bool ENABLE_DEBUG_PRINT = true;
constexpr bool ENABLE_I2C_SCAN_SERIAL_DEBUG = true;
constexpr bool ENABLE_LINE_TRACK_SERIAL_DEBUG = true;
constexpr bool ENABLE_IR_HEALTH_SERIAL_DEBUG = true;
constexpr uint16_t DEBUG_PRINT_MS = 80;
constexpr uint16_t IR_WAIT_REPORT_MS = 500;
constexpr uint16_t IR_READ_FAIL_REPORT_MS = 400;
constexpr uint16_t IR_TIMEOUT_REPORT_MS = 500;

constexpr uint32_t RESERVED_SHARED_UART_RX_PIN = PA10;
constexpr uint32_t RESERVED_SHARED_UART_TX_PIN = PA9;
constexpr uint32_t RESERVED_LORA_UART_RX_PIN = PA1;
constexpr uint32_t RESERVED_LORA_UART_TX_PIN = PA0;

constexpr int MOTOR_TYPE = 2;
constexpr int TURN_SIGN = 1;
constexpr float CAR_APB = 188.0f;
constexpr int LEFT_WHEEL_TRIM = 0;
constexpr int RIGHT_WHEEL_TRIM = 0;
constexpr int MIN_ABS_WHEEL_CMD = 0;
constexpr uint16_t MOTOR_I2C_SEND_INTERVAL_MS = 20;

constexpr uint8_t IR_I2C_ADDR = 0x12;
constexpr uint8_t IR_I2C_CALIB_REG = 0x01;
constexpr uint8_t IR_I2C_DIGITAL_REG = 0x30;
constexpr bool IR_LINE_IS_ZERO = true;
constexpr bool IR_BIT_INVERT = false;
constexpr bool IR_DO_STARTUP_CALIBRATION = false;
constexpr uint16_t IR_CALIBRATION_MS = 150;
constexpr uint8_t IR_I2C_READ_RETRIES = 2;
constexpr uint16_t IR_POLL_INTERVAL_MS = 8;
constexpr uint32_t IR_WARN_TIMEOUT_MS = 500;
constexpr uint32_t I2C_BUS_CLOCK_HZ = 400000;

// Reference parameters from E:\Line_following-master\Lib\Inc\line_follow.h
constexpr int IRR_SPEED = 150;
constexpr int VZ_PER_ERR = 600;
constexpr int VZ_SEARCH_LEFT = -3000;
constexpr int VZ_SEARCH_RIGHT = 3000;
constexpr uint16_t TURN_HOLD = 30;
constexpr int VZ_TURN_LEFT = -2000;
constexpr int VZ_TURN_RIGHT = 4000;

constexpr uint8_t IR_NUM = 8;
uint8_t IR_Data_number[IR_NUM] = {1, 1, 1, 1, 1, 1, 1, 1};

enum LineFollowMode : uint8_t {
  MODE_LEFT = 0,
  MODE_RIGHT = 1
};

constexpr LineFollowMode START_MODE = MODE_LEFT;

uint8_t gLastIrRawByte = 0xFF;
bool gHasValidIrData = false;
uint32_t gLastIrDataMs = 0;
uint32_t gLastIrPollMs = 0;
uint32_t gIrReadOkCount = 0;
uint32_t gIrReadFailCount = 0;
uint32_t gIrFrameCount = 0;

LineFollowMode gLineMode = START_MODE;
int16_t gLastVz = (START_MODE == MODE_RIGHT) ? VZ_SEARCH_RIGHT : VZ_SEARCH_LEFT;
uint32_t gTurnUntilFrame = 0;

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

void car_control_speed(int16_t m1, int16_t m2, int16_t m3, int16_t m4) {
  const uint32_t now = millis();
  const bool sameAsLast = (m1 == gLastMotorCmdM1) && (m2 == gLastMotorCmdM2) &&
                          (m3 == gLastMotorCmdM3) && (m4 == gLastMotorCmdM4);
  if (sameAsLast && (now - gLastMotorSendMs) < MOTOR_I2C_SEND_INTERVAL_MS) {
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

bool I2C_Ping(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

void Print_Motor_I2C_Status() {
  if (!(ENABLE_DEBUG_PRINT || ENABLE_I2C_SCAN_SERIAL_DEBUG)) {
    return;
  }
  Serial.print("Motor I2C ping 0x");
  if (Motor_model_ADDR < 0x10) {
    Serial.print('0');
  }
  Serial.print(Motor_model_ADDR, HEX);
  Serial.print(": ");
  Serial.println(I2C_Ping(Motor_model_ADDR) ? "OK" : "FAIL");
}

void Print_I2C_Ping_Status() {
  if (!(ENABLE_DEBUG_PRINT || ENABLE_I2C_SCAN_SERIAL_DEBUG)) {
    return;
  }

  Print_Motor_I2C_Status();

  const bool irI2CAckNow = I2C_Ping(IR_I2C_ADDR);
  Serial.print("IR I2C ping 0x");
  if (IR_I2C_ADDR < 0x10) {
    Serial.print('0');
  }
  Serial.print(IR_I2C_ADDR, HEX);
  Serial.print(": ");
  Serial.println(irI2CAckNow ? "OK" : "FAIL");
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

uint8_t Sensor_IsOnLine(uint8_t sensorBit) {
  if (IR_LINE_IS_ZERO) {
    return (sensorBit == 0) ? 1 : 0;
  }
  return (sensorBit != 0) ? 1 : 0;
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
  gLastIrRawByte = raw;
  for (uint8_t i = 0; i < IR_NUM; i++) {
    uint8_t bit = static_cast<uint8_t>((raw >> (7 - i)) & 0x01);
    if (IR_BIT_INVERT) {
      bit ^= 0x01;
    }
    IR_Data_number[i] = bit;
  }
  gHasValidIrData = true;
  gLastIrDataMs = millis();
  gIrReadOkCount++;
  gIrFrameCount++;
}

bool Read_IR_I2C_Data() {
  uint8_t raw = 0xFF;
  if (!IRI2C_ReadByte(IR_I2C_DIGITAL_REG, &raw)) {
    gIrReadFailCount++;
    if (ENABLE_IR_HEALTH_SERIAL_DEBUG) {
      static uint32_t lastReadFailWarnMs = 0;
      const uint32_t now = millis();
      if (now - lastReadFailWarnMs >= IR_READ_FAIL_REPORT_MS) {
        lastReadFailWarnMs = now;
        Serial.print("IR I2C read fail. ok=");
        Serial.print(gIrReadOkCount);
        Serial.print(" fail=");
        Serial.print(gIrReadFailCount);
        if (gHasValidIrData) {
          Serial.print(" ageMs=");
          Serial.print(now - gLastIrDataMs);
        }
        Serial.println();
      }
    }
    return false;
  }
  const bool hadValidIrData = gHasValidIrData;
  Apply_IR_Bits(raw);
  if (!hadValidIrData && ENABLE_IR_HEALTH_SERIAL_DEBUG) {
    Serial.print("IR I2C frame locked. raw=0x");
    if (gLastIrRawByte < 0x10) {
      Serial.print('0');
    }
    Serial.println(gLastIrRawByte, HEX);
  }
  return true;
}

void LineFollow_SetMode(LineFollowMode mode) {
  gLineMode = mode;
  gLastVz = (mode == MODE_RIGHT) ? VZ_SEARCH_RIGHT : VZ_SEARCH_LEFT;
}

LineFollowMode LineFollow_GetMode() {
  return gLineMode;
}

int16_t LineFollow_GetLastVz() {
  return gLastVz;
}

void Debug_LineReport(const char *state,
                      uint8_t x1, uint8_t x2, uint8_t x3, uint8_t x4,
                      uint8_t x5, uint8_t x6, uint8_t x7, uint8_t x8,
                      int leftCount,
                      int rightCount,
                      bool holdActive,
                      int16_t vzCmd) {
  if (!ENABLE_LINE_TRACK_SERIAL_DEBUG) {
    return;
  }

  static uint32_t lastPrintMs = 0;
  const uint32_t now = millis();
  if (now - lastPrintMs < DEBUG_PRINT_MS) {
    return;
  }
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
  if (gLastIrRawByte < 0x10) {
    Serial.print('0');
  }
  Serial.print(gLastIrRawByte, HEX);
  Serial.print(" state:");
  Serial.print(state);
  Serial.print(" left/right:");
  Serial.print(leftCount);
  Serial.print("/");
  Serial.print(rightCount);
  Serial.print(" hold:");
  Serial.print(holdActive ? 1 : 0);
  Serial.print(" mode:");
  Serial.print(gLineMode == MODE_RIGHT ? "RIGHT" : "LEFT");
  Serial.print(" vz:");
  Serial.print(vzCmd);
  Serial.print(" frame:");
  Serial.print(gIrFrameCount);
  Serial.print(" ok/fail:");
  Serial.print(gIrReadOkCount);
  Serial.print("/");
  Serial.println(gIrReadFailCount);
}

void LineWalking() {
  const uint8_t x1 = IR_Data_number[0];
  const uint8_t x2 = IR_Data_number[1];
  const uint8_t x3 = IR_Data_number[2];
  const uint8_t x4 = IR_Data_number[3];
  const uint8_t x5 = IR_Data_number[4];
  const uint8_t x6 = IR_Data_number[5];
  const uint8_t x7 = IR_Data_number[6];
  const uint8_t x8 = IR_Data_number[7];

  const int left = Sensor_IsOnLine(x1) + Sensor_IsOnLine(x2) +
                   Sensor_IsOnLine(x3) + Sensor_IsOnLine(x4);
  const int right = Sensor_IsOnLine(x5) + Sensor_IsOnLine(x6) +
                    Sensor_IsOnLine(x7) + Sensor_IsOnLine(x8);
  const bool all_white = ((left + right) == 0);

  const int16_t vz_search = (gLineMode == MODE_RIGHT) ? VZ_SEARCH_RIGHT : VZ_SEARCH_LEFT;
  const int16_t vz_turn = (gLineMode == MODE_RIGHT) ? VZ_TURN_RIGHT : VZ_TURN_LEFT;

  if ((left + right) > 4) {
    if (gLineMode == MODE_LEFT && left > right) {
      gTurnUntilFrame = gIrFrameCount + TURN_HOLD;
    }
    if (gLineMode == MODE_RIGHT && right > left) {
      gTurnUntilFrame = gIrFrameCount + TURN_HOLD;
    }
  }

  bool hold_active = (gIrFrameCount < gTurnUntilFrame);
  if (hold_active) {
    const int diff = left - right;
    if (gLineMode == MODE_LEFT && diff >= 2) {
      gTurnUntilFrame = gIrFrameCount + TURN_HOLD;
    }
    if (gLineMode == MODE_RIGHT && (-diff) >= 2) {
      gTurnUntilFrame = gIrFrameCount + TURN_HOLD;
    }
    hold_active = (gIrFrameCount < gTurnUntilFrame);
  }

  if ((left + right) > 4 && left == right) {
    Motion_Car_Control(IRR_SPEED, 0, 0);
    delay(100);
    Read_IR_I2C_Data();
    const bool middleStillOnLine =
        Sensor_IsOnLine(IR_Data_number[3]) && Sensor_IsOnLine(IR_Data_number[4]);
    if (middleStillOnLine) {
      gLastVz = 0;
      Motion_Car_Control(IRR_SPEED, 0, 0);
      Debug_LineReport("CROSS", x1, x2, x3, x4, x5, x6, x7, x8,
                       left, right, hold_active, 0);
    } else {
      gLastVz = vz_search;
      Motion_Car_Control(IRR_SPEED, 0, TURN_SIGN * vz_search);
      Debug_LineReport("TJUNC", x1, x2, x3, x4, x5, x6, x7, x8,
                       left, right, hold_active, vz_search);
    }
    return;
  }

  if (Sensor_IsOnLine(x4) && Sensor_IsOnLine(x5) &&
      (left + right) <= 4 && !hold_active) {
    gLastVz = 0;
    Motion_Car_Control(IRR_SPEED, 0, 0);
    Debug_LineReport("CENTER", x1, x2, x3, x4, x5, x6, x7, x8,
                     left, right, hold_active, 0);
    return;
  }

  if (all_white) {
    if (gLastVz == 0) {
      gLastVz = vz_search;
    }
    Motion_Car_Control(0, 0, TURN_SIGN * gLastVz);
    Debug_LineReport("LOST", x1, x2, x3, x4, x5, x6, x7, x8,
                     left, right, hold_active, gLastVz);
    return;
  }

  int16_t vz = static_cast<int16_t>((right - left) * VZ_PER_ERR);
  if (vz > 2000) {
    vz = 2000;
  }
  if (vz < -1500) {
    vz = -1500;
  }
  if (hold_active) {
    if (gLineMode == MODE_LEFT && vz > vz_turn) {
      vz = vz_turn;
    }
    if (gLineMode == MODE_RIGHT && vz < vz_turn) {
      vz = vz_turn;
    }
  }

  gLastVz = vz;
  Motion_Car_Control(IRR_SPEED, 0, TURN_SIGN * vz);
  Debug_LineReport("TRACK", x1, x2, x3, x4, x5, x6, x7, x8,
                   left, right, hold_active, vz);
}

void setup() {
  Serial.begin(DEBUG_SERIAL_BAUD);
  delay(200);

  IIC_Motor_Init();
  Wire.setClock(I2C_BUS_CLOCK_HZ);
  Print_I2C_Scan_Result();
  Resolve_Motor_I2C_Address();
  Print_I2C_Ping_Status();

  Set_Motor_Profile(MOTOR_TYPE);

  if (IR_DO_STARTUP_CALIBRATION) {
    IRI2C_WriteByte(IR_I2C_CALIB_REG, 1);
    delay(IR_CALIBRATION_MS);
    IRI2C_WriteByte(IR_I2C_CALIB_REG, 0);
    delay(50);
  }

  LineFollow_SetMode(START_MODE);
  gLastIrPollMs = millis();

  Serial.println("LineFollowing-master standalone I2C build started.");
  Serial.println("Board: Nucleo-F411RE");
  Serial.println("Reserved UART map = D2(PA10)/D8(PA9), A1(PA1)/A0(PA0) same as 111.ino");
  Serial.print("IR addr/reg: 0x");
  if (IR_I2C_ADDR < 0x10) {
    Serial.print('0');
  }
  Serial.print(IR_I2C_ADDR, HEX);
  Serial.print(" / 0x");
  if (IR_I2C_DIGITAL_REG < 0x10) {
    Serial.print('0');
  }
  Serial.println(IR_I2C_DIGITAL_REG, HEX);
  Serial.print("Mode: ");
  Serial.println(START_MODE == MODE_RIGHT ? "RIGHT" : "LEFT");
  Serial.print("Ref params speed/per/search/hold: ");
  Serial.print(IRR_SPEED);
  Serial.print("/");
  Serial.print(VZ_PER_ERR);
  Serial.print("/");
  Serial.print(VZ_SEARCH_LEFT);
  Serial.print("..");
  Serial.print(VZ_SEARCH_RIGHT);
  Serial.print("/");
  Serial.println(TURN_HOLD);
  Serial.print("Serial debug boot/i2c/track/health: ");
  Serial.print(ENABLE_DEBUG_PRINT ? "ON" : "OFF");
  Serial.print("/");
  Serial.print(ENABLE_I2C_SCAN_SERIAL_DEBUG ? "ON" : "OFF");
  Serial.print("/");
  Serial.print(ENABLE_LINE_TRACK_SERIAL_DEBUG ? "ON" : "OFF");
  Serial.print("/");
  Serial.println(ENABLE_IR_HEALTH_SERIAL_DEBUG ? "ON" : "OFF");
}

void loop() {
  const uint32_t now = millis();

  if ((now - gLastIrPollMs) >= IR_POLL_INTERVAL_MS) {
    gLastIrPollMs = now;
    Read_IR_I2C_Data();
  }

  if (!gHasValidIrData) {
    Motion_Car_Control(0, 0, 0);
    static uint32_t lastWaitMs = 0;
    if (ENABLE_IR_HEALTH_SERIAL_DEBUG && now - lastWaitMs >= IR_WAIT_REPORT_MS) {
      lastWaitMs = now;
      Serial.print("Waiting valid IR I2C data... ok=");
      Serial.print(gIrReadOkCount);
      Serial.print(" fail=");
      Serial.println(gIrReadFailCount);
    }
    return;
  }

  if (ENABLE_IR_HEALTH_SERIAL_DEBUG && (now - gLastIrDataMs) > IR_WARN_TIMEOUT_MS) {
    static uint32_t lastWarnMs = 0;
    if (now - lastWarnMs >= IR_TIMEOUT_REPORT_MS) {
      lastWarnMs = now;
      Serial.print("IR I2C data timeout, keep running with last valid line. ageMs=");
      Serial.println(now - gLastIrDataMs);
    }
  }

  LineWalking();
}
