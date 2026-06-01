#include <Arduino.h>
#include <Wire.h>

// ==========================
// Yahboom 8-channel line sensor I2C test
// Board: Nucleo-F411RE / Arduino Core STM32
// ==========================

constexpr unsigned long SERIAL_BAUD = 115200;

// 根据你原来的代码
constexpr uint8_t IR_I2C_ADDR = 0x12;
constexpr uint8_t IR_I2C_CALIB_REG = 0x01;
constexpr uint8_t IR_I2C_DIGITAL_REG = 0x30;

// 建议先用 100kHz，更稳
constexpr uint32_t I2C_BUS_CLOCK_HZ = 100000;

// 如果打印出来黑线/白底逻辑反了，就改成 true
constexpr bool IR_BIT_INVERT = false;

// 亚博模块通常是：0 = 黑线，1 = 白底
constexpr bool IR_LINE_IS_ZERO = true;

// 是否开机校准
constexpr bool ENABLE_STARTUP_CALIBRATION = false;
constexpr uint16_t IR_CALIBRATION_MS = 1000;

// 打印间隔
constexpr uint16_t PRINT_INTERVAL_MS = 100;

uint8_t irBits[8] = {0};

bool I2C_Ping(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void I2C_Scan() {
  Serial.println();
  Serial.println("I2C scan start...");

  uint8_t found = 0;

  for (uint8_t addr = 1; addr < 0x78; addr++) {
    Wire.beginTransmission(addr);
    uint8_t error = Wire.endTransmission();

    if (error == 0) {
      found++;
      Serial.print("Found I2C device at 0x");
      if (addr < 0x10) Serial.print("0");
      Serial.println(addr, HEX);
    }
  }

  Serial.print("I2C devices found: ");
  Serial.println(found);
  Serial.println();
}

bool I2C_WriteByte(uint8_t addr, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool I2C_ReadByte(uint8_t addr, uint8_t reg, uint8_t *outValue) {
  if (outValue == nullptr) {
    return false;
  }

  // 方法1：Repeated Start
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) == 0) {
    uint8_t received = Wire.requestFrom((int)addr, 1);
    if (received == 1 && Wire.available()) {
      *outValue = Wire.read();
      return true;
    }
  }

  // 方法2：STOP 后再读，兼容部分模块
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(true) == 0) {
    uint8_t received = Wire.requestFrom((int)addr, 1);
    if (received == 1 && Wire.available()) {
      *outValue = Wire.read();
      return true;
    }
  }

  return false;
}

void Decode_IR_Bits(uint8_t raw) {
  for (uint8_t i = 0; i < 8; i++) {
    uint8_t bitValue = (raw >> (7 - i)) & 0x01;

    if (IR_BIT_INVERT) {
      bitValue ^= 0x01;
    }

    irBits[i] = bitValue;
  }
}

bool Is_On_Line(uint8_t bitValue) {
  if (IR_LINE_IS_ZERO) {
    return bitValue == 0;
  } else {
    return bitValue != 0;
  }
}

int Count_Line_Sensors() {
  int count = 0;
  for (uint8_t i = 0; i < 8; i++) {
    if (Is_On_Line(irBits[i])) {
      count++;
    }
  }
  return count;
}

// 计算简单位置误差
// 左边为负，右边为正
int Compute_Line_Error_X100() {
  const int weights[8] = {-700, -500, -300, -100, 100, 300, 500, 700};

  long weightedSum = 0;
  int lineCount = 0;

  for (uint8_t i = 0; i < 8; i++) {
    if (Is_On_Line(irBits[i])) {
      weightedSum += weights[i];
      lineCount++;
    }
  }

  if (lineCount == 0) {
    return 0;
  }

  return weightedSum / lineCount;
}

void Print_IR_Data(uint8_t raw) {
  Serial.print("RAW: 0x");
  if (raw < 0x10) Serial.print("0");
  Serial.print(raw, HEX);

  Serial.print("  bits: ");
  for (uint8_t i = 0; i < 8; i++) {
    Serial.print(irBits[i]);
    if (i < 7) Serial.print(" ");
  }

  Serial.print("  line: ");
  for (uint8_t i = 0; i < 8; i++) {
    Serial.print(Is_On_Line(irBits[i]) ? "1" : "0");
    if (i < 7) Serial.print(" ");
  }

  int lineCount = Count_Line_Sensors();
  int errX100 = Compute_Line_Error_X100();

  Serial.print("  count: ");
  Serial.print(lineCount);

  Serial.print("  errX100: ");
  Serial.print(errX100);

  if (lineCount == 0) {
    Serial.print("  status: NO LINE");
  } else if (lineCount >= 5) {
    Serial.print("  status: INTERSECTION / WIDE BLACK");
  } else {
    Serial.print("  status: LINE OK");
  }

  Serial.println();
}

void Calibrate_IR_Module() {
  Serial.println("IR calibration start...");
  Serial.println("Move sensor across black line and white background.");

  bool startOk = I2C_WriteByte(IR_I2C_ADDR, IR_I2C_CALIB_REG, 1);
  delay(IR_CALIBRATION_MS);
  bool stopOk = I2C_WriteByte(IR_I2C_ADDR, IR_I2C_CALIB_REG, 0);

  Serial.print("Calibration start: ");
  Serial.println(startOk ? "OK" : "FAIL");

  Serial.print("Calibration stop: ");
  Serial.println(stopOk ? "OK" : "FAIL");
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(500);

  Serial.println();
  Serial.println("Yahboom 8-channel line sensor I2C test");

  Wire.begin();
  Wire.setClock(I2C_BUS_CLOCK_HZ);

  I2C_Scan();

  Serial.print("IR sensor ping 0x");
  Serial.print(IR_I2C_ADDR, HEX);
  Serial.print(": ");
  Serial.println(I2C_Ping(IR_I2C_ADDR) ? "OK" : "FAIL");

  if (ENABLE_STARTUP_CALIBRATION) {
    Calibrate_IR_Module();
  }

  Serial.println("Start reading IR digital data...");
}

void loop() {
  static uint32_t lastPrintMs = 0;
  uint32_t now = millis();

  if (now - lastPrintMs < PRINT_INTERVAL_MS) {
    return;
  }
  lastPrintMs = now;

  uint8_t raw = 0xFF;

  bool ok = I2C_ReadByte(IR_I2C_ADDR, IR_I2C_DIGITAL_REG, &raw);

  if (!ok) {
    Serial.println("IR I2C read FAIL");
    return;
  }

  Decode_IR_Bits(raw);
  Print_IR_Data(raw);
}